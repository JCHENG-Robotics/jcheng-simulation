"""Frozen action chunk backends. Imported independently of CAN and cameras."""
import ast
from collections import Counter
import hashlib
import inspect
import json
from pathlib import Path
import textwrap

import numpy as np
import torch

from .noise import CHUNK,NoiseProjection

CAMERAS=("top","left_wrist","right_wrist")
FLASHRT_COMMIT="f4fb66355a2c6fd43a67e02f7dc93ed70fa58c9d"
FLASHRT_INFER_AST="130a746847a48bd270b09f8f9c4b93616873d20f1dabf7969646fadc1fbf4fc7"
IMAGE_FEATURE_SIZE=16
FEATURE_DIM=len(CAMERAS)*IMAGE_FEATURE_SIZE**2*3+14

def lowres_features(obs):
    from PIL import Image
    pixels=[np.asarray(Image.fromarray(obs["images"][k]).resize((IMAGE_FEATURE_SIZE,IMAGE_FEATURE_SIZE),
                    Image.Resampling.BOX),dtype=np.float32).ravel()/255 for k in CAMERAS]
    return np.concatenate([*pixels,np.asarray(obs["state"],np.float32)/100])

def check_actions(a,batch=None):
    a=np.asarray(a,dtype=np.float32)
    want=(CHUNK,14) if batch is None else (batch,CHUNK,14)
    if a.shape!=want or not np.isfinite(a).all(): raise ValueError(f"Expected finite actions {want}, received {a.shape}")
    return a

class LeRobotBackend:
    feature_dim=FEATURE_DIM
    def __init__(self,ckpt,device="cuda"):
        from safetensors.torch import load_file
        from lerobot.policies.pi05.configuration_pi05 import PI05Config
        from lerobot.policies.pi05.modeling_pi05 import PI05Policy
        from lerobot.processor import PolicyProcessorPipeline
        ckpt=Path(ckpt).resolve(strict=True)
        self.device=torch.device(device)
        cfg=PI05Config.from_pretrained(str(ckpt),local_files_only=True)
        if cfg.rtc_config is not None:
            cfg.rtc_config=None
        cfg.device=str(self.device)
        if not (cfg.chunk_size==cfg.n_action_steps==CHUNK and cfg.max_action_dim==32):
            raise ValueError("Expected configured chunk 50 and internal action dimension 32")
        if cfg.use_relative_actions or cfg.use_visual_memory or cfg.use_proprioceptive_memory:
            raise ValueError("This adapter expects absolute actions and no temporal memory")
        self.policy=PI05Policy(cfg).eval()
        source=load_file(str(ckpt/"model.safetensors"))
        state=self.policy._convert_openpi_state_dict(source)
        required=set(self.policy.state_dict())
        normalized={}
        for key,v in state.items():
            direct=key
            if ".vision_tower." in key and ".vision_tower.vision_model." not in key and key not in required:
                candidate=key.replace(".vision_tower.",".vision_tower.vision_model.",1)
                if candidate in required: direct=candidate
            if direct in normalized: raise ValueError(f"Duplicate key {direct}")
            normalized[direct]=v
        loaded=self.policy.load_state_dict(normalized,strict=True)
        self.policy.to(self.device).requires_grad_(False)
        self.load_info=dict(keys=len(source),missing=list(loaded.missing_keys),unexpected=list(loaded.unexpected_keys),
            checkpoint=str(ckpt),dtype_counts=dict(Counter(str(p.dtype) for p in self.policy.parameters())),
            cfg_dtype=str(cfg.dtype),trained_rtc_delay=cfg.rtc_training_max_delay,rtc_inference=bool(self.policy.model._rtc_enabled()),
            module=inspect.getfile(PI05Policy),torch=torch.__version__)
        assert not self.load_info["rtc_inference"]
        del source,state,normalized
        self.pre=PolicyProcessorPipeline.from_pretrained(str(ckpt),config_filename="policy_preprocessor.json",
            local_files_only=True,overrides={"tokenizer_processor":{"tokenizer_name":str(ckpt/"tokenizer")},
                                           "device_processor":{"device":str(self.device)}})
        self.post=PolicyProcessorPipeline.from_pretrained(str(ckpt),config_filename="policy_postprocessor.json",
            local_files_only=True)
        for p in self.pre.steps+self.post.steps:
            if type(p).__name__ in {"RelativeActionsProcessorStep","AbsoluteActionsProcessorStep"} and p.enabled:
                raise ValueError("Checkpoint processors unexpectedly enable relative actions")
        self.project=NoiseProjection(self.device)
        self.features=lowres_features

    @torch.inference_mode()
    def predict(self,observations,*,raw_noise=None):
        batch={f"observation.images.{k}":torch.from_numpy(np.stack([o["images"][k] for o in observations])).permute(0,3,1,2).float()/255
               for k in CAMERAS}
        batch["observation.state"]=torch.from_numpy(np.stack([o["state"] for o in observations])).float()
        batch["task"]=[o["task"] for o in observations]
        batch=self.pre(batch)
        if raw_noise is not None:
            raw_noise=torch.as_tensor(raw_noise,dtype=torch.float32,device=self.device)
            assert raw_noise.shape==(len(observations),CHUNK,32)
        actions=self.policy.predict_action_chunk(batch,noise=raw_noise)
        return check_actions(self.post({"action":actions})["action"].float().cpu().numpy(),len(observations))

    def act(self,obs,z=None):
        raw=None if z is None else self.project(z).reshape(1,CHUNK,32)
        return self.predict([obs],raw_noise=raw)[0],self.features(obs)

def _wrap_infer(method,expected_ast=FLASHRT_INFER_AST):
    t=ast.parse(textwrap.dedent(inspect.getsource(method)))
    f=t.body[0]
    fingerprint=hashlib.sha256(ast.dump(f).encode()).hexdigest()
    if expected_ast is not None and expected_ast!=fingerprint:
        raise ValueError(f"Unexpected FlashRT infer implementation for {FLASHRT_COMMIT}: {fingerprint}")
    expected=ast.dump(ast.parse("np.random.randn(self.Sa,32).astype(np.float16)",mode="eval").body)
    matches=[x for x in ast.walk(f) if isinstance(x,ast.Assign) and len(x.targets)==1
             and isinstance(x.targets[0],ast.Name) and x.targets[0].id=="R_np" and ast.dump(x.value)==expected]
    if len(matches)!=1: raise ValueError("Expected exactly one front-end CPU noise draw")
    # Same original function body and implementation globals. Change one local
    # assignment, not the library source, NumPy state, graph, or instance class.
    matches[0].value=ast.Name(id="_dsrl_fp16",ctx=ast.Load())
    f.name="_infer_supplied_noise"
    f.args.kwonlyargs.append(ast.arg(arg="_dsrl_fp16"))
    f.args.kw_defaults.append(None)
    ns={}
    exec(compile(ast.fix_missing_locations(t),inspect.getsourcefile(method) or "<flashrt>","exec"),method.__globals__,ns)
    return ns[f.name]

def flash_dimensions(ckpt):
    """Read the real Piper widths, rather than the padded PI05 model width."""
    from .robots import PIPER_KEYS

    path=Path(ckpt)/"config.json"
    try:
        cfg=json.loads(path.read_text())
        horizon=cfg["chunk_size"]
        action_dim,=cfg["output_features"]["action"]["shape"]
        state_dim,=cfg["input_features"]["observation.state"]["shape"]
        names=cfg["action_feature_names"]
        if not (cfg["type"]=="pi05" and type(horizon) is int and type(action_dim) is int
                and type(state_dim) is int and names==list(PIPER_KEYS)):
            raise ValueError("Expected the PI05 Piper actuator names in their original order")
        if "state_prompt_dim" in cfg:
            prompt_dim=cfg["state_prompt_dim"]
        elif state_dim==action_dim:
            prompt_dim=state_dim
        elif state_dim==cfg["max_state_dim"]==32 and cfg.get("use_proprioceptive_memory") is False:
            # 1124 config exports a padded shape [32] but lists the physical channels.
            # Piper's state and actions share that channel order; verify stats on load.
            prompt_dim=len(names)
        else:
            raise ValueError("Cannot derive physical state-prompt width from config")
        if type(prompt_dim) is not int or state_dim not in (prompt_dim,32):
            raise ValueError("Inconsistent state shape and prompt dimension")
        if (horizon,action_dim,prompt_dim)!=(50,14,14):
            raise ValueError(f"Piper requires 50/14/14, config yields {horizon}/{action_dim}/{prompt_dim}")
    except (OSError,KeyError,TypeError,ValueError) as exc:
        raise ValueError(f"Invalid FlashRT dimensions in {path}: {exc}") from exc
    return dict(action_horizon=horizon,robot_action_dim=action_dim,state_prompt_dim=prompt_dim)


class FlashRTBackend:
    """Pi05TorchFrontendThor direct graph path. FP16 is copied to the original GPU buffer."""
    def __init__(self,ckpt,*,frontend=None,check_pin=True):
        self.dimensions=flash_dimensions(ckpt)
        if frontend is None:
            from flash_rt.frontends.torch.pi05_thor import Pi05TorchFrontendThor
            frontend=Pi05TorchFrontendThor(str(ckpt),num_views=3,use_fp8=False,use_fa4=False,
                state_prompt_mode="fixed",state_prompt_fixed_max_len=200,capture_prefix=True,
                **self.dimensions)
        self.fe=frontend
        actual=dict(action_horizon=self.fe.Sa,robot_action_dim=self.fe._robot_action_dim,
                    state_prompt_dim=self.fe._state_prompt_dim)
        if (actual!=self.dimensions or self.fe._rl_config is not None
                or not self.fe.capture_prefix or self.fe._state_prompt_mode!="fixed"
                or self.fe._state_prompt_fixed_max_len!=200):
            raise ValueError(f"Unexpected FlashRT direct-path settings: {actual}")
        for field,width in (("state",self.dimensions["state_prompt_dim"]),
                            ("actions",self.dimensions["robot_action_dim"])):
            q=self.fe.norm_stats[field]
            lo,hi=(np.asarray(q[k],np.float32) for k in ("q01","q99"))
            if (lo.shape!=(width,) or hi.shape!=(width,) or not np.isfinite([lo,hi]).all()
                    or (lo>hi).any()):
                raise ValueError(f"FlashRT {field} stats must be finite {width}-channel quantiles")
        self._injected=_wrap_infer(type(self.fe).infer,FLASHRT_INFER_AST if check_pin else None)
        self.project=NoiseProjection()

    def infer(self,observation,z=None,*,raw_noise=None):
        if z is not None and raw_noise is not None:
            raise ValueError("Specify projected noise or explicit raw noise, not both")
        if z is None and raw_noise is None: return self.fe.infer(observation)
        if raw_noise is None:
            raw_noise=self.project(z).reshape(self.fe.Sa,32).numpy()
        noise=np.ascontiguousarray(raw_noise,dtype=np.float16)
        if noise.shape!=(self.fe.Sa,32) or not np.isfinite(noise).all():
            raise ValueError(f"Expected finite FlashRT noise ({self.fe.Sa}, 32)")
        return self._injected(self.fe,observation,False,_dsrl_fp16=noise)

    @torch.inference_mode()
    def prepare(self,obs):
        from lerobot.policies.pi05.modeling_pi05 import resize_with_pad_torch
        q=self.fe.norm_stats["state"]
        state=np.asarray(obs["state"],np.float32)
        q01=np.asarray(q["q01"],np.float32); q99=np.asarray(q["q99"],np.float32)
        width=q99-q01
        self.fe.set_prompt(obs["task"],state=2*(state-q01)/np.where(width==0,1e-8,width)-1)
        ims=[(resize_with_pad_torch(torch.from_numpy(obs["images"][k]).permute(2,0,1)[None].float()/255,224,224)[0]*2-1)
              .permute(1,2,0).half().numpy() for k in CAMERAS]
        return {"images":ims,"state":state}

    @property
    def feature_dim(self):
        return int(self.fe._prefix_probe.shape[-1])

    def features(self,obs):
        # The pinned public API exposes its prefix only after graph replay.
        # A first pass obtains the same-observation prefix; the second applies z.
        return self.act(obs,None)[1]

    def prefix_features(self):
        valid=self.fe.last_prefix_valid
        if valid.ndim!=2 or not valid.shape[0]:
            raise ValueError("FlashRT did not capture a valid encoder prefix")
        feature=valid.float().mean(dim=0).cpu().numpy()
        if not np.isfinite(feature).all():
            raise ValueError("FlashRT encoder prefix has non-finite values")
        return feature

    @torch.inference_mode()
    def act(self,obs,z=None):
        res=self.infer(self.prepare(obs),z)
        return check_actions(res["actions"]),self.prefix_features()
