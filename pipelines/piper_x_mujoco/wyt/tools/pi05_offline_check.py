"""Plan 03 step 1. No simulation, packages, downloads, or checkpoint writes."""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / 'runs/eval_003000'
DATA = Path.home() / 'dataset/1123-50'
CKPT = Path.home() / 'rjx/pi0.5_checkpoint/003000/pretrained_model'
CAMERAS = ('top', 'left_wrist', 'right_wrist')
EPISODES = (3, 12, 20, 33, 45)
SEEDS = (0, 1, 2)
# Physical right arm is dataset left_joint1..6 and left_gripper (indices 0..6).
DEG_PER_PCT = [1.5, .9, .85, .89, .89, 1.2]
MM_PER_PCT = .995


def safe_runtime(out):
    assert Path(sys.executable).absolute() == Path.home() / 'wyt/envs/lr_mj317/bin/python'
    assert out.resolve().is_relative_to(ROOT.resolve() / 'runs')
    out.mkdir(parents=True, exist_ok=True)
    for name in ('cache', 'tmp'):
        (out / name).mkdir(exist_ok=True)
    os.environ.update(PYTHONDONTWRITEBYTECODE='1', HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1',
        HF_HOME=str(out/'cache/hf'), XDG_CACHE_HOME=str(out/'cache'),
        TORCH_HOME=str(out/'cache/torch'), TORCHINDUCTOR_CACHE_DIR=str(out/'cache/inductor'),
        TRITON_CACHE_DIR=str(out/'cache/triton'), CUDA_CACHE_PATH=str(out/'cache/cuda'),
        TMPDIR=str(out/'tmp'), TOKENIZERS_PARALLELISM='false',
        __GL_SHADER_DISK_CACHE='0', MESA_SHADER_CACHE_DISABLE='true',
        OMP_NUM_THREADS='6', MKL_NUM_THREADS='6')


def dump(out, name, obj):
    (out/name).write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def read_camera(meta, camera, indices):
    import av
    key = f'videos/observation.images.{camera}/'
    path = DATA / f"videos/observation.images.{camera}/chunk-{int(meta[key+'chunk_index']):03d}/file-{int(meta[key+'file_index']):03d}.mp4"
    targets = [float(meta[key+'from_timestamp']) + i/30 for i in indices]
    frames = []
    receipts = []
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        stream.thread_type = 'AUTO'
        container.seek(max(0, int((targets[0]-1/30)/stream.time_base)), stream=stream, backward=True, any_frame=False)
        previous = None
        for frame in container.decode(stream):
            if frame.pts is None:
                continue
            seconds = float(frame.pts*stream.time_base)
            while len(frames) < len(targets) and seconds >= targets[len(frames)]-1e-6:
                target = targets[len(frames)]
                choices = [(abs(seconds-target), frame, seconds)]
                if previous is not None:
                    choices.append((abs(previous[0]-target), previous[1], previous[0]))
                error, chosen, decoded = min(choices, key=lambda x:x[0])
                assert error < 1/60+1e-4, (path, target, decoded)
                frames.append(chosen.to_ndarray(format='rgb24'))
                receipts.append(dict(video=str(path), target_seconds=target, decoded_seconds=decoded, error_seconds=error))
            if len(frames) == len(targets):
                break
            previous = (seconds, frame)
    assert len(frames) == len(indices)
    return frames, receipts


def prepare(out):
    import numpy as np
    import pandas as pd
    from PIL import Image, ImageDraw, ImageFont
    started = time.monotonic()
    info = json.loads((DATA/'meta/info.json').read_text())
    assert info['fps'] == 30 and info['features']['action']['shape'] == [14]
    assert pd.read_parquet(DATA/'meta/tasks.parquet').index.tolist() == ['整理桌面']
    df = pd.concat([pd.read_parquet(p, columns=['episode_index','frame_index','action','observation.state']) for p in sorted((DATA/'data').rglob('*.parquet'))])
    meta = pd.concat([pd.read_parquet(p) for p in sorted((DATA/'meta/episodes').rglob('*.parquet'))]).set_index('episode_index')
    replay = json.loads((ROOT/'runs/replay_1123_v2/results.json').read_text())
    replay = {r['episode']: r for r in replay['results']}
    samples = []
    images = {c: [] for c in CAMERAS}
    states = []
    alternate_states = []
    targets = []
    for eid in EPISODES:
        group = df[df.episode_index == eid].sort_values('frame_index')
        assert np.array_equal(group.frame_index, np.arange(len(group)))
        action = np.stack(group.action).astype(np.float32)
        state = np.stack(group['observation.state']).astype(np.float32)
        r = replay[eid]
        tc, tg, tr = r['t_c'], r['t_g'], r['t_release']
        indices = [0, max(0, tc-25), tg, (tg+tr)//2, tr-15, tr+15]
        labels = ['开头', '伸手接近夹取', '刚夹住', '搬运中', '松手前', '松手后']
        assert len(set(indices)) == 6 and max(indices)+50 <= len(action)
        for index, label in zip(indices, labels):
            alternate = 0 if index >= tg else (tg+tr)//2
            assert index != alternate
            samples.append(dict(episode=eid,frame=index,phase=label,t_c=tc,t_g=tg,t_release=tr,alternate_state_frame=alternate))
            states.append(state[index]); alternate_states.append(state[alternate]); targets.append(action[index:index+50])
        for camera in CAMERAS:
            camera_frames, receipts = read_camera(meta.loc[eid].to_dict(), camera, indices)
            images[camera].extend(camera_frames)
            for sample, receipt in zip(samples[-6:], receipts):
                sample.setdefault('decode', {})[camera] = receipt
        print(f'PREPARED ep{eid:02d} frames={indices}', flush=True)
    all_actions = np.stack(df.action).astype(np.float32)
    # One constant posture per joint, fitted on the whole dataset; no time-dependent baseline.
    fixed = np.median(all_actions, axis=0)
    arrays = {f'images_{k}':np.stack(v) for k,v in images.items()}
    arrays.update(states=np.stack(states), alternate_states=np.stack(alternate_states), targets=np.stack(targets), fixed_posture=fixed)
    assert all(np.isfinite(v).all() for v in arrays.values())
    np.savez_compressed(out/'offline_inputs.npz', **arrays)
    dump(out, 'offline_samples.json', samples)
    criteria = dict(
        registered_before_inference=True,
        right_arm_indices=list(range(6)),right_gripper_index=6,close_threshold_pct=20,
        fixed_posture_definition='Per-dimension median action over all 45363 dataset frames; one time-independent 14D posture.',
        arm_gate='Mean first-10-step right-arm six-joint MAE <= 80% of fixed posture MAE and 95% episode-cluster bootstrap lower bound of improvement > 0.',
        gripper_gate='Overall close/open agreement >= 90%, close recall >= 90%, open recall >= 90%, and >= 80% of observed close/open transitions reproduced with correct direction within +/-10 frames.',
        note='Numerical interpretation of qualitative plan gates, fixed before viewing predictions; includes current-state baseline as an additional strict reference.',
        seeds=list(SEEDS),sample_count=30,groups=['real','black','swapped_state'],paired_noise=True)
    dump(out,'offline_gate_definition.json',criteria)
    font = ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',17)
    sheet = Image.new('RGB',(960,5*6*144),'white'); draw=ImageDraw.Draw(sheet)
    for i,sample in enumerate(samples):
        draw.text((5,i*144),f"ep{sample['episode']:02d} f{sample['frame']} {sample['phase']} | top / left_wrist / right_wrist",fill='black',font=font)
        for j,camera in enumerate(CAMERAS):
            sheet.paste(Image.fromarray(images[camera][i]).resize((160,120)),(j*320,i*144+24))
    sheet.save(out/'offline_input_contact_sheet.jpg',quality=90)
    print('PREPARE_SECONDS',time.monotonic()-started,flush=True)


class FrozenPolicy:
    def __init__(self, ckpt, out):
        import torch
        from safetensors.torch import load_file
        from lerobot.policies.pi05.configuration_pi05 import PI05Config
        from lerobot.policies.pi05.modeling_pi05 import PI05Policy
        from lerobot.processor import PolicyProcessorPipeline
        from lerobot.processor.relative_action_processor import RelativeActionsProcessorStep, AbsoluteActionsProcessorStep
        self.torch = torch
        cfg = PI05Config.from_pretrained(str(ckpt), local_files_only=True)
        assert cfg.dtype == torch.bfloat16
        assert cfg.chunk_size == cfg.n_action_steps == 50 and cfg.num_inference_steps == 10
        torch.manual_seed(0)
        self.policy = PI05Policy(cfg).eval()
        original = load_file(str(ckpt/'model.safetensors'))
        state = self.policy._convert_openpi_state_dict(original)
        model_keys = set(self.policy.state_dict())
        remapped = {}
        renamed = []
        for key, value in state.items():
            new = key
            if '.vision_tower.' in key and '.vision_tower.vision_model.' not in key:
                candidate = key.replace('.vision_tower.','.vision_tower.vision_model.',1)
                if candidate in model_keys:
                    new = candidate
                    renamed.append([key,new])
            assert new not in remapped, new
            remapped[new] = value
        # Fail explicitly rather than allow the reference loader to swallow an exception.
        loaded = self.policy.load_state_dict(remapped, strict=False)
        receipt = dict(parameter_count=sum(p.numel() for p in self.policy.parameters()),
            checkpoint_keys=len(original),model_keys=len(model_keys),vision_keys_renamed=len(renamed),
            missing_keys=loaded.missing_keys,unexpected_keys=loaded.unexpected_keys,
            missing_count=len(loaded.missing_keys),unexpected_count=len(loaded.unexpected_keys),
            dtype_counts=dict(Counter(str(p.dtype) for p in self.policy.parameters())),
            source_module=sys.modules[PI05Policy.__module__].__file__,torch=torch.__version__,
            config_dtype=str(cfg.dtype),device=torch.cuda.get_device_name(0),cuda_visible_devices=os.environ.get('CUDA_VISIBLE_DEVICES'))
        dump(out,'offline_load.json',receipt)
        print('LOAD',json.dumps(receipt,ensure_ascii=False),flush=True)
        assert not loaded.missing_keys and not loaded.unexpected_keys, 'Checkpoint keys incomplete; STOP'
        del original,state,remapped
        self.policy.requires_grad_(False)
        self.pre = PolicyProcessorPipeline.from_pretrained(str(ckpt),config_filename='policy_preprocessor.json',local_files_only=True)
        self.post = PolicyProcessorPipeline.from_pretrained(str(ckpt),config_filename='policy_postprocessor.json',local_files_only=True)
        relative = [s for s in self.pre.steps if isinstance(s,RelativeActionsProcessorStep)]
        absolute = [s for s in self.post.steps if isinstance(s,AbsoluteActionsProcessorStep)]
        assert len(relative) == len(absolute) == 1
        assert relative[0].enabled == absolute[0].enabled == cfg.use_relative_actions
        if absolute[0].enabled:
            absolute[0].relative_step = relative[0]
        self.relative_enabled = relative[0].enabled
        # Exact normalizer/unnormalizer round trip on real values verifies stored statistics.
        import numpy as np
        data = np.load(out/'offline_inputs.npz')
        action = torch.from_numpy(data['targets'][:2].copy())
        from lerobot.lerobot_types import TransitionKey
        normalizer = next(s for s in self.pre.steps if type(s).__name__ == 'NormalizerProcessorStep')
        unnormalizer = next(s for s in self.post.steps if type(s).__name__ == 'UnnormalizerProcessorStep')
        normalized = normalizer({TransitionKey.ACTION: action})
        restored = unnormalizer(normalized)[TransitionKey.ACTION]
        error = (restored-action).abs().max().item()
        assert error < 1e-3, error
        dump(out,'offline_processor_check.json',dict(relative_enabled=self.relative_enabled,
            absolute_enabled=absolute[0].enabled,needs_current_state_for_absolute_conversion=absolute[0].enabled,
            normalization_roundtrip_max_error_pct=error,
            explanation='Both relative/absolute steps are disabled in this checkpoint. Postprocessing only reverses quantile normalization; do not add observation.state. If enabled in a future checkpoint, pair absolute_step.relative_step with the preprocessing step that caches the raw current state.'))

    def predict(self, images, state, noise):
        torch = self.torch
        batch = {f'observation.images.{k}':torch.from_numpy(v.copy()).permute(0,3,1,2).float()/255 for k,v in images.items()}
        batch['observation.state'] = torch.from_numpy(state.copy()).float()
        batch['task'] = ['整理桌面']*len(state)
        processed = self.pre(batch)
        expected = set(self.policy.config.input_features)
        assert expected <= set(processed), (expected,set(processed))
        assert all(processed[k].shape[1:] == (3,480,640) for k in expected if '.images.' in k)
        with torch.inference_mode():
            raw = self.policy.predict_action_chunk(processed,noise=torch.from_numpy(noise).to('cuda'))
            action = self.post({'action':raw})['action'].float().cpu().numpy()
        assert action.shape == (len(state),50,14)
        assert __import__('numpy').isfinite(action).all()
        return action


def run(out, ckpt, batch_size):
    import numpy as np
    import torch
    import gc
    # Caller sets physical GPU before torch import and checks nvidia-smi immediately beforehand.
    assert os.environ.get('CUDA_VISIBLE_DEVICES') in ('0','1'), 'Select exactly one GPU'
    data = np.load(out/'offline_inputs.npz')
    samples = json.loads((out/'offline_samples.json').read_text())
    policy = FrozenPolicy(ckpt,out)
    gc.collect()
    torch.cuda.reset_peak_memory_stats()
    predictions = np.empty((3,len(SEEDS),len(samples),50,14),dtype=np.float32)
    chunks = []
    for group_id, group in enumerate(('real','black','swapped_state')):
        for seed_id, seed in enumerate(SEEDS):
            for start in range(0,len(samples),batch_size):
                indices = list(range(start,min(start+batch_size,len(samples))))
                images = {k:data[f'images_{k}'][indices] for k in CAMERAS}
                if group == 'black':
                    images = {k:np.zeros_like(v) for k,v in images.items()}
                state = data['alternate_states' if group == 'swapped_state' else 'states'][indices]
                noise = []
                for i in indices:
                    s = samples[i]
                    generator = torch.Generator(device='cpu').manual_seed(seed+10000*s['episode']+s['frame'])
                    noise.append(torch.randn((50,32),generator=generator).numpy())
                begin = time.monotonic()
                output = policy.predict(images,state,np.stack(noise))
                elapsed = time.monotonic()-begin
                predictions[group_id,seed_id,indices] = output
                row = dict(group=group,seed=seed,sample_indices=indices,elapsed_s=elapsed,
                    memory_allocated_mib=torch.cuda.memory_allocated()/2**20,
                    peak_allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                    peak_reserved_mib=torch.cuda.max_memory_reserved()/2**20)
                chunks.append(row)
                print('INFERENCE',json.dumps(row),flush=True)
            np.savez_compressed(out/'offline_predictions_partial.npz',predictions=predictions[:group_id+1,:seed_id+1])
    np.savez_compressed(out/'offline_predictions.npz',predictions=predictions,seeds=np.array(SEEDS),groups=np.array(['real','black','swapped_state']))
    dump(out,'offline_timing.json',chunks)


def analyze(out):
    import numpy as np
    data = np.load(out/'offline_inputs.npz')
    pred = np.load(out/'offline_predictions.npz')['predictions']
    assert pred.shape == (3,3,30,50,14) and np.isfinite(pred).all()
    target = data['targets']
    samples = json.loads((out/'offline_samples.json').read_text())
    results = dict(sample_count=30,episodes=list(EPISODES),seeds=list(SEEDS),physical_right_arm_dataset_indices=list(range(7)),groups={},samples=[])
    for group_id, group in enumerate(('real','black','swapped_state')):
        error = np.abs(pred[group_id]-target[None])
        joint = error.mean(axis=(0,1,2))
        results['groups'][group] = dict(mae_pct_per_dim=joint.tolist(),
            mae_pct_per_dim_by_seed=error.mean(axis=(1,2)).tolist(),
            right_joint_mae_deg=(joint[:6]*DEG_PER_PCT).tolist(),right_gripper_mae_mm=float(joint[6]*MM_PER_PCT),
            left_joint_mae_deg=(joint[7:13]*DEG_PER_PCT).tolist(),left_gripper_mae_mm=float(joint[13]*MM_PER_PCT),
            right_arm_mae_first10_pct=float(error[:,:,:10,:6].mean()),right_arm_mae_50_pct=float(error[:,:,:,:6].mean()),
            right_gripper_mae_pct=float(error[:,:,:,6].mean()))
    fixed_error = np.abs(data['fixed_posture'][None,None,:]-target)
    current_error = np.abs(data['states'][:,None,:]-target)
    model_point = np.abs(pred[0]-target[None])[:,:,:10,:6].mean(axis=(0,2,3))
    fixed_point = fixed_error[:,:10,:6].mean(axis=(1,2))
    improvement = fixed_point-model_point
    rng=np.random.default_rng(20261123)
    # Independent units are the five episodes, not the highly correlated frames/seeds.
    clustered=improvement.reshape(5,6).mean(axis=1)
    bootstrap = clustered[rng.integers(0,5,(10000,5))].mean(axis=1)
    model_mae=float(model_point.mean()); fixed_mae=float(fixed_point.mean())
    arm_pass=bool(model_mae <= .8*fixed_mae and np.quantile(bootstrap,.025)>0)
    actual_close=target[:,:,6]<20
    predicted_close=pred[0,:,:,:,6]<20
    truth=np.broadcast_to(actual_close,predicted_close.shape)
    agreement=float((predicted_close==truth).mean())
    close_recall=float(predicted_close[truth].mean())
    open_recall=float((~predicted_close[~truth]).mean())
    transitions=[]
    for i,sample in enumerate(samples):
        real_events=np.flatnonzero(np.diff(actual_close[i].astype(int)))+1
        for event in real_events:
            direction=int(actual_close[i,event])-int(actual_close[i,event-1])
            for seed_id,seed in enumerate(SEEDS):
                changes=np.diff(predicted_close[seed_id,i].astype(int))
                candidates=np.flatnonzero(changes==direction)+1
                nearest=int(candidates[np.argmin(abs(candidates-event))]) if len(candidates) else None
                transitions.append(dict(episode=sample['episode'],sample_frame=sample['frame'],seed=seed,
                    actual_offset=int(event),direction='close' if direction>0 else 'open',
                    predicted_offset=nearest,error_frames=None if nearest is None else nearest-int(event),
                    matched=bool(nearest is not None and abs(nearest-event)<=10)))
    transition_rate=float(np.mean([r['matched'] for r in transitions])) if transitions else None
    grip_pass=bool(agreement>=.9 and close_recall>=.9 and open_recall>=.9 and transition_rate is not None and transition_rate>=.8)
    noise=float(np.mean([np.abs(pred[0,a]-pred[0,b]).mean() for a,b in ((0,1),(0,2),(1,2))]))
    results.update(fixed_posture=data['fixed_posture'].tolist(),baseline=dict(
        fixed_first10_right_arm_mae_pct=fixed_mae,current_state_first10_right_arm_mae_pct=float(current_error[:,:10,:6].mean()),
        improvement_fraction=1-model_mae/fixed_mae,episode_cluster_improvement_ci95_pct=np.quantile(bootstrap,[.025,.975]).tolist()),
        gripper=dict(agreement=agreement,close_recall=close_recall,open_recall=open_recall,
            transition_match_within10_frames=transition_rate,transitions=transitions),
        sensitivity=dict(real_seed_pair_action_difference_pct=noise,
            real_seed_pair_right_arm_difference_pct=float(np.mean([np.abs(pred[0,a,:,:,:6]-pred[0,b,:,:,:6]).mean() for a,b in ((0,1),(0,2),(1,2))])),
            real_seed_pair_right_gripper_difference_pct=float(np.mean([np.abs(pred[0,a,:,:,6]-pred[0,b,:,:,6]).mean() for a,b in ((0,1),(0,2),(1,2))])),
            black_vs_real_same_noise_difference_pct=float(np.abs(pred[1]-pred[0]).mean()),
            black_vs_real_right_arm_difference_pct=float(np.abs(pred[1,:,:,:,:6]-pred[0,:,:,:,:6]).mean()),
            swapped_state_vs_real_same_noise_difference_pct=float(np.abs(pred[2]-pred[0]).mean()),
            swapped_state_vs_real_right_arm_difference_pct=float(np.abs(pred[2,:,:,:,:6]-pred[0,:,:,:,:6]).mean())),
        gate=dict(arm_pass=arm_pass,gripper_pass=grip_pass,passed=bool(arm_pass and grip_pass)),
        relative_actions=False)
    for i,sample in enumerate(samples):
        results['samples'].append(dict(**sample,model_first10_right_arm_mae_pct=float(model_point[i]),
            fixed_first10_right_arm_mae_pct=float(fixed_point[i]),
            gripper_agreement=float((predicted_close[:,i]==truth[:,i]).mean()),
            per_group_joint_mae_pct={g:np.abs(pred[j,:,i]-target[i]).mean(axis=(0,1)).tolist() for j,g in enumerate(('real','black','swapped_state'))}))
    dump(out,'offline_results.json',results)
    plot(out,samples,target,pred[0])
    print('OFFLINE_RESULT',json.dumps({k:v for k,v in results.items() if k not in ('samples',)},ensure_ascii=False),flush=True)


def plot(out,samples,target,pred):
    import numpy as np
    from PIL import Image,ImageDraw,ImageFont
    # Six columns (phases) x five rows (episodes); solid truth, dashed seed-0 prediction.
    w,h=500,300
    image=Image.new('RGB',(6*w,5*h+110),'white');draw=ImageDraw.Draw(image)
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',17)
    small=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',14)
    colors=['#1f77b4','#ff7f0e','#2ca02c','#d62728','#9467bd','#8c564b','#111111']
    draw.text((15,5),'物理右臂（数据 left）：真机实线 / 模型种子0虚线；淡色带为3个种子的最小到最大；单位：百分比',fill='black',font=font)
    for j,color in enumerate(colors):
        draw.text((15+j*185,34),f'关节{j+1}' if j<6 else '夹爪',fill=color,font=font)
    for i,sample in enumerate(samples):
        ox=(i%6)*w;oy=(i//6)*h+90
        draw.text((ox+12,oy+3),f"ep{sample['episode']:02d} f{sample['frame']} {sample['phase']}",fill='black',font=font)
        x0,x1=ox+48,ox+w-14;y0,y1=oy+34,oy+h-35
        for value in (-100,-50,0,50,100):
            yy=y1-(value+110)/220*(y1-y0)
            draw.line([(x0,yy),(x1,yy)],fill='#dddddd')
            draw.text((ox+3,yy-7),str(value),font=small,fill='#555555')
        for step in (0,10,20,30,40,49):
            xx=x0+step/49*(x1-x0)
            draw.text((xx-6,y1+4),str(step),font=small,fill='#555555')
        def coords(values):
            return [(x0+t/49*(x1-x0),y1-(float(np.clip(v,-110,110))+110)/220*(y1-y0)) for t,v in enumerate(values)]
        for j,color in enumerate(colors):
            lo=pred[:,i,:,j].min(axis=0);hi=pred[:,i,:,j].max(axis=0)
            rgb=tuple(int(color[k:k+2],16) for k in (1,3,5));pale=tuple(int(c*.13+255*.87) for c in rgb)
            draw.polygon(coords(lo)+coords(hi)[::-1],fill=pale)
        for j,color in enumerate(colors):
            draw.line(coords(target[i,:,j]),fill=color,width=2)
            points=coords(pred[0,i,:,j])
            for t in range(0,49,5):
                draw.line(points[t:min(t+3,50)],fill=color,width=2)
        draw.text((x0,y1+20),'未来动作步数（50步约1.67秒）',font=small,fill='#555555')
    image.save(out/'offline_check.png')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['prepare','run','analyze'])
    parser.add_argument('--ckpt',type=Path,default=CKPT)
    parser.add_argument('--out',type=Path,default=DEFAULT_OUT)
    parser.add_argument('--batch-size',type=int,default=3)
    args=parser.parse_args();out=args.out.expanduser().resolve();safe_runtime(out)
    if args.mode=='prepare':prepare(out)
    elif args.mode=='run':run(out,args.ckpt.expanduser().resolve(),args.batch_size)
    else:analyze(out)
