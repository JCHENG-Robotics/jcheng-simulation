"""CPU-only processing checks after the mandatory step-1 stop; no new inference."""
import hashlib
import json
import os
from pathlib import Path
import sys
from pi05_offline_check import safe_runtime, dump, DEFAULT_OUT, CKPT, DATA, EPISODES, SEEDS

safe_runtime(DEFAULT_OUT)
os.environ['CUDA_VISIBLE_DEVICES']=''
import numpy as np
import pandas as pd
import torch
from safetensors.torch import load_file
import lerobot.policies.pi05.processor_pi05  # Register checkpoint's PI05-specific step.
from lerobot.processor import PolicyProcessorPipeline
from lerobot.lerobot_types import TransitionKey

out=DEFAULT_OUT
data=np.load(out/'offline_inputs.npz')
pred=np.load(out/'offline_predictions.npz')['predictions']
samples=json.loads((out/'offline_samples.json').read_text())
pre=PolicyProcessorPipeline.from_pretrained(str(CKPT),config_filename='policy_preprocessor.json',
    local_files_only=True,overrides={'device_processor':{'device':'cpu'}})
post=PolicyProcessorPipeline.from_pretrained(str(CKPT),config_filename='policy_postprocessor.json',local_files_only=True)
pre_config=json.loads((CKPT/'policy_preprocessor.json').read_text())
post_config=json.loads((CKPT/'policy_postprocessor.json').read_text())
normalizer=next(s for s in pre.steps if type(s).__name__=='NormalizerProcessorStep')
unnormalizer=next(s for s in post.steps if type(s).__name__=='UnnormalizerProcessorStep')
action=torch.from_numpy(data['targets'].copy())
normal=normalizer({TransitionKey.ACTION:action})
restored=unnormalizer(normal)[TransitionKey.ACTION]
roundtrip=float((action-restored).abs().max())
assert roundtrip<1e-3
batch={'observation.state':torch.from_numpy(data['states'][:1].copy()),'task':['整理桌面']}
for camera in ('top','left_wrist','right_wrist'):
    batch[f'observation.images.{camera}']=torch.from_numpy(data[f'images_{camera}'][:1].copy()).permute(0,3,1,2).float()/255
original_images={k:v.clone() for k,v in batch.items() if '.images.' in k}
processed=pre(batch)
image_receipts={}
rename=pre_config['steps'][0]['config']['rename_map']
for old,new in rename.items():
    image_receipts[new]=dict(shape=list(processed[new].shape),
        unchanged_by_pipeline=bool(torch.equal(processed[new],original_images[old])),
        pixel_range=[float(processed[new].min()),float(processed[new].max())])
assert all(r['unchanged_by_pipeline'] for r in image_receipts.values())
prestats=load_file(str(CKPT/'policy_preprocessor_step_3_normalizer_processor.safetensors'))
poststats=load_file(str(CKPT/'policy_postprocessor_step_0_unnormalizer_processor.safetensors'))
action_stat_keys=[k for k in prestats if 'action' in k]
stats_equal={k:bool(k in poststats and torch.equal(prestats[k],poststats[k])) for k in action_stat_keys}
assert stats_equal and all(stats_equal.values())
source_paths=[Path(__file__),Path(__file__).with_name('pi05_offline_check.py'),CKPT/'config.json',CKPT/'policy_preprocessor.json',CKPT/'policy_postprocessor.json',CKPT/'train_config.json',DATA/'meta/info.json']
hashes={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in source_paths}
rows=[]
for i,s in enumerate(samples):
    agreement=(pred[0,:,i,:,6]<20)==(data['targets'][i,:,6]<20)[None]
    rows.append(dict(episode=s['episode'],frame=s['frame'],phase=s['phase'],
        agreement=float(agreement.mean()),
        actual_gripper_start_end=data['targets'][i,[0,-1],6].tolist(),
        predicted_gripper_start_end_by_seed=pred[0,:,i][:,[0,-1],6].tolist()))
results=json.loads((out/'offline_results.json').read_text())
events=results['gripper']['transitions']
main_events=[e for e in events if e['sample_frame'] in (next(s['t_c']-25 for s in samples if s['episode']==e['episode']),next(s['t_release']-15 for s in samples if s['episode']==e['episode']))]
report=dict(no_additional_inference=True,normalization_roundtrip_all_30x50x14_max_error_pct=roundtrip,
    image_rename_checks=image_receipts,action_normalization_statistics_equal=stats_equal,
    config_use_relative_actions=json.loads((CKPT/'config.json').read_text())['use_relative_actions'],
    pre_relative_enabled=next(s['config']['enabled'] for s in pre_config['steps'] if s['registry_name']=='relative_actions_processor'),
    post_absolute_enabled=next(s['config']['enabled'] for s in post_config['steps'] if s['registry_name']=='absolute_actions_processor'),
    primary_gripper_events=dict(total=len(main_events),matched=sum(e['matched'] for e in main_events),
        rate=sum(e['matched'] for e in main_events)/len(main_events),
        note='Only the five main close and five main release events x3 seeds; excludes two later re-close events.'),
    source_sha256=hashes,per_sample_gripper=rows,
    conclusion='No mismatch found in key renaming, absolute/relative settings, saved normalization statistics, or action units. Cause of prediction failure remains uncertain; do not assert training quality is the sole cause.')
dump(out,'offline_diagnostics.json',report)
print(json.dumps({k:v for k,v in report.items() if k not in ('per_sample_gripper','source_sha256')},ensure_ascii=False,indent=2))
