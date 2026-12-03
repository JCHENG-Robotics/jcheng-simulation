"""Render Plan 05 paired views and measure image and action differences."""
import argparse
import itertools
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from pi05_offline_check import CAMERAS, CKPT, DEFAULT_OUT, ROOT, SEEDS, FrozenPolicy, dump, safe_runtime
from sim_real_gap import REPLAY, describe_diff, read_inputs
from visual_variant import apply_variant, load_variant, top_transform

OUT = ROOT/'runs/visual_04'
CAMERA = dict(top='main_cam', left_wrist='wrist_cam', right_wrist='wrist_cam_R')
REGIONS = ('box', 'table', 'frame')


def paired_poses(model, states, samples):
    from replay_kit import joint_adr, set_arm_state
    import mujoco as mj

    data = mj.MjData(model)
    rows = {r['episode']: r for r in json.loads((REPLAY/'results.json').read_text())['results']}
    address = joint_adr(model, 'target_free')
    for sample, state in zip(samples, states, strict=True):
        episode, frame = sample['episode'], sample['frame']
        row = rows[episode]
        with np.load(REPLAY/'traj'/f'ep{episode:02d}.npz') as track:
            assert track['frame_index'][frame] == frame
            assert np.array_equal(track['joint_qposadr'], model.jnt_qposadr)
            replay_pose = track['qpos'][frame]
            contact = track['finger_contact'][frame]
            birth = track['initial_qpos'][address:address+7].copy()
        mj.mj_resetData(model, data)
        set_arm_state(model, data, state)
        if sample['t_g'] <= frame < sample['t_release'] or (frame >= sample['t_c'] and contact.all()):
            data.qpos[:] = replay_pose
        else:
            yaw = row['initial_yaw_rad']
            birth[:2] = row['initial_xy']
            birth[3:] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
            data.qpos[address:address+7] = birth
        mj.mj_forward(model, data)
        yield data


def rgb_stats(pixels):
    if len(pixels) < 15:
        return None
    rgb = pixels.mean(axis=0)
    return dict(pixels=len(pixels), rgb=rgb.tolist(), luma=float(rgb @ [.2126, .7152, .0722]),
                near_white_fraction=float(np.mean((pixels >= 240).all(axis=1))))


def real_mask(image, coords):
    if coords is None:
        return np.zeros(image.shape[:2], bool)
    x0, y0, x1, y1 = np.asarray(coords) * 2
    mask = np.zeros(image.shape[:2], bool)
    mask[y0:y1, x0:x1] = True
    return mask


def sim_masks(model, segmentation, image):
    from mujoco import mjtObj
    ids = segmentation[..., 0]
    geom = segmentation[..., 1] == mjtObj.mjOBJ_GEOM
    names = {k: model.geom(k).id for k in
             ('target_geom', 'table_skin_geom', 'line_x0', 'line_x1', 'line_y0', 'line_y1')}
    # Restrict the tabletop to white panels, excluding the black divider.
    pixels = image.astype(np.float32)
    neutral = (pixels.max(axis=2) - pixels.min(axis=2) < 40) & (pixels.mean(axis=2) > 105)
    return {
        'box': geom & (ids == names['target_geom']),
        'table': geom & (ids == names['table_skin_geom']) & neutral,
        'frame': geom & np.isin(ids, [v for k, v in names.items() if k.startswith('line_')]),
    }


def crop(image, mask, margin=12):
    ys, xs = np.where(mask)
    if not len(xs):
        return None
    h, w = mask.shape
    return Image.fromarray(image).crop((max(0, xs.min()-margin), max(0, ys.min()-margin),
                                        min(w, xs.max()+margin+1), min(h, ys.max()+margin+1)))


def comparison(out, name, sample, images, crops):
    canvas = Image.new('RGB', (1280, 1320), '#18283a')
    draw = ImageDraw.Draw(canvas)
    for row, camera in enumerate(('top', 'right_wrist')):
        y = row * 658
        for column, source in enumerate(('real', 'sim')):
            x = column * 640
            draw.text((x+10, y+8), f'{source.upper()}  {camera}  |  {name}  |  ep{sample["episode"]:02} / frame {sample["frame"]}',
                      fill='white')
            canvas.paste(Image.fromarray(images[source, camera]), (x, y+30))
            patch = crops[source, camera]
            if patch is not None:
                scale = min(210 / patch.width, 135 / patch.height)
                patch = patch.resize((round(patch.width * scale), round(patch.height * scale)), Image.Resampling.BICUBIC)
                canvas.paste(patch, (x+10, y+516))
            else:
                draw.text((x+10, y+525), 'Box ROI unavailable', fill='white')
    canvas.save(out/'comparison.jpg', quality=93)


def render(out, name, variant, tuning=False):
    from fit_main_cam import SCENE, choose_software_egl, mj
    from OpenGL import GL
    choose_software_egl()
    model = mj.MjModel.from_xml_path(str(SCENE))
    apply_variant(model, variant)
    transform = top_transform(model, variant)
    data, samples = read_inputs(), json.loads((DEFAULT_OUT/'offline_samples.json').read_text())
    regions = json.loads((OUT/'regions.json').read_text())
    sources = {cam: np.empty_like(data['images_'+cam]) for cam in CAMERAS} if not tuning else {}
    stats = []
    images, crops = {}, {}
    with mj.Renderer(model, height=480, width=640) as renderer:
        gl = GL.glGetString(GL.GL_RENDERER).decode()
        assert 'llvmpipe' in gl.lower() or 'softpipe' in gl.lower(), gl
        for i, pose in enumerate(paired_poses(model, data['states'], samples)):
            marked = regions.get(str(i))
            if tuning and marked is None:
                continue
            for cam in CAMERAS:
                if tuning and cam == 'left_wrist':
                    continue
                renderer.update_scene(pose, camera=CAMERA[cam])
                sim = renderer.render().copy()
                if cam == 'top' and transform:
                    sim = transform(sim)
                if not tuning:
                    sources[cam][i] = sim
                if marked is None or cam == 'left_wrist':
                    continue
                renderer.enable_segmentation_rendering()
                segmentation = renderer.render().copy()
                renderer.disable_segmentation_rendering()
                real = data['images_'+cam][i]
                actual_masks = {k: real_mask(real, marked[cam][k]) for k in REGIONS}
                masks = sim_masks(model, segmentation, renderer.render() if cam == 'top' and transform else sim)
                if cam == 'top' and transform:
                    masks = {k: transform(v.astype(np.uint8)*255) >= 128 for k, v in masks.items()}
                for source, image, masks_by_region in [('real', real, actual_masks), ('sim', sim, masks)]:
                    stats.append(dict(index=i, episode=samples[i]['episode'], frame=samples[i]['frame'], view=cam,
                                      source=source, regions={k: rgb_stats(image[v]) for k,v in masks_by_region.items()}))
                    if i == 0:
                        images[source, cam] = image
                        crops[source, cam] = crop(image, masks_by_region['box'])
    dump(out, 'colors.json', stats)
    if not tuning:
        comparison(out, name, samples[0], images, crops)
        np.savez_compressed(out/'paired_images.npz', **sources)
        for (source, cam), patch in crops.items():
            if patch:
                patch.save(out/f'box_{source}_{cam}.png')
    print('RENDER', name, gl, len(stats), flush=True)


def predict(names):
    import torch
    from eval_pi05_kit import require_idle_gpu

    require_idle_gpu()
    data = read_inputs()
    samples = json.loads((DEFAULT_OUT/'offline_samples.json').read_text())
    shared = OUT/'offline_inputs.npz'
    if not shared.exists():
        shared.symlink_to(DEFAULT_OUT/'offline_inputs.npz')
    policy = FrozenPolicy(CKPT, OUT)
    batches = [[(i, np.stack([torch.randn((50, 32), generator=torch.Generator().manual_seed(
        seed+10000*s['episode']+s['frame'])).numpy() for s in samples[i:i+3]]))
        for i in range(0, len(samples), 3)] for seed in SEEDS]

    def infer(images):
        return np.stack([np.concatenate([
            policy.predict({cam: images[cam][i:i+3] for cam in CAMERAS}, data['states'][i:i+3], noise)
            for i, noise in group
        ]) for group in batches])

    real = infer({cam: data['images_'+cam] for cam in CAMERAS})
    ref = describe_diff(np.stack([a-b for a,b in itertools.combinations(real,2)]))
    for name in names:
        out = OUT/name
        with np.load(out/'paired_images.npz') as z:
            sim = infer({cam: z[cam] for cam in CAMERAS})
        diff = sim-real
        info = dict(samples=len(samples), seeds=SEEDS, matched_real=describe_diff(diff), seed_noise=ref,
                    by_sample=[dict(episode=s['episode'],frame=s['frame'],**describe_diff(diff[:,i]))
                               for i,s in enumerate(samples)])
        dump(out, 'action_gap.json', info)
        print('ACTION GAP', name, info['matched_real'], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('render', 'tune', 'predict'))
    parser.add_argument('names', nargs='+')
    args = parser.parse_args()
    safe_runtime(OUT)
    if args.mode == 'predict':
        predict(args.names)
    else:
        if len(args.names) != 1:
            parser.error('Use one variant per render process')
        name = args.names[0]
        out = OUT/name
        out.mkdir(exist_ok=True)
        render(out, name, load_variant(OUT/'configs'/f'{name}.json'), args.mode == 'tune')


if __name__ == '__main__':
    main()
