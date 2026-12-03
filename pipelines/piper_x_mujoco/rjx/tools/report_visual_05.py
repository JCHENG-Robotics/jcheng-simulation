"""Summarize the paired 24-episode trials and matched full evaluations."""
import argparse
import json
import sys

import numpy as np
from PIL import Image, ImageDraw

from pi05_offline_check import DEFAULT_OUT, ROOT, dump, safe_runtime
from visual_measure import OUT, REGIONS, comparison, read_inputs

FULL = ROOT/'runs/eval_003000_v2'
NAMES = ('cam_fit', 'cam_old', 'box_color', 'box_tex', 'light_dim', 'box_color_light_dim', 'box_tex_light_dim')


def read(path):
    return json.loads(path.read_text())


def opening(folder):
    sys.path.insert(0, str(ROOT/'mujoco'))
    from envs.grasp_env import GRIPPER_MAX_M

    result = read(folder/'results.json')
    rows = []
    assert result['error_count'] == 0, folder
    for r in result['results']:
        with np.load(folder/'traj'/f'ep{r["episode"]:02d}.npz') as track:
            names = track['joint_names'].tolist()
            pos = track['joint_qposadr'][names.index('gripper_R')]
            opened = np.flatnonzero(track['qpos'][:,pos] > GRIPPER_MAX_M * .5)
            commanded = np.flatnonzero(track['actions'][:,6] > 50.)
            rows.append(dict(episode=r['episode'], home_ep=r['home_ep'], reached=r['reached'],
                             first_open_frame=int(opened[0]+1) if len(opened) else None,
                             first_open_command_frame=int(commanded[0]+1) if len(commanded) else None,
                             peak_open_pct=float(np.max(track['qpos'][:,pos])*100/GRIPPER_MAX_M),
                             open_at_start=bool(track['initial_qpos'][pos] > GRIPPER_MAX_M*.5),
                             closest_distance_cm=r['closest_distance_cm']))
    counts = result['counts'].copy()
    counts.update(opened=sum(r['first_open_frame'] is not None for r in rows),
                  commanded_open=sum(r['first_open_command_frame'] is not None for r in rows),
                  reached_and_opened=sum(r['reached'] and r['first_open_frame'] is not None for r in rows))
    return dict(episodes=len(rows), counts=counts, closest_distance_cm=float(np.median([r['closest_distance_cm'] for r in rows])),
                rows=rows, first_open_median=float(np.median([r['first_open_frame'] for r in rows if r['first_open_frame'] is not None]))
                if counts['opened'] else None)


def scores(names):
    rows = []
    base_starts = None
    for name in names:
        folder = OUT/name
        starts = read(folder/'initial_conditions.json')
        if base_starts is None:
            base_starts = starts
        assert starts == base_starts, name
        loop = opening(folder)
        assert loop['episodes'] == 24
        dump(folder,'opening.json',loop)
        gap = read(folder/'action_gap.json')['matched_real']
        rows.append(dict(name=name, right_arm=gap['right_arm'], right_gripper=gap['right_gripper'],
                         closest_distance_cm=loop['closest_distance_cm'], first_open_median=loop['first_open_median'],
                         joint_score=loop['counts']['reached']+loop['counts']['opened'], **loop['counts']))
    winner = max(rows,key=lambda r:(r['joint_score'], -r['right_arm']-r['right_gripper']))
    dump(OUT,'variant_summary.json',dict(winner=winner['name'],rows=rows))
    return winner, rows


def color_table(names):
    lines = [
        '# 真机与仿真颜色、亮度',
        '',
        '五条示范，每条取开头和伸手接近盒子两个时刻。RGB 和亮度均为 0–255 的画面像素值，亮度按 RGB 的加权平均计算。',
        '盒子、白桌面和红框分别统计，表内先对每张图的选区取平均，再对各张图平均。近白是 RGB 三项均至少为 240 的盒子像素。',
        '真机使用圈定的选区，仿真使用渲染器识别出的物体像素。红框在右腕的部分画面里出框或被挡住，有效图数见表。',
        '',
        '| 版本 | 相机 | 区域 | 有效图数 | 平均 RGB | 亮度 | 盒子近白像素 |',
        '|---|---|---|---:|---|---:|---:|',
    ]
    labels = dict(box='盒子',table='白桌面',frame='红框')
    for name in ('真机', *names):
        lookup = names[0] if name == '真机' else name
        source = 'real' if name == '真机' else 'sim'
        records = read(OUT/lookup/'colors.json')
        for cam, label in [('top','俯视'),('right_wrist','右腕')]:
            for k in REGIONS:
                used = [r['regions'][k] for r in records if r['view']==cam and r['source']==source and r['regions'][k]]
                rgb = ', '.join(f'{x:.1f}' for x in np.mean([r['rgb'] for r in used],axis=0)) if used else '—'
                luma = f"{np.mean([r['luma'] for r in used]):.1f}" if used else '—'
                white = f"{np.mean([r['near_white_fraction'] for r in used])*100:.1f}%" if used and k=='box' else '—'
                lines.append(f'| {name} | {label} | {labels[k]} | {len(used)} | {rgb} | {luma} | {white} |')
    (OUT/'color_brightness.md').write_text('\n'.join(lines)+'\n')


def figures(names):
    data = read_inputs()
    sample = read(DEFAULT_OUT/'offline_samples.json')[0]
    for name in names:
        folder = OUT/name
        images, crops = {}, {}
        with np.load(folder/'paired_images.npz') as sim:
            for camera in ('top','right_wrist'):
                images['real',camera] = data['images_'+camera][0]
                images['sim',camera] = sim[camera][0]
                for source in ('real','sim'):
                    path = folder/f'box_{source}_{camera}.png'
                    crops[source,camera] = Image.open(path).copy() if path.exists() else None
        comparison(folder,name,sample,images,crops)
    panels = [(names[0],'real','REAL')] + [(name,'sim',name) for name in names]
    canvas = Image.new('RGB',(248*len(panels),440),'#18283a')
    draw = ImageDraw.Draw(canvas)
    for col,(name,source,label) in enumerate(panels):
        x=col*248
        draw.text((x+12,12),label,fill='white')
        for row,camera in enumerate(('top','right_wrist')):
            y=42+row*195
            draw.text((x+12,y),camera,fill='white')
            path=OUT/name/f'box_{source}_{camera}.png'
            if path.exists():
                with Image.open(path) as im:
                    scale=min(224/im.width,165/im.height)
                    dims=(round(im.width*scale),round(im.height*scale))
                    canvas.paste(im.resize(dims,Image.Resampling.BICUBIC),(x+12,y+23))
    canvas.save(OUT/'box_variants.jpg',quality=94)


def compare_full():
    labels = dict(reached='够到',picked='夹起',placed='放好',tipped='结束时侧翻',
                  drop_in_transit='途中掉落',dropped='掉到桌下')
    lines=['# 方案 03 和方案 05 完整闭环对比','',
           '真机开局与随机开局各自沿用方案 03 的起点、随机种子、4 局一批和最多 1500 帧的设置。实际张开按右夹爪位置超过最大开度的一半计算。',
           '', '| 开局与版本 | 局数 | 够到 | 夹起 | 放好 | 结束时侧翻 | 途中掉落 | 掉到桌下 | 最近距离中位数 | 实际张开过 |',
           '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    summary = {}
    for mode, name in [('real','真机开局'),('random','随机开局')]:
        assert read(DEFAULT_OUT/mode/'initial_conditions.json') == read(FULL/mode/'initial_conditions.json')
        for path,version in [(DEFAULT_OUT,'v1'),(FULL,'v2')]:
            d = opening(path/mode)
            summary[f'{mode}_{version}'] = d
            counts = d['counts']
            n = d['episodes']
            values = ' | '.join(str(counts[k]) for k in labels)
            lines.append(f"| {name} {version} | {n} | {values} | {d['closest_distance_cm']:.2f} cm | {counts['opened']}/{n}（{counts['opened']/n:.1%}） |")
    dump(FULL,'comparison_metrics.json',summary)
    (FULL/'compare_eval_v1_v2.md').write_text('\n'.join(lines)+'\n')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--full',action='store_true')
    parser.add_argument('names',nargs='*')
    args=parser.parse_args()
    safe_runtime(OUT)
    if args.full:
        compare_full()
        return
    names=args.names or NAMES
    winner, rows = scores(names)
    color_table(names)
    figures(names)
    print('WINNER',winner)
    for row in rows:
        print(row)


if __name__=='__main__':
    main()
