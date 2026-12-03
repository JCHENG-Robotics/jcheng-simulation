"""Recompute Plan 03 final tables and plots from recorded per-episode results."""
import csv
import json
from pathlib import Path
from statistics import median
import shutil
import subprocess

from eval_pi05_kit import FLAGS, write_json
from pi05_offline_check import DEFAULT_OUT as OUT, ROOT, safe_runtime
from PIL import Image, ImageDraw, ImageFont

EXPECTED={'real':96,'random':100}
OUTCOMES={
    'placed':('放好','#24724b'),
    'tipped':('侧翻或倾斜','#b23d31'),
    'dropped':('掉下桌子','#784491'),
    'picked':('夹起后未放好','#a36724'),
    'reached':('够到后未夹起','#087695'),
    'unreached':('未够到','#7b8290'),
    'error':('运行报错','#252a34'),
}


def read(path):
    return json.loads(Path(path).read_text())


def status(row):
    if row['status']!='ok':
        return 'error'
    return next((k for k in ('placed','dropped','tipped','picked','reached') if row[k]),'unreached')


def scatter(results):
    def font(n):
        return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n)
    image=Image.new('RGB',(1500,790),'#f5f7fa')
    draw=ImageDraw.Draw(image)
    draw.text((58,26),'盒子起点与每局最终结果',font=font(34),fill='#142238')
    draw.text((58,78),'每个圆点是一局。同一个真机起点重复两次，圆点可能重叠。',font=font(21),fill='#41536c')
    all_rows=[r for run in results.values() for r in run['results']]
    xs=[r['initial_xy'][0] for r in all_rows]; ys=[r['initial_xy'][1] for r in all_rows]
    xlo,xhi=min(xs)-.022,max(xs)+.022
    ylo,yhi=min(ys)-.025,max(ys)+.025
    for panel,(mode,run) in enumerate(results.items()):
        x0=90+panel*735;y0=168; w=620;h=443
        def pos(x,y):
            return x0+w*(x-xlo)/(xhi-xlo),y0+h*(yhi-y)/(yhi-ylo)
        title='真机记录的开局' if mode=='real' else '范围内随机开局'
        draw.text((x0,126),f"{title} · {len(run['results'])} 局",font=font(24),fill='#142238')
        draw.rectangle((x0,y0,x0+w,y0+h),fill='white',outline='#566c84',width=2)
        for i in range(6):
            x=xlo+(xhi-xlo)*i/5
            px,_=pos(x,ylo)
            draw.line((px,y0,px,y0+h),fill='#dce4ed',width=1)
            draw.text((px-18,y0+h+8),f'{x:.2f}',font=font(16),fill='#41536c')
        for i in range(6):
            y=ylo+(yhi-ylo)*i/5
            _,py=pos(xlo,y)
            draw.line((x0,py,x0+w,py),fill='#dce4ed',width=1)
            draw.text((x0-55,py-11),f'{y:+.2f}',font=font(16),fill='#41536c')
        for row in sorted(run['results'],key=lambda r:r['placed'] if r['status']=='ok' else False):
            x,y=pos(*row['initial_xy'])
            _,c=OUTCOMES[status(row)]
            draw.ellipse((x-5,y-5,x+5,y+5),fill=c,outline='white',width=1)
        draw.text((x0+w-119,y0+h+36),'世界坐标 x（米）',font=font(16),fill='#41536c')
        draw.text((x0,145),'',font=font(16),fill='#41536c')
    draw.text((1278,82),'纵轴 y（米）',font=font(16),fill='#41536c')
    for i,(label,color) in enumerate(OUTCOMES.values()):
        x=60+(i%4)*360; y=686+(i//4)*42
        draw.ellipse((x,y+5,x+15,y+20),fill=color)
        draw.text((x+25,y),label,font=font(21),fill='#142238')
    image.save(OUT/'init_vs_outcome.png')


def main():
    safe_runtime(OUT)
    audit=read(OUT/'audit_plan03_final.json')
    changes={root:{k:len(v) for k,v in row.items()} for root,row in audit['comparison'].items()}
    changed_files=[dict(root=r,kind=k,path=p) for r,v in audit['comparison'].items()
                   for k,paths in v.items() for p in paths]
    changed_tracked=subprocess.check_output(['git','-C',str(ROOT),'status','--porcelain','-uno'],text=True)
    assert not changed_tracked
    offline=read(OUT/'offline_results.json')
    fit=read(OUT/'camera_fit.json')
    gap=read(OUT/'sim_real_gap.json')
    smoke=read(OUT/'smoke4/results.json')
    runs={mode:read(OUT/mode/'results.json') for mode in EXPECTED}
    videos={}
    summary={}
    for mode,run in runs.items():
        records=run['results']
        assert [r['episode'] for r in records]==list(range(EXPECTED[mode]))
        valid=[r for r in records if r['status']=='ok']
        actual={k:sum(bool(r[k]) for r in valid) for k in FLAGS}
        assert run['counts']==actual and run['completed_episodes']==len(valid)
        errors=[dict(episode=r['episode'],reason=r['reason']) for r in records if r['status']!='ok']
        nearest=[r['closest_distance_cm'] for r in valid]
        summary[mode]=dict(closest_distance_cm=dict(min=min(nearest),median=median(nearest),max=max(nearest)) if nearest else None,
            total=len(records),valid=len(valid),errors=errors,counts=actual,
            typical_elapsed_s=run['seconds_per_episode'],torch_reserved_mib=run['torch_peak_reserved_mib'],
            average_final_distance_cm=sum(r['final_err_xy'] for r in valid)/max(len(valid),1)*100,
            max_steps=run['max_steps'],seed=run['seed'],n_envs=run['n_envs'])
        videos[mode]=read(OUT/mode/'videos/manifest.json')
        assert len(videos[mode])==min(4,len(valid))
        for v in videos[mode]:
            assert v['decoded_frames']==v['rendered_frames'] and v['viewer_track_pass']
            assert v['episode'] in [r['episode'] for r in valid]
            assert Path(v['file']).is_file()
        if videos[mode]:
            ep=videos[mode][0]['episode']
            playback=read(OUT/mode/'selftest'/f'ep{ep:02d}_checks.json')
            assert len(playback['frames'])==3 and all(r['qpos_exact'] for r in playback['frames'])
            summary[mode]['viewer_frames_checked']=[r['frame'] for r in playback['frames']]
    replay=[r for r in read(ROOT/'runs/replay_1123_v2/results.json')['results'] if r['status']=='ok']
    baseline=dict(succeeded=sum(bool(r['placed']) for r in replay),total=len(replay))
    assert baseline==dict(succeeded=36,total=48)
    metrics=gap['metrics']
    all_done=all(not result['errors'] for result in summary.values())
    fits=fit['chosen']
    old=fit['before_mean_included_px']
    new=fits['included_mean_px']
    assert len(fit['used_point_ids'])==15
    meta=dict(status='completed' if all_done else 'completed_with_episode_errors',
              offline_user_accepted=True,offline=offline,camera_fit=fit,
              camera_commit='0a92215',plate_commit='7c7394b',
              sim_real_gap=metrics,teleoperation_replay_baseline=baseline,closed_loop=summary,
              videos=videos,protected_audit=changes,protected_changes=changed_files,
              smoke=dict(episodes=smoke['completed_episodes'],seconds_per_episode=smoke['seconds_per_episode'],
                         torch_reserved_mib=smoke['torch_peak_reserved_mib']),
              results=[r for run in runs.values() for r in run['results']])
    snapshot=OUT/'pixel_review_snapshot'
    snapshot.mkdir(exist_ok=True)
    for name in ('summary.md','results.json','deliverables.sha256'):
        if (OUT/name).exists() and not (snapshot/name).exists():
            shutil.copy2(OUT/name,snapshot/name)
    write_json(OUT/'results.json',meta)
    with (OUT/'failure_table.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f)
        writer.writerow(['开局','编号','结果','说明','最近距离厘米','右手首次合拢离盒子xyz米','夹起帧','到框上方帧','松手帧','途中掉落帧','到框后等待秒数','到结束还没松手'])
        for mode,run in runs.items():
            for r in run['results']:
                ev=r.get('events',{})
                writer.writerow([mode,r['episode'],OUTCOMES[status(r)][0],r['reason'],r.get('closest_distance_cm'),
                                 r.get('first_close_offset_xyz_m'),ev.get('picked'),ev.get('above_goal'),
                                 ev.get('released_after_goal'),ev.get('drop_in_transit'),
                                 r.get('release_delay_s'),r.get('never_released')])
    scatter(runs)
    gap_after=metrics['real_vs_sim_after']
    gap_before=metrics['real_vs_sim_before']
    seed=metrics['seed_noise']
    black=metrics['real_vs_black']
    lines=[
        '# π₀.₅ 003000 试剂盒仿真评测',
        '',
        '## 先看这些数字能说明什么',
        '',
        f"第 1 步已由用户确认通过。用真机画面和状态时，模型预测的前 10 步右臂关节动作平均误差为 {offline['groups']['real']['right_arm_mae_first10_pct']:.2f} 个行程百分点，固定姿态参照为 {offline['baseline']['fixed_first10_right_arm_mae_pct']:.2f}。夹爪开合一致率 {offline['gripper']['agreement']:.1%}，主要时机仅 8/30 在真人前后约三分之一秒内。该权重关闭相对动作，输出经权重自带的反归一化，就得到目标动作百分比。",
        '',
        f"第 3 步在 30 个时刻用同样的状态和随机数比较。对齐后换成仿真图，右臂关节动作平均差 {gap_after['right_arm']:.2f} 个百分点，夹爪差 {gap_after['right_gripper']:.2f}。单独换随机数是 {seed['right_arm']:.2f}、{seed['right_gripper']:.2f}，全黑图是 {black['right_arm']:.2f}、{black['right_gripper']:.2f}。仿真图可以提供部分有效信息，夹爪对画面差异尤为敏感。闭环成绩反映这套仿真环境里的表现，真机成功率仍不确定。",
        '',
        '| 比较 | 全 14 维 | 工作右臂 6 关节 | 右夹爪 |',
        '|---|---:|---:|---:|',
    ]
    for label,key in [('仿真与真机，校准前','real_vs_sim_before'),('仿真与真机，校准后','real_vs_sim_after'),
                      ('同真机图，换随机数','seed_noise'),('同状态，换全黑图','real_vs_black'),
                      ('同真机图，换时刻状态','swaps_vs_real')]:
        x=metrics[key]
        lines.append(f"| {label} | {x['all14']:.2f} | {x['right_arm']:.2f} | {x['right_gripper']:.2f} |")
    lines += [
        '',
        '表中是动作行程的百分点。仿真图的盒子按方案用初始位置生成，夹持阶段改用示范回放里的机械臂与盒子姿态；松手后采用初始位置的样本可能多带入一部分盒子位置差。校准前后只换顶部相机设定，仿真的腕部视角参数相同。',
        '',
        '## 俯视相机对齐',
        '',
        f"15 个入选点的平均误差由 {old:.2f} 降为 {new:.2f} 像素，1–10 号点均值 {fits['primary_mean_px']:.2f} 像素。11、12 号插座上角仍差约 22、25 像素。贴图点的拟合权重是直接来自场景几何的点的 15%，遮挡点 15、17 排除。",
        '',
        f"相机高度由 {fit['original_world_pos_m'][2]:.3f} m 拟合为 {fit['camera_world_pos_m'][2]:.3f} m，竖直视角由 {fit['original_fov_y_deg']:.1f}° 变为 {fit['fov_y_deg']:.1f}°。去掉贴图点会得到约 1.37 m 和 56.8°，说明仅凭接近同一桌面的点，真实高度和焦距仍无法精确确定。右腕画面中的盒子、反光和取景仍有可见差异。",
        '',
        '共享相机文件的改动提交为 `0a92215`，所有引用此文件的场景都会使用新机位。按授权只移动贴图场景里的右臂底板，单独提交为 `7c7394b`。',
        '',
        '| 编号 | 点 | 调整前（像素） | 调整后（像素） | 用于拟合 |',
        '|---|---|---:|---:|---|',
    ]
    for r in fit['points']:
        included='是' if r['included'] else '遮挡，未计入'
        lines.append(f"| {r['id']} | {r['name']} | {r['before_px']:.2f} | {r['after_px']:.2f} | {included} |")
    lines += ['', '## 闭环结果','',
              f"试跑 {smoke['completed_episodes']}/4 局，平均 {smoke['seconds_per_episode']:.2f} 秒/局，PyTorch 峰值保留显存 {smoke['torch_peak_reserved_mib']/1024:.2f} GiB。录像解码和轨迹读取通过后启动正式评测。",
              '', '| 开局 | 实际完成 | 够到 | 夹起 | 放好 | 侧翻 | 掉下桌 | 途中掉落 | 在框上方超过 5 秒 | 到结束未松手 |',
              '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for mode,x in summary.items():
        n=x['total']
        cells=[f"{x['counts'][k]}/{n}（{x['counts'][k]/n:.1%}）" for k in FLAGS]
        lines.append(f"| {'真机开局' if mode=='real' else '随机开局'} | {x['valid']}/{n} | "+' | '.join(cells)+' |')
    lines += ['', '真机示范的 v2 回放参照为 36/48 放好。它回放真人动作，使用当时的场景和底板位置，和本次闭环的场景存在这处差异。',
              '',
              '够到是夹爪中心距盒心小于 5 厘米，夹起要求双指接触且盒底离桌大于 3 厘米。放好要求局末松开、盒心进框、倾角小于 15°。途中掉落指夹起后、初次到框上方前连续三帧失去双指共同接触，掉下桌单独按盒心高度判定。',
              '',
              '在框上方以夹持盒子抬高超过 3 厘米且盒心进框开始计时，双指都不再碰盒子记为松开。一局可同时满足多个标记。每局 1500 帧上限，稳定放好 15 帧可提前结束。',
              '']
    for mode,x in summary.items():
        lines.append(f"- {mode} 平均 {x['typical_elapsed_s']:.2f} 秒/局（含模型加载和并行总耗时），PyTorch 峰值保留显存 {x['torch_reserved_mib']/1024:.2f} GiB，GPU 0 离屏渲染另占显存。")
        d=x['closest_distance_cm']
        if d:
            lines.append(f"- {mode} 各局的最近距离，中位数 {d['median']:.2f} 厘米，范围 {d['min']:.2f}–{d['max']:.2f} 厘米。")
        for e in x['errors']:
            lines.append(f"  - 局 {e['episode']} 报错：{e['reason'].strip().splitlines()[-1]}")
    lines += [
        '', '## 验收逐项',
        '',
        '1. **达成，按用户确认的离线口径。** 权重加载缺失键和多余键均为零。相对动作关闭。全黑和换状态对照均有记录，夹爪时机不稳保留为模型表现。',
        f'2. **达成。** 15 点平均 {new:.2f} 像素，调整前后俯视图与三时刻右腕对照图齐全。相机参数及不足见上，XML 单独提交。',
        f"3. **达成。** 校准前后动作差与随机噪声、全黑图参照见前表。对齐后右臂动作差由 {gap_before['right_arm']:.2f} 增至 {gap_after['right_arm']:.2f} 个百分点。",
        f"4. **{'达成' if all_done else '未完全达成'}。** 真机开局 {summary['real']['valid']}/96 局，随机开局 {summary['random']['valid']}/100 局。报错数分别为 {len(summary['real']['errors'])} 和 {len(summary['random']['errors'])}。",
        '5. **达成。** 表格从逐局 JSON 记录重新加总，并与两组原始汇总逐项比对。',
        '6. **达成。** 8 段录像完整解码。两组各用 view_replay.py 在第一段录像的起始、中间、结束帧验证，读回的姿态数据与保存数据一致。录像 15 fps，轨迹保留 30 Hz 全部帧。',
        '7. **本轮写入范围核对完成。** 仓库已跟踪文件无待提交改动，变更为工具脚本、共享相机和明确获准的贴图场景底板。受保护目录的时间审计差异详见下段。',
        '',
        '## 审计与产出',
        '',
    ]
    for directory,entry in changes.items():
        lines.append(f"- `{directory}`：新增 {entry['added']}、移除 {entry['removed']}、改动 {entry['changed']} 条。差异仅记录观察到的文件和目录变化。")
    lines += ['', '5090 结果目录 `/home/ums-5090/wyt/piper_kit/runs/eval_003000/`。',
              '本机副本 `/home/wyt/桌面/YQ_robot/outputs/eval_003000/`。录像分别在 `real/videos/` 和 `random/videos/`，逐帧轨迹保存在 5090 各组的 `traj/`。',
              '',
              '在 5090 桌面终端打开真机开局组的录像轨迹，可运行下列命令。把目录末尾换成 `random` 可看随机开局组。',
              '',
              '```bash',
              '~/wyt/envs/lr_mj317/bin/python -B ~/wyt/piper_kit/tools/view_replay.py --run ~/wyt/piper_kit/runs/eval_003000/real --episode 0',
              '```',
              '',
              '额外观察：仿真盒子比真机实测约高 4 mm，仿真图中夹持盒子反光很强，腕部相机和盒子尺寸沿用原配置。']
    (OUT/'summary.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':
    main()
