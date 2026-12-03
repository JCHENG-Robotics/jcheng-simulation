"""Persist the user's step-1 clarification and camera review stop without losing evidence."""
import datetime
import json
from pathlib import Path
import shutil
import subprocess
from pi05_offline_check import ROOT, DEFAULT_OUT, safe_runtime, dump

out=DEFAULT_OUT
safe_runtime(out)
snapshot=out/'step1_stop_snapshot'
snapshot.mkdir(exist_ok=True)
for name in ('summary.md','results.json','deliverables.sha256'):
    destination=snapshot/name
    if not destination.exists():
        shutil.copy2(out/name,destination)

offline=json.loads((out/'offline_results.json').read_text())
points=json.loads((out/'cam_points_proposed.json').read_text())
scan=json.loads((out/'cam_red_corners_50.json').read_text())
audit=json.loads((out/'audit_resume_after.json').read_text())
assert points['status']=='awaiting_user_pixel_confirmation'
assert all(not p['confirmed'] for p in points['points'])
changed=sum(len(d['added'])+len(d['removed'])+len(d['changed']) for d in audit['comparison'].values())
decision=dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),authority='Explicit user follow-up',
    step1_input_pipeline_accepted=True,
    user_clarification='第1步目的是确认喂法正确，已达成。夹爪开合时机不稳记为模型水平发现，不再作为停止条件。继续第2步及之后步骤。',
    preserved_model_findings=dict(gripper_open_close_agreement=offline['gripper']['agreement'],
        primary_gripper_events_matched=8,primary_gripper_events_total=30),
    camera_pixel_confirmation_required=True,
    requested_closed_loop_categories=['搬运途中掉落','到了红框上方迟迟不松手'],
    proposed_future_measurements=dict(drop_in_transit='夹起后、首次到红框上方之前的掉落，逐局保存事件时间和证据。',
        delayed_release='逐局记录首次到框上方、首次松开、等待秒数及结束时仍未松开；单列等待超过5秒和到结束仍未松开。该口径将在闭环运行前固定。'),
    latest_status='awaiting_camera_pixel_confirmation')
dump(out,'execution_decisions.json',decision)
acceptance=[
    dict(number=1,status='达成（按用户澄清后的判定）',reason='加载、改名、前后处理及对照组支持输入喂法正确；夹爪不稳记为模型表现。'),
    dict(number=2,status='进行中，等待像素确认',reason='10个候选点及编号叠加图已生成；尚未拟合或改 main_cam.xml。'),
    dict(number=3,status='未开展',reason='按步骤等待相机对齐。'),
    dict(number=4,status='未开展',reason='真实开局0/96局；随机开局0/100局。'),
    dict(number=5,status='部分达成',reason='离线数字可重算；尚无闭环统计。'),
    dict(number=6,status='未开展',reason='尚无本轮闭环录像和新qpos。'),
    dict(number=7,status='达成' if changed==0 else '审计存在变化，需逐项说明',reason=f'本阶段受保护目录变化{changed}条；脚本已提交，场景未改。'),
]
result=dict(status='awaiting_camera_pixel_confirmation',offline_input_pipeline_accepted=True,
    acceptance_basis='Explicit user clarification; historical numerical gripper gate is preserved as a model finding.',
    offline=offline,camera_review=dict(points_file='cam_points_proposed.json',confirmed=False,point_count=10,
        red_corner_detection_episodes=scan['detected'],required_episodes=50),
    closed_loop=dict(status='not_started',real_completed=0,real_required=96,random_completed=0,random_required=100,
        results=None,success_rate=None,extra_categories=decision['requested_closed_loop_categories']),
    acceptance=acceptance,commit=audit['head'],protected_audit_change_count=changed)
dump(out,'results.json',result)
lines=['# 新权重003000评测：第1步输入核对通过，第2步等待像素确认','',
    '**按用户澄清，第1步已确认喂法正确，继续执行。夹爪开合不稳保留为模型表现发现，不再拦住后续评测。**',
    '',
    '第1步已有证据：缺失键0、多余键0；相对动作和加回当前状态两个开关都关闭；全黑图和换状态对照有效；物理右臂前10步平均误差1.493个百分点，固定姿态参照16.722。夹爪开合一致率75.4%，主要开合时机仅8/30落在真人前后约0.33秒内。原始测量和此前的数值判定均保留，未改数字。',
    '',
    '第2步已从当前场景的红框四条几何体与桌面读取10个点的世界坐标：红胶带外沿4角、内沿4角、桌面可见后沿2角。靠相机的桌角出画，所以没有使用；贴图装饰、篮筐和被遮住的底座原点也没有当作已知对应点。红框外角由色块边界估计、内角由各边中段的胶带宽度估计；左下角色块有断口，因此尤其需要查看编号4和8。',
    '',
    f"已扫描50条示范的第0帧，{scan['detected']}/50提取成功。9、10的真机像素是人工估计，尚待用户确认。所有10个点都标为未确认。",
    '',
    '**待核对图片：[cam_points_review.jpg](cam_points_review.jpg)。底部有红框放大图；青色1–4为外沿，黄色5–8为内沿，绿色9、10为桌面后沿端角。详细坐标：[cam_points_review.md](cam_points_review.md)。**',
    '',
    '本阶段使用CPU离屏渲染，没有桌面弹窗；未拟合相机、未修改任何场景、未运行场景生成脚本。按原方案保留的人工确认条件，当前停在这里。第3、4步尚未开展，仿真成功率和仿真图可信程度仍不确定。',
    '',
    '后续闭环将单列“搬运途中掉落”和“到了红框上方迟迟不松手”。逐局保存首次夹起、到框上方、松开、掉落的时间，以及到框上方后等了多久；单列超过5秒才松开和直到结束仍未松开的情况。具体事件口径会在试跑前固定并写进结果。',
    '',
    '| 第5节验收项 | 当前状态 | 说明 |','|---|---|---|']
for c in acceptance:lines.append(f"| {c['number']} | {c['status']} | {c['reason']} |")
lines += ['',f"本阶段脚本提交：`{audit['head']}`。受保护目录新增、移除或修改条目合计{changed}，详情见 audit_resume_before.json 和 audit_resume_after.json。",
    '', '产出完整目录：', '',
    '- 5090：`/home/ums-5090/wyt/piper_kit/runs/eval_003000/`。',
    '- 本机：`/home/wyt/桌面/YQ_robot/outputs/eval_003000/`。',
    '- 上一轮停止报告、results.json和原校验清单保留在 `step1_stop_snapshot/`；原始 offline_results.json、输入/预测npz未改。',
    '', '方案外发现：模型 robot_plate_R 的位置仍是校准前值，base_link_R 已是校准后值。这里只记录，未修复，也不使用底板角点对齐相机。',
    '', '不确定：10个点几乎都在同一平面，且8个点集中在小红框附近，相机高度与焦距可能仍缺少约束；后续会同时报告逐点误差和拟合稳定性。',
    '', '一句话结论：输入喂法已按用户要求核对通过，目前在相机对应点确认环节；尚不能给出这份权重的仿真成功率。']
(out/'summary.md').write_text('\n'.join(lines)+'\n')
print(json.dumps(dict(status=result['status'],step1_accepted=True,protected_changes=changed,commit=audit['head']),ensure_ascii=False))
