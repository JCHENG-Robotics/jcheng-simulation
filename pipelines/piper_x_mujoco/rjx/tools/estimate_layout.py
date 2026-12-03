#!/usr/bin/env python3
"""Plan 02 A1/A2: read frozen evidence; never modify scene files."""
from __future__ import annotations
import argparse, ctypes, hashlib, json, os, sys
from pathlib import Path
sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'runs/layout_1123'
DATA = Path.home() / 'dataset/1123-50'
RUN = ROOT / 'runs/replay_1123'
# CPU-only EGL; no window, no shader caches outside the permitted output tree.
os.environ.update(MUJOCO_GL='egl', PYTHONDONTWRITEBYTECODE='1',
                  __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/50_mesa.json',
                  LIBGL_ALWAYS_SOFTWARE='1', MESA_SHADER_CACHE_DISABLE='true',
                  CUDA_VISIBLE_DEVICES='', LP_NUM_THREADS='4')
import av
import mujoco as mj
import numpy as np
import pandas as pd
from PIL import Image, ImageDraw, ImageFont


def runtime():
    assert Path(sys.executable).absolute() == Path.home()/'wyt/envs/lr_mj317/bin/python'
    assert mj.__version__ == '3.17.0'
    assert OUT.is_dir()


def save_json(name, value):
    (OUT/name).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def font(size):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size)


def metadata():
    key='videos/observation.images.top/'
    cols=['episode_index','length',key+'chunk_index',key+'file_index',key+'from_timestamp']
    df=pd.concat([pd.read_parquet(p,columns=cols) for p in sorted((DATA/'meta/episodes').rglob('*.parquet'))])
    assert sorted(df.episode_index.tolist())==list(range(50))
    return {int(r['episode_index']):r for r in df.to_dict('records')}


def real_frame(meta, eid, index):
    r=meta[eid]; key='videos/observation.images.top/'
    assert 0<=index<int(r['length'])
    path=DATA/f"videos/observation.images.top/chunk-{int(r[key+'chunk_index']):03d}/file-{int(r[key+'file_index']):03d}.mp4"
    target=float(r[key+'from_timestamp'])+index/30
    with av.open(str(path)) as c:
        s=c.streams.video[0]; s.thread_type='AUTO'
        c.seek(max(0,int((target-1/30)/s.time_base)), stream=s, backward=True, any_frame=False)
        best=None
        for f in c.decode(s):
            if f.pts is None: continue
            timestamp=float(f.pts*s.time_base)
            delta=abs(timestamp-target)
            if best is None or delta<best[0]: best=(delta,f.to_ndarray(format='rgb24'),timestamp)
            if timestamp>=target: break
        assert best is not None and best[0]<1/60+1e-4,(eid,index,target,best[0] if best else None)
    return Image.fromarray(best[1]), dict(episode=eid,frame=index,target_seconds=target,
        decoded_seconds=best[2],error_seconds=best[0],video=str(path))


def stats(a):
    a=np.asarray(a,dtype=float)
    assert len(a) and np.isfinite(a).all()
    return dict(n=len(a),mean=a.mean(axis=0).tolist(),median=np.median(a,axis=0).tolist(),
        std=a.std(axis=0).tolist(),min=a.min(axis=0).tolist(),max=a.max(axis=0).tolist(),
        q05=np.quantile(a,.05,axis=0).tolist(),q95=np.quantile(a,.95,axis=0).tolist())


def geometry(m):
    d=mj.MjData(m);mj.mj_forward(m,d)
    g={n:m.geom(n).id for n in ('line_x0','line_x1','line_y0','line_y1')}
    p=d.geom_xpos; sz=m.geom_size
    inner=[p[g['line_x0'],0]+sz[g['line_x0'],0],p[g['line_x1'],0]-sz[g['line_x1'],0],
           p[g['line_y0'],1]+sz[g['line_y0'],1],p[g['line_y1'],1]-sz[g['line_y1'],1]]
    outer=[min(p[i,0]-sz[i,0] for i in g.values()),max(p[i,0]+sz[i,0] for i in g.values()),
           min(p[i,1]-sz[i,1] for i in g.values()),max(p[i,1]+sz[i,1] for i in g.values())]
    return dict(inner_xy=inner,outer_xy=outer,center_xy=[sum(inner[:2])/2,sum(inner[2:])/2],
                base_xyz=d.xpos[m.body('base_link_R').id].tolist())


def choose_software_egl():
    from mujoco.egl import egl_ext as E
    addr=E.eglGetProcAddress(b'eglQueryDeviceStringEXT')
    query=ctypes.CFUNCTYPE(ctypes.c_char_p,ctypes.c_void_p,ctypes.c_int)(addr)
    for i,dev in enumerate(E.eglQueryDevicesEXT()):
        if b'EGL_MESA_device_software' in (query(dev,0x3055) or b''):
            os.environ['MUJOCO_EGL_DEVICE_ID']=str(i);return
    raise RuntimeError('CPU EGL software device missing; do not use a GPU fallback')


def red_mask(im,roi):
    # PIL uses hue 0..255; explicitly convert to OpenCV's documented 0..180 scale.
    hsv=np.asarray(im.convert('HSV')).astype(float);h=hsv[:,:,0]*180/255
    mask=((h<=10)|(h>=170))&(hsv[:,:,1]>100)&(hsv[:,:,2]>60)
    x0,y0,x1,y1=roi;keep=np.zeros(mask.shape,dtype=bool);keep[y0:y1,x0:x1]=True
    return mask&keep


def preview(meta):
    for eid in (0,49):
        im,record=real_frame(meta,eid,0);im.save(OUT/f'preview_ep{eid:02d}.png')
        print(record,flush=True)


def analyze(meta,roi):
    payload=json.loads((RUN/'results.json').read_text());records=payload['results']
    ok=[r for r in records if r['status']=='ok']
    releases=[r for r in ok if r.get('release_xy') is not None]
    release=stats([r['release_xy'] for r in releases])
    release['episode_ids']=[r['episode'] for r in releases]
    assert np.max(np.abs(np.array(release['mean'])-[.9649,.1687]))<.001
    initial=stats([r['initial_xy'] for r in ok]);initial['episode_ids']=[r['episode'] for r in ok]
    yaw=(np.array([r['initial_yaw_deg'] for r in ok])+90)%180-90
    yaw=np.where(yaw<=-90,yaw+180,yaw)
    initial['yaw_deg']=stats(yaw)
    bins=[-90,-60,-30,0,30,60,90]
    initial['yaw_histogram']={'edges_deg':bins,'counts':np.histogram(yaw,bins)[0].tolist(),
        'folded_values':[dict(episode=r['episode'],yaw_deg=float(y)) for r,y in zip(ok,yaw)]}
    m=mj.MjModel.from_xml_path(str(ROOT/'mujoco/scenes/single_arm_box.xml'))
    a=int(m.jnt_qposadr[m.joint('target_free').id]);land=[];excluded=[]
    for r in ok:
        if not r['picked'] or r['final_tilt_deg']>=15 or r.get('t_release') is None:
            excluded.append(dict(episode=r['episode'],picked=r['picked'],final_tilt_deg=r['final_tilt_deg'],t_release=r.get('t_release')));continue
        with np.load(RUN/f"traj/ep{r['episode']:02d}.npz") as tr:
            idx=r['t_release']+30
            assert idx<len(tr['qpos']),(r['episode'],idx,len(tr['qpos']))
            xyz=tr['qpos'][idx,a:a+3]
            land.append(dict(episode=r['episode'],frame=idx,box_xyz=xyz.tolist()))
    landing=stats([x['box_xyz'][:2] for x in land]);landing['records']=land;landing['excluded']=excluded
    current=geometry(m);median=np.array(release['median']);base=np.array(current['base_xyz'][:2])
    centers=[];decode=[];thumbs=Image.new('RGB',(5*320,10*260),'white')
    for eid in range(50):
        im,rec=real_frame(meta,eid,0);decode.append(rec)
        mask=red_mask(im,roi);yy,xx=np.nonzero(mask)
        assert len(xx)>100,(eid,'red tape not found')
        record=dict(episode=eid,red_pixels=len(xx),center_px=[float(xx.mean()),float(yy.mean())],
            bbox_px=[int(xx.min()),int(yy.min()),int(xx.max()+1),int(yy.max()+1)])
        centers.append(record)
        draw=ImageDraw.Draw(im);draw.rectangle(record['bbox_px'],outline='#00ff40',width=2)
        cx,cy=record['center_px'];draw.ellipse((cx-3,cy-3,cx+3,cy+3),fill='blue')
        tile=Image.new('RGB',(320,260),'white');tile.paste(im.resize((320,240)),(0,20))
        ImageDraw.Draw(tile).text((5,0),f'ep{eid:02d}',font=font(16),fill='black')
        thumbs.paste(tile,((eid%5)*320,(eid//5)*260))
        print(f'pixel scan ep{eid:02d}',flush=True)
    thumbs.save(OUT/'red_frame_50_contact_sheet.jpg',quality=94)
    cs=stats([r['center_px'] for r in centers]);bs=stats([r['bbox_px'] for r in centers])
    med=np.array(cs['median']);outliers=[]
    for r in centers:
        delta=np.array(r['center_px'])-med;r['offset_from_median_px']=delta.tolist()
        if np.max(np.abs(delta))>5:outliers.append(r['episode'])
    pixels=dict(roi_xyxy=roi,hsv_threshold='H in [0,10] or [170,180], S>100,V>60; H scaled to 0..180',
        center_stats_px=cs,bbox_stats_px=bs,episodes=centers,outliers_over_5px=outliers,
        conclusion=('50 条起始画面的红框位置稳定，未见挪动证据。' if max(cs['std'])<3 and not outliers
                    else '像素位置有变化；需结合 contact sheet 判断遮挡、相机变化或红框移动，不能仅凭中心认定挪动。'))
    save_json('red_frame_pixels.json',pixels)
    pd.DataFrame([dict(episode=r['episode'],red_pixels=r['red_pixels'],cx=r['center_px'][0],cy=r['center_px'][1],
        x0=r['bbox_px'][0],y0=r['bbox_px'][1],x1=r['bbox_px'][2],y1=r['bbox_px'][3]) for r in centers]).to_csv(OUT/'red_frame_pixels.csv',index=False)
    estimate=dict(units='meters unless explicitly px/deg; std uses ddof=0',
        evidence_limit='release_xy is reconstructed from real joint records using the frozen simulated arm; not a direct surveyed frame center. H1/H2 remain undecided.',
        release_xy=release,settled_box_xy_at_release_plus_30=landing,initial_box=initial,
        estimated_real_frame_center=dict(method='median release_xy',world_axes_at_frozen_base=median.tolist(),
            offset_from_base_in_world_axes=(median-base).tolist(),
            offset_in_base_local_axes=(base-median).tolist(),
            tape_measure_distances_cm=[float((base[0]-median[0])*100),float((median[1]-base[1])*100)]),
        current_sim_frame=current,estimated_minus_sim_xy=(median-np.array(current['center_xy'])).tolist(),
        red_frame_pixels=pixels,
        tilted_episode_ids=[r['episode'] for r in ok if r['final_tilt_deg']>=15])
    save_json('layout_estimate.json',estimate);save_json('real_frame_decode.json',decode)
    print('A1_STATS',json.dumps({k:estimate[k] for k in ('release_xy','estimated_real_frame_center','estimated_minus_sim_xy','initial_box')},ensure_ascii=False),flush=True)
    return records,estimate


def render_outputs(meta, records,estimate):
    choose_software_egl()
    m=mj.MjModel.from_xml_path(str(ROOT/'mujoco/scenes/single_arm_box_photo.xml'));d=mj.MjData(m)
    base=mj.MjModel.from_xml_path(str(ROOT/'mujoco/scenes/single_arm_box.xml'))
    assert m.nq==base.nq
    assert [m.joint(i).name for i in range(m.njnt)]==[base.joint(i).name for i in range(base.njnt)]
    with mj.Renderer(m,height=960,width=1280) as renderer:
        from OpenGL import GL
        gl=GL.glGetString(GL.GL_RENDERER).decode();assert 'llvmpipe' in gl.lower() or 'softpipe' in gl.lower(),gl
        save_json('render_runtime.json',dict(python=sys.executable,mujoco=mj.__version__,gl_renderer=gl,
            egl_device=os.environ['MUJOCO_EGL_DEVICE_ID'],one_renderer=True,window=False))
        pair=Image.new('RGB',(1280,5*520+70),'#f2f5f8');pdw=ImageDraw.Draw(pair)
        pdw.text((20,10),'松手后 15 帧（0.5 秒）：左是真机，右是原场景仿真',font=font(27),fill='#10243a')
        compare=[]
        for row,eid in enumerate((8,12,20,33,45)):
            r=next(r for r in records if r['episode']==eid);index=r['t_release']+15
            real,record=real_frame(meta,eid,index);compare.append(record)
            with np.load(RUN/f'traj/ep{eid:02d}.npz') as tr:d.qpos[:]=tr['qpos'][index]
            d.qvel[:]=0;mj.mj_forward(m,d);renderer.update_scene(d,camera='main_cam')
            sim=Image.fromarray(renderer.render()).resize((640,480))
            y=70+row*520;pdw.text((15,y),f'ep{eid:02d} · 帧 {index} · 真机',font=font(23),fill='#10243a')
            pdw.text((655,y),'仿真（尚未校准）',font=font(23),fill='#10243a')
            pair.paste(real,(0,y+40));pair.paste(sim,(640,y+40))
        pair.save(OUT/'release_real_vs_sim.jpg',quality=95)
        save_json('release_comparison_frames.json',compare)
        make_measure_sheet(m,d,renderer,estimate)


def make_measure_sheet(m,d,renderer,estimate):
    mj.mj_resetData(m,d)
    # Lift the arm in memory for visibility; this does not touch any XML or trajectory.
    for j,deg in ((2,55),(3,-85)):
        d.qpos[m.jnt_qposadr[m.joint(f'joint{j}_R').id]]=np.radians(deg)
    mj.mj_forward(m,d)
    cam=mj.MjvCamera();cam.type=mj.mjtCamera.mjCAMERA_FREE;cam.lookat[:]=[1.0,0.03,.38]
    cam.azimuth=90;cam.elevation=-90;cam.distance=1.25;cam.orthographic=1
    # MuJoCo free cameras take projection settings from model.vis.global_.
    m.vis.global_.orthographic=1;m.vis.global_.fovy=1.05
    renderer.update_scene(d,camera=cam)
    image=Image.fromarray(renderer.render());image.save(OUT/'measure_top_raw.png')
    # Use the actual renderer camera matrices, rather than guessing screen directions.
    cameras=renderer.scene.camera
    assert all(c.orthographic for c in cameras)
    pos=np.mean([c.pos for c in cameras],axis=0);forward=np.mean([c.forward for c in cameras],axis=0)
    up=np.mean([c.up for c in cameras],axis=0);right=np.cross(forward,up)
    top=np.mean([c.frustum_top for c in cameras]);bottom=np.mean([c.frustum_bottom for c in cameras])
    halfh=(top-bottom)/2;halfw=halfh*1280/960
    def project(x,y,z=.381):
        v=np.array([x,y,z])-pos
        return (int(60+640+np.dot(v,right)/halfw*640),int(140+480-np.dot(v,up)/halfh*480))
    sheet=Image.new('RGB',(1900,1280),'#f3f6fa');sheet.paste(image,(60,140));draw=ImageDraw.Draw(sheet)
    draw.text((55,25),'拿卷尺量哪里？—— 从正上方看右半张桌子',font=font(35),fill='#10243a')
    draw.text((55,85),'图中文字都是仿真当前值；实测请填右侧表。距离量桌面上的投影，不沿斜线量。',font=font(24),fill='#354a62')
    def label(point,text,color='#124d83',dx=8,dy=5):
        x,y=point;x+=dx;y+=dy;bb=draw.textbbox((x,y),text,font=font(22))
        draw.rectangle((bb[0]-4,bb[1]-3,bb[2]+4,bb[3]+3),fill='white');draw.text((x,y),text,font=font(22),fill=color)
    def line(a,b,color='#1266b0',width=4):draw.line([project(*a),project(*b)],fill=color,width=width)
    def arrow(a,b,text,offset=(0,0),color='#1266b0'):
        p=np.array(project(*a),float);q=np.array(project(*b),float);draw.line([tuple(p),tuple(q)],fill=color,width=4)
        v=q-p;length=np.linalg.norm(v)
        if length>0:
            u=v/length;n=np.array([-u[1],u[0]])
            for tip,direction in ((p,u),(q,-u)):
                draw.polygon([tuple(tip),tuple(tip+direction*12+n*5),tuple(tip+direction*12-n*5)],fill=color)
        label(tuple((p+q)/2),text,color,offset[0],offset[1])
    cur=geometry(m);x0,x1,y0,y1=cur['outer_xy'];bx,by=cur['base_xyz'][:2];cx,cy=cur['center_xy']
    line((1.3,-.43),(1.3,.43),'#00805c',6);line((.65,.43),(1.3,.43),'#8a3db0',6)
    label(project(1.3,-.29),'B 边  x=1.30 m','#00805c',-200,0)
    label(project(.67,.43),'C 边  y=0.43 m','#8a3db0',0,-35)
    A=project(bx,by);draw.ellipse((A[0]-8,A[1]-8,A[0]+8,A[1]+8),fill='#ffcc33',outline='black',width=2)
    label(A,'A：底座圆心 / 1 号转轴','#10243a',-255,10)
    for name,a,b in [('x 小侧',(x0,y0),(x0,y1)),('x 大侧',(x1,y0),(x1,y1)),
                      ('y 小侧',(x0,y0),(x1,y0)),('y 大侧',(x0,y1),(x1,y1))]:line(a,b,'#e83d45',3)
    label(project(x0,y0),'红框：四条外沿','#cf2935',-150,14)
    arrow((bx,by),(1.3,by),'M1  5.85 cm',(15,-35))
    arrow((bx,by),(bx,.43),'M2  43.0 cm',(15,0))
    arrow((x1,cy),(1.3,cy),'M3  25.0 cm',(-35,-34))
    arrow((cx,y1),(cx,.43),'M4  14.7 cm',(-155,0))
    arrow((x0,y0-.045),(x1,y0-.045),'M5x  15.5 cm',(-65,8))
    arrow((x0-.04,y0),(x0-.04,y1),'M5y  13.5 cm',(-190,-10))
    label(project(x1,y0),'M6：胶带宽 1.5 cm','#cf2935',35,35)
    draw.line([project(x1-.0075,y0+.03),project(x1+.05,y0-.04)],fill='#cf2935',width=3)
    box=m.body('target').pos
    corners=[project(box[0]+dx,box[1]+dy) for dx,dy in ((-.062,-.041),(.062,-.041),(.062,.041),(-.062,.041))]
    draw.line(corners+[corners[0]],fill='#b17a00',width=3)
    label(project(box[0],box[1]),'M7：盒子 12.4 × 8.2 × 4.5 cm','#6b4300',-290,70)
    draw.line([project(box[0],box[1]),project(box[0]-.08,box[1]-.065)],fill='#b17a00',width=3)
    arrow((bx,by-.08),(cx,by-.08),'M8x  26.9 cm',(-85,5),'#b45b00')
    arrow((cx+.035,by),(cx+.035,cy),'M8y  21.55 cm',(25,55),'#b45b00')
    for a,b in [((bx,by),(bx,by-.08)),((cx,cy),(cx,by-.08)),((cx,cy),(cx+.035,cy)),((bx,by),(cx+.035,by))]:
        p=np.array(project(*a),float);q=np.array(project(*b),float)
        for t in np.arange(0,1,.08):draw.line([tuple(p+(q-p)*t),tuple(p+(q-p)*min(t+.035,1))],fill='#b45b00',width=2)
    center_p=project(cx,cy);draw.ellipse((center_p[0]-4,center_p[1]-4,center_p[0]+4,center_p[1]+4),fill='#b45b00')
    draw.text((1390,150),'测量清单（单位：cm）',font=font(27),fill='#10243a')
    rows=[('M1','底座圆心 → B 边','5.85'),('M2','底座圆心 → C 边','43.0'),
          ('M3','红框外沿 → B 边','25.0'),('M4','红框外沿 → C 边','14.7'),
          ('M5','红框外尺寸：沿 x × 沿 y','15.5 × 13.5'),('M6','红胶带宽','1.5'),
          ('M7 选做','盒子长 × 宽 × 高','12.4 × 8.2 × 4.5'),
          ('M8 选做','底座 → 框中心：沿 x、沿 y','26.9、21.55')]
    for i,(num,desc,value) in enumerate(rows):
        y=210+i*103;draw.rounded_rectangle((1370,y,1860,y+91),radius=8,fill='white')
        draw.text((1385,y+5),f'{num}  {desc}',font=font(20),fill='#233b55')
        draw.text((1385,y+43),f'仿真 {value}；实测 ______',font=font(20),fill='#233b55')
    draw.text((70,1130),'M8 要拆成两段直角距离；框中心是两条中线交点。能量就量，最直接。',font=font(25),fill='#8f4700')
    draw.text((70,1180),'A 是桌面上的底座圆心。M1–M4 卷尺必须垂直于对应桌边，不能量斜边。',font=font(25),fill='#233b55')
    sheet.save(OUT/'measure_sheet.png')
    (OUT/'测量表.md').write_text('''# 真机测量表（方案 02，A 段）

先看同目录 measure_sheet.png。请填写 M1–M6；M7、M8 能量就量，M8 最直接。
所有数字填厘米（cm），尽量读到 0.1 cm。x、y 是图里与两条桌边垂直的方向。

| 编号 | 用什么量、从哪量到哪 | 仿真当前值（cm） | 真机实测（cm） |
|---|---|---|---|
| M1 | 用卷尺，从 A 底座圆心量到 B 边，沿 x、垂直于 B 边 | 5.85 | |
| M2 | 用卷尺，从 A 底座圆心量到 C 边，沿 y、垂直于 C 边 | 43.0 | |
| M3 | 用卷尺，从红框靠 B 边的那条胶带外沿量到 B 边 | 25.0 | |
| M4 | 用卷尺，从红框靠 C 边的那条胶带外沿量到 C 边 | 14.7 | |
| M5 | 用卷尺，红框最外边到对面最外边；沿 x、沿 y 各量一次 | 15.5 × 13.5 | x：　；y： |
| M6 | 用直尺，垂直胶带长度方向量宽度；不量厚度 | 1.5 | |
| M7（选做） | 用直尺，盒子长、宽、高各量一次 | 12.4 × 8.2 × 4.5 | |
| M8（选做） | 用卷尺，底座圆心到红框中心，拆成沿 x、沿 y 两段，不量斜线 | x：26.9；y：21.55 | x：　；y： |

量之前先认准两条边：B 边是右臂这一端的桌子短边；C 边见图，是 y=0.43 的桌边。
M1–M4 的卷尺要垂直于对应桌边，保持在桌面上方同一平面，别贴着机械臂斜着量。
红框距离一律从胶带**外沿**起量，不从胶带中间或内沿起量。

底座中心就是 1 号关节的转轴，也是底座圆盘中心。圆心够不到时，可先量底座圆盘直径，半径就是直径的一半。
如果量的是“桌边到靠近桌边的圆盘边”，再加半径，得到桌边到圆心的距离。
请别量到底座固定板的角。M8 的框中心可先量出外尺寸，各取一半画出两条中线，交点就是中心。

根据动作数据，M8 可能约为 x=27.54、y=16.97 cm；这是待卷尺核对的估计，别照着它填。
填完本表，或者直接把 M1–M8 的数字发给 Codex。收到数字并核对自洽后才开始 B 段。
''')


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--preview',action='store_true')
    ap.add_argument('--sheet-only',action='store_true')
    ap.add_argument('--roi',type=int,nargs=4,default=[420,185,520,265]);args=ap.parse_args()
    runtime();meta=metadata()
    if args.preview:preview(meta);return
    if args.sheet_only:
        choose_software_egl()
        m=mj.MjModel.from_xml_path(str(ROOT/'mujoco/scenes/single_arm_box_photo.xml'));d=mj.MjData(m)
        with mj.Renderer(m,height=960,width=1280) as renderer:
            make_measure_sheet(m,d,renderer,json.loads((OUT/'layout_estimate.json').read_text()))
        return
    records,estimate=analyze(meta,args.roi);render_outputs(meta,records,estimate)
    print('A1_A2_OUTPUTS_DONE',flush=True)


if __name__=='__main__':main()
