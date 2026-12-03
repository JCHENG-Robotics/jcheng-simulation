"""Plan03 camera calibration: explicit review gate before fitting or scene writes."""
from __future__ import annotations
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import sys

from pi05_offline_check import ROOT, DEFAULT_OUT, safe_runtime, dump
safe_runtime(DEFAULT_OUT)
os.environ.update(MUJOCO_GL='egl', CUDA_VISIBLE_DEVICES='',
    __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/50_mesa.json',
    LIBGL_ALWAYS_SOFTWARE='1', MESA_SHADER_CACHE_DISABLE='true', LP_NUM_THREADS='4',
    SCENE='single_arm_box_photo.xml')
sys.path.insert(0,str(ROOT/'mujoco'))
import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from replay_kit import set_arm_state

OUT=DEFAULT_OUT
SCENE=ROOT/'mujoco/scenes/single_arm_box_photo.xml'


def font(size):
    return ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',size)


def choose_software_egl():
    from mujoco.egl import egl_ext as E
    addr=E.eglGetProcAddress(b'eglQueryDeviceStringEXT')
    query=ctypes.CFUNCTYPE(ctypes.c_char_p,ctypes.c_void_p,ctypes.c_int)(addr)
    for i,dev in enumerate(E.eglQueryDevicesEXT()):
        if b'EGL_MESA_device_software' in (query(dev,0x3055) or b''):
            os.environ['MUJOCO_EGL_DEVICE_ID']=str(i)
            return
    raise RuntimeError('No software EGL device; refusing unannounced GPU fallback')


def first_frame_model():
    assert mj.__version__=='3.17.0'
    data=np.load(OUT/'offline_inputs.npz')
    samples=json.loads((OUT/'offline_samples.json').read_text())
    i=next(i for i,s in enumerate(samples) if s['episode']==3 and s['frame']==0)
    m=mj.MjModel.from_xml_path(str(SCENE));d=mj.MjData(m)
    set_arm_state(m,d,data['states'][i])
    replay=json.loads((ROOT/'runs/replay_1123_v2/results.json').read_text())
    r=next(r for r in replay['results'] if r['episode']==3)
    a=int(m.jnt_qposadr[m.joint('target_free').id]);yaw=r['initial_yaw_rad']
    # No physics advance or file edit; exact FK only.
    d.qpos[a:a+2]=r['initial_xy']
    d.qpos[a+3:a+7]=[np.cos(yaw/2),0,0,np.sin(yaw/2)]
    mj.mj_forward(m,d)
    return data['images_top'][i].copy(),m,d


def inspect():
    image,m,d=first_frame_model()
    Image.fromarray(image).save(OUT/'cam_real_ep03_f0000.png')
    records=[]
    for i in range(m.ngeom):
        name=m.geom(i).name or f'geom_{i}'
        if any(t in name for t in ('table','line_','base','plate','main_cam','strip','divider')):
            records.append(dict(id=i,name=name,type=int(m.geom_type[i]),body=m.body(int(m.geom_bodyid[i])).name,
                world_xyz=d.geom_xpos[i].tolist(),world_rotation=d.geom_xmat[i].reshape(3,3).tolist(),
                half_size=m.geom_size[i].tolist(),mesh_id=int(m.geom_dataid[i]),mat_id=int(m.geom_matid[i])))
    bodies={name:d.xpos[m.body(name).id].tolist() for name in ('base_link','base_link_R','main_cam','main_cam_body','goal_frame')}
    cameras={m.camera(i).name:dict(position=d.cam_xpos[i].tolist(),rotation=d.cam_xmat[i].reshape(3,3).tolist(),fovy=float(m.cam_fovy[i])) for i in range(m.ncam)}
    dump(OUT,'cam_scene_geometry.json',dict(scene=str(SCENE),scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
        geometries=records,bodies=bodies,cameras=cameras))
    texture=ROOT/'mujoco/assets/tex/table_photo.png'
    with Image.open(texture) as im:
        im.convert('RGB').save(OUT/'cam_table_texture.jpg',quality=95)
    choose_software_egl()
    with mj.Renderer(m,height=480,width=640) as renderer:
        from OpenGL import GL
        gl=GL.glGetString(GL.GL_RENDERER).decode()
        assert 'llvmpipe' in gl.lower() or 'softpipe' in gl.lower(),gl
        renderer.update_scene(d,camera='main_cam')
        sim=renderer.render().copy()
        Image.fromarray(sim).save(OUT/'cam_before_ep03_f0000.png')
    dump(OUT,'cam_review_runtime.json',dict(python=sys.executable,mujoco=mj.__version__,gl_renderer=gl,
        scene_written=False,physics_advanced=False,renderer_count=1,window=False))
    print(json.dumps(dict(geometries=records,bodies=bodies,cameras=cameras,gl_renderer=gl),ensure_ascii=False,indent=2))


def goal_corners(image):
    import cv2
    hsv=cv2.cvtColor(image,cv2.COLOR_RGB2HSV)
    mask=(((hsv[:,:,0]<=15)|(hsv[:,:,0]>=170))&(hsv[:,:,1]>75)&(hsv[:,:,2]>40)).astype(np.uint8)*255
    roi=np.zeros(mask.shape,np.uint8);roi[180:270,410:530]=255
    mask=cv2.bitwise_and(mask,roi)
    yy,xx=np.nonzero(mask);assert len(xx)>100
    hull=cv2.convexHull(np.column_stack([xx,yy]).astype(np.int32))
    approx=cv2.approxPolyDP(hull,.025*cv2.arcLength(hull,True),True).reshape(-1,2).astype(float)
    while 4<len(approx)<=6:
        lengths=np.linalg.norm(np.roll(approx,-1,axis=0)-approx,axis=1)
        k=int(np.argmin(lengths))
        assert lengths[k]<.4*np.median(lengths),'No clearly short bevel to reconstruct'
        approx=np.roll(approx,1-k,axis=0)
        a,b,c,e=approx[:4]
        v=b-a;u=e-c
        t=np.linalg.solve(np.column_stack([v,-u]),c-a)[0]
        corner=a+t*v
        approx=np.concatenate([approx[:1],corner[None],approx[3:]])
    assert len(approx)==4,approx.tolist()
    ids=[np.argmin(approx.sum(axis=1)),np.argmax(approx[:,0]-approx[:,1]),
         np.argmax(approx.sum(axis=1)),np.argmin(approx[:,0]-approx[:,1])]
    assert len(set(ids))==4
    outer=approx[ids]
    # A tape gap must not be painted shut or mistaken for absence of an inner edge.
    # Rectify the outer quad, then estimate the four inner boundaries from median
    # widths along the middle 60% of each tape side, excluding all four corners.
    square=np.array([[0,0],[200,0],[200,200],[0,200]],np.float32)
    transform=cv2.getPerspectiveTransform(outer.astype(np.float32),square)
    rect=cv2.warpPerspective(mask,transform,(201,201),flags=cv2.INTER_NEAREST)
    left=[];right=[];top=[];bottom=[]
    for row in range(40,161):
        positions=np.flatnonzero(rect[row,:60])
        if len(positions):left.append(positions.max()+.5)
        positions=np.flatnonzero(rect[row,141:])
        if len(positions):right.append(positions.min()+141-.5)
    for col in range(40,161):
        positions=np.flatnonzero(rect[:60,col])
        if len(positions):top.append(positions.max()+.5)
        positions=np.flatnonzero(rect[141:,col])
        if len(positions):bottom.append(positions.min()+141-.5)
    assert min(map(len,(left,right,top,bottom)))>30
    a,b,c,e=map(float,map(np.median,(left,right,top,bottom)))
    inner_rect=np.array([[a,c],[b,c],[b,e],[a,e]],np.float32)
    inner=cv2.perspectiveTransform(inner_rect[None],np.linalg.inv(transform))[0].astype(float)
    return outer,inner,mask


def world_points(m,d):
    ids={n:m.geom(n).id for n in ('line_x0','line_x1','line_y0','line_y1')}
    for i in ids.values():
        assert np.allclose(d.geom_xmat[i].reshape(3,3),np.eye(3))
    x0,x1,y0,y1=[ids[n] for n in ('line_x0','line_x1','line_y0','line_y1')]
    outer=[min(d.geom_xpos[i,0]-m.geom_size[i,0] for i in ids.values()),
           max(d.geom_xpos[i,0]+m.geom_size[i,0] for i in ids.values()),
           min(d.geom_xpos[i,1]-m.geom_size[i,1] for i in ids.values()),
           max(d.geom_xpos[i,1]+m.geom_size[i,1] for i in ids.values())]
    inner=[d.geom_xpos[x0,0]+m.geom_size[x0,0],d.geom_xpos[x1,0]-m.geom_size[x1,0],
           d.geom_xpos[y0,1]+m.geom_size[y0,1],d.geom_xpos[y1,1]-m.geom_size[y1,1]]
    z=max(d.geom_xpos[i,2]+m.geom_size[i,2] for i in ids.values())
    def ring(bounds):
        a,b,c,e=bounds
        return [[a,e,z],[b,e,z],[b,c,z],[a,c,z]]
    points=ring(outer)+ring(inner)
    table=m.geom('table_top').id
    assert np.allclose(d.geom_xmat[table].reshape(3,3),np.eye(3))
    center=d.geom_xpos[table];size=m.geom_size[table]
    points += [(center+np.array([-size[0],size[1],size[2]])).tolist(),
               (center+np.array([size[0],size[1],size[2]])).tolist()]
    return np.asarray(points),outer,inner


def projection(m,d,points):
    i=m.camera('main_cam').id
    local=(points-d.cam_xpos[i])@d.cam_xmat[i].reshape(3,3)
    depth=-local[:,2]
    assert (depth>0).all()
    f=240/np.tan(np.radians(m.cam_fovy[i]/2))
    return np.column_stack([320+f*local[:,0]/depth,240-f*local[:,1]/depth])


def overlay(image,pixels,zoom=False):
    image=Image.fromarray(image).resize((1280,960))
    draw=ImageDraw.Draw(image)
    # Label tape corners in the zoom below; full view shows uncluttered point markers.
    for i,(x,y) in enumerate(pixels):
        x*=2;y*=2
        color='#15e9e9' if i<4 else '#ffdc25' if i<8 else '#6dff5b'
        draw.ellipse((x-5,y-5,x+5,y+5),outline=color,width=3)
        if i>=8:
            draw.rectangle((x-17,y-39,x+24,y-7),fill='#122338')
            draw.text((x-11,y-38),str(i+1),fill=color,font=font(25))
    return image


def zoom_overlay(image,pixels):
    tape=pixels[:8]
    x0,y0=np.floor(tape.min(axis=0)-18).astype(int)
    x1,y1=np.ceil(tape.max(axis=0)+18).astype(int)
    tile=Image.fromarray(image).crop((x0,y0,x1,y1)).resize((760,420))
    draw=ImageDraw.Draw(tile)
    transformed=(tape-[x0,y0])*[760/(x1-x0),420/(y1-y0)]
    # Outer four labels outside; inner four labels inside the frame.
    for i,(x,y) in enumerate(transformed):
        color='#15e9e9' if i<4 else '#ffdc25'
        dx,dy=([(-52,-35),(30,-35),(30,20),(-52,20)][i] if i<4 else
               [(22,16),(-45,16),(-45,-45),(22,-45)][i-4])
        lx,ly=x+dx,y+dy
        draw.line([(x,y),(lx+15,ly+16)],fill=color,width=3)
        draw.ellipse((x-5,y-5,x+5,y+5),outline=color,width=3)
        draw.rounded_rectangle((lx-3,ly-3,lx+34,ly+33),radius=5,fill='#10243a')
        draw.text((lx+4,ly-2),str(i+1),fill=color,font=font(27))
    return tile


def review():
    import pandas as pd
    from pi05_offline_check import DATA,read_camera
    real,m,d=first_frame_model()
    sim=np.asarray(Image.open(OUT/'cam_before_ep03_f0000.png').convert('RGB'))
    outer,inner,mask=goal_corners(real)
    Image.fromarray(mask).save(OUT/'cam_red_mask_ep03.png')
    # These two image-space coordinates are proposed manually, not world coordinates.
    table_pixels=np.asarray([[153.,145.],[572.,175.]])
    real_pixels=np.concatenate([outer,inner,table_pixels])
    world,outer_bounds,inner_bounds=world_points(m,d)
    sim_pixels=projection(m,d,world)
    labels=['红框外沿左上角','红框外沿右上角','红框外沿右下角','红框外沿左下角',
            '红框内沿左上角','红框内沿右上角','红框内沿右下角','红框内沿左下角',
            '桌面后沿左端角','桌面后沿右端角']
    points=[dict(id=i+1,name=labels[i],world_xyz=world[i].tolist(),real_xy=real_pixels[i].tolist(),
        before_sim_xy=sim_pixels[i].tolist(),
        source='goal_frame four geoms top-face edges' if i<8 else 'table_top center plus signed half-size',
        pixel_method='HSV red hull outer corners; median side-width inner corners; USER CONFIRMATION REQUIRED' if i<8 else 'manual proposal; USER CONFIRMATION REQUIRED',
        confirmed=False) for i in range(10)]
    dump(OUT,'cam_points_proposed.json',dict(status='awaiting_user_pixel_confirmation',episode=3,frame=0,
        scene=str(SCENE),scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
        camera_xml_sha256=hashlib.sha256((ROOT/'mujoco/parts/main_cam.xml').read_bytes()).hexdigest(),
        points=points,outer_bounds=outer_bounds,inner_bounds=inner_bounds,
        note='10 points, nearly coplanar; 8 tape corners are clustered, so focal/height estimates may remain weakly constrained. Near-camera table corners lie outside the real image. No texture landmarks, basket corners, or hidden base origins are treated as surveyed points.'))
    metadata=pd.concat([pd.read_parquet(p) for p in sorted((DATA/'meta/episodes').rglob('*.parquet'))]).set_index('episode_index')
    scan=[];previews={}
    for eid in range(50):
        frames,receipts=read_camera(metadata.loc[eid].to_dict(),'top',[0])
        try:
            oc,ic,_=goal_corners(frames[0])
            scan.append(dict(episode=eid,status='ok',outer_xy=oc.tolist(),inner_xy=ic.tolist(),decode=receipts[0]))
        except (AssertionError,ValueError) as exc:
            scan.append(dict(episode=eid,status='not_detected',error=str(exc),decode=receipts[0]))
        if eid in (0,3,12,20,24,33,45,49):previews[eid]=frames[0]
    valid=[r for r in scan if r['status']=='ok']
    values=np.asarray([r['outer_xy']+r['inner_xy'] for r in valid])
    dump(OUT,'cam_red_corners_50.json',dict(total=50,detected=len(valid),
        corner_std_xy_px=values.std(axis=0).tolist(),corner_min_xy_px=values.min(axis=0).tolist(),
        corner_max_xy_px=values.max(axis=0).tolist(),episodes=scan))
    contact=Image.new('RGB',(1280,560),'#f0f3f7');draw=ImageDraw.Draw(contact)
    for i,(eid,frame) in enumerate(previews.items()):
        x=(i%4)*320;y=(i//4)*280
        draw.text((x+5,y+4),f'ep{eid:02d} 第0帧',fill='#10243a',font=font(19))
        contact.paste(Image.fromarray(frame).resize((320,240)),(x,y+32))
    contact.save(OUT/'cam_first_frames_contact_sheet.jpg',quality=95)
    real_overlay=overlay(real,real_pixels);real_overlay.save(OUT/'cam_points_real_overlay.png')
    canvas=Image.new('RGB',(1600,1190),'#edf2f7');draw=ImageDraw.Draw(canvas)
    draw.text((20,10),'第2步：对应点待确认（尚未拟合、尚未改相机）',font=font(27),fill='#10243a')
    draw.text((20,50),'真机 ep03 第0帧',font=font(23),fill='#10243a')
    draw.text((820,50),'当前仿真，同一关节姿态与初始盒子位置',font=font(23),fill='#10243a')
    canvas.paste(real_overlay.resize((800,600)),(0,90))
    canvas.paste(overlay(sim,sim_pixels).resize((800,600)),(800,90))
    draw.text((20,703),'真机红框放大：1–4 外沿，5–8 内沿',font=font(23),fill='#10243a')
    draw.text((820,703),'仿真红框放大：编号对应同一个世界点',font=font(23),fill='#10243a')
    canvas.paste(zoom_overlay(real,real_pixels),(20,745))
    canvas.paste(zoom_overlay(sim,sim_pixels),(820,745))
    canvas.save(OUT/'cam_points_review.jpg',quality=97)
    md=['# 俯视相机对应点：等待 wyt 确认','',
        '图：cam_points_review.jpg。左右分别是真机和当前仿真；底部是红框放大。第9、10点是可见的桌面后沿两角；靠相机的桌角已经出画。',
        '', '1–4是红胶带外沿，5–8是内沿；均由红色区域自动提取。9、10是人工估计的像素位置，必须确认。世界坐标全部从当前加载模型读取，没有手填。',
        '', '| 编号 | 点 | 真机像素(x,y) | 模型世界坐标(x,y,z)，米 |', '|---|---|---|---|']
    for r in points:
        md.append(f"| {r['id']} | {r['name']} | ({r['real_xy'][0]:.1f}, {r['real_xy'][1]:.1f}) | ({r['world_xyz'][0]:.4f}, {r['world_xyz'][1]:.4f}, {r['world_xyz'][2]:.4f}) |")
    md += ['',f'已扫描50条示范的第0帧，成功提取红框内外角 {len(valid)}/50。逐条结果保存在 cam_red_corners_50.json。',
        '', '请确认：1–8是否落在对应的红胶带内/外角，9、10是否是桌面后沿真实端角。尤其第10点附近有别的桌子，需确认没有选错边。点不准确时可按“编号：向左/右/上/下多少像素”说明；原图640×480像素。',
        '', '这些点接近同一平面，且8个点集中在一个小红框上，相机焦距和高度可能仍不容易唯一确定；后续会如实报告拟合误差与稳定性，不用低误差掩盖坐标不确定性。',
        '', '方案外观察：robot_plate_R 的模型位置仍是校准前值，而 base_link_R 已更新。此处只记录，不改底座或底板；也不使用底板角点作为校准依据。',
        '', '此阶段未拟合、未写相机文件、未运行场景生成脚本。']
    (OUT/'cam_points_review.md').write_text('\n'.join(md)+'\n')
    print(json.dumps(dict(status='awaiting_user_pixel_confirmation',point_count=10,red_detected=len(valid),
        proposed_pixels=real_pixels.tolist(),world_xyz=world.tolist()),ensure_ascii=False,indent=2))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['inspect','review'])
    args=p.parse_args()
    if args.mode=='inspect':inspect()
    elif args.mode=='review':review()
