"""Fit tray-task initial box poses with frame-zero vision and stationary-camera FK anchors."""
from pathlib import Path
import sys
import json

import cv2 as cv
import mujoco as mj
import numpy as np
from PIL import Image,ImageDraw,ImageFont

from .survey import ROOT,dump
from .placement import clear_of_tray
BOX_TOP=.425

def angle(v):
    return float((np.degrees(np.arctan2(v[1],v[0]))+90)%180-90)

def unproject(m,d,cam,uv,z=BOX_TOP):
    i=m.camera(cam).id
    f=240/np.tan(np.radians(m.cam_fovy[i]/2))
    uv=np.array(uv)
    rays=np.c_[(uv[:,0]-320)/f,-(uv[:,1]-240)/f,np.full(len(uv),-1.)]
    rays=rays@d.cam_xmat[i].reshape(3,3).T
    o=d.cam_xpos[i]
    return (o+(z-o[2])/rays[:,2,None]*rays)[:,:2]

def detect(rgb,bg,pred):
    lab=cv.cvtColor(rgb,cv.COLOR_RGB2Lab)
    b=lab[:,:,2].astype(np.int16)
    yy,xx=np.ogrid[:480,:640]
    m=((b>133)&(b-bg>5)&(xx>387)&(xx<609)&(yy>195)&(yy<471)).astype(np.uint8)
    m=cv.morphologyEx(m,cv.MORPH_OPEN,np.ones((3,3),np.uint8))
    m=cv.morphologyEx(m,cv.MORPH_CLOSE,np.ones((11,11),np.uint8))
    contours,_=cv.findContours(m,cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)
    candidates=[]
    for c in contours:
        a=cv.contourArea(c)
        if not 180<a<4500: continue
        (x,y),(w,h),_=cv.minAreaRect(c)
        if min(w,h)<11 or max(w,h)>93: continue
        off=np.linalg.norm(np.array([x,y])-pred) if pred is not None else 0
        if off>100: continue
        score=a/(max(1,w*h)**.4)/(1+off/90)
        candidates.append((score,c.reshape(-1,2),np.array([x,y]),a))
    return max(candidates,default=None,key=lambda x:x[0])

def position_sheet(data,out):
    img=Image.new("RGB",(2480,3508),"white")
    draw=ImageDraw.Draw(img)
    path="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    def txt(x,y,s,size=40,color="#102638"):
        draw.text((x,y),str(s),font=ImageFont.truetype(path,size),fill=color)
    txt(150,110,"试剂盒起点摆位图",100)
    txt(150,258,"方案 12 · 1124-100 · A4 竖向打印 · 按标注厘米量，不按图上长度量",44)
    txt(150,349,"以盒子中心为准。B 是右臂这端的桌边，C 是与托盘长边平行的桌边。",40)
    txt(150,418,"方向角从 +X（朝 B 边）转向 +Y（朝 C 边）为正，标的是盒子长边。",40)
    box=np.array(data["bounds_xy"]); lo,hi=box
    def point(p):
        xy=(np.array(p)-lo)/(hi-lo)
        return np.array([390+xy[0]*1640,1570-xy[1]*930])
    for i in range(4):
        x=390+i*1640/3; y=1570-i*930/3
        draw.line((x,640,x,1570),fill="#688497",width=4)
        draw.line((390,y,2030,y),fill="#688497",width=4)
    def dot(p,r,c):
        x,y=point(p); draw.ellipse((x-r,y-r,x+r,y+r),fill=c)
    for r in data["poses"]:
        dot(r["xy"],9,"#487e9e" if r["method"]=="vision" else "#a45204")
    for r in data["cells"]:
        x,y=point(r["xy"]); txt(x-19,y-70,r["cell"],52,"#142a42")
    for r in data["evaluation"]:
        x,y=point(r["xy"]); dot(r["xy"],20,"#bf3d1e")
        q=np.radians(r["yaw_deg"]); end=(x+46*np.cos(q),y-46*np.sin(q))
        draw.line((x,y,*end),fill="#bf3d1e",width=7)
        txt(x+22,y-42,r["point"],39,"#a32a0f")
    txt(390,540,"↑ +Y 朝 C 边",48); txt(1670,1610,"+X 朝 B 边 →",48)
    txt(390,1690,"蓝点为首帧识别，橙点为夹爪姿态补位。红点为固定评测位。",38)
    txt(150,1830,"训练用 · 9 格中心",68); txt(1290,1830,"评测用 · 固定 6 点",68)
    txt(150,1933,"格号     离 B / cm    离 C / cm",39); txt(1290,1933,"点号    离 B / cm    离 C / cm      长边角度",39)
    for i,r in enumerate(data["cells"]):
        txt(160,2020+i*87,f"{r['cell']:>2d}          {r['B_cm']:5.1f}          {r['C_cm']:5.1f}",49)
    for i,r in enumerate(data["evaluation"]):
        txt(1300,2020+i*87,f"{r['point']:>2}          {r['B_cm']:5.1f}          {r['C_cm']:5.1f}       {r['yaw_deg']:+.0f}°",49)
    txt(150,2910,"四周边界换算（从桌边向内量）",52)
    txt(150,3000,f"B 边 {100*(1.30-hi[0]):.1f}–{100*(1.30-lo[0]):.1f} cm    C 边 {100*(.43-hi[1]):.1f}–{100*(.43-lo[1]):.1f} cm",48)
    txt(150,3110,"这是从画面与夹爪反推的估计，首次贴胶带时用一条示范复核方向和位置。",40)
    txt(150,3180,"矩形覆盖所有示范，有些格子靠近或盖住托盘。摆盒时不要与托盘重叠。",40)
    img.save(out/"placement_sheet.png",dpi=(300,300))

def fields(xy): return dict(xy=np.array(xy).tolist(), B_cm=float(100*(1.30-xy[0])),C_cm=float(100*(.43-xy[1])))

def main():
    out=Path(sys.argv[1])
    s=json.loads((out/"survey.json").read_text())
    ims=[np.array(Image.open(out/"real"/f"top_{r['episode']:03d}.png")) for r in s["records"]]
    bg=np.median(np.stack([cv.cvtColor(im,cv.COLOR_RGB2Lab)[:,:,2] for im in ims]),axis=0).astype(np.int16)
    predictions=[None if r["project_fk"] is None else np.array(r["project_fk"])+[20,-20] for r in s["records"]]
    detections=[detect(im,bg,p) for im,p in zip(ims,predictions)]
    offsets=np.array([p[2]-r["project_fk"] for r,p in zip(s["records"],detections)
        if p is not None and r["grip"] is not None])
    shift=np.median(offsets,axis=0)
    m=mj.MjModel.from_xml_path(str(ROOT/"mujoco/scenes/single_arm_tray.xml")); d=mj.MjData(m); mj.mj_forward(m,d)
    poses=[]; rejects=[]
    overlay=out/"detected"; overlay.mkdir(exist_ok=True)
    for r,im,det in zip(s["records"],ims,detections):
        g=r["grip"]; eid=r["episode"]
        if det is not None:
            _,cnt,uv,area=det
            poly=unproject(m,d,"main_cam",cnt-shift)
            (x,y),_,_=box=cv.minAreaRect(poly.astype(np.float32))
            corners=cv.boxPoints(box)
            edges=np.roll(corners,1,axis=0)-corners
            yaw=angle(edges[np.argmax(np.linalg.norm(edges,axis=1))])
            xy=np.array([x,y])
            used="vision"
            resid=None if not g else float(np.linalg.norm(xy-np.array(g["fk_xy"])))
            cv.drawContours(im,[cnt],0,(0,180,255),2)
            cv.circle(im,tuple(uv.astype(int)),4,(255,0,0),-1)
            if resid is not None and resid>.075:
                rejects.append(dict(episode=eid,vision_xy=xy.tolist(),fk_residual_m=resid))
                xy=np.array(g["fk_xy"]); yaw=g["fk_yaw_deg"]; used="fk_reject"
        elif g is not None:
            uv=None; area=None; resid=None; used="fk_no_vision"; xy=np.array(g["fk_xy"]); yaw=g["fk_yaw_deg"]
        else:
            raise ValueError(f"No visual or FK box estimate for episode {eid}")
        if r["project_fk"] is not None:
            cv.circle(im,tuple((r["project_fk"]+shift).astype(int)),4,(30,200,20),-1)
        cv.putText(im,f"{eid:03d} {used} {yaw:+.1f}",(390,460),cv.FONT_HERSHEY_SIMPLEX,.55,(255,40,40),2)
        Image.fromarray(im).save(overlay/f"ep_{eid:03d}.png")
        poses.append(dict(episode=eid,**fields(xy),yaw_deg=yaw,method=used,
                    image_xy=None if uv is None else uv.tolist(),area_px=area,
                    fk_residual_m=resid,grip=g))
    X=np.array([r["xy"] for r in poses]); lo=X.min(axis=0); hi=X.max(axis=0); center=np.median(X,axis=0)
    cells=[]
    for row in range(3):
        for col in range(3):
            p=lo+(hi-lo)*np.array([(col+.5)/3,(row+.5)/3])
            cells.append(dict(cell=1+row*3+col,**fields(p)))
    N=(X-center)/(hi-lo)
    safe=np.array([clear_of_tray(r["xy"],r["yaw_deg"]) for r in poses])
    distances=np.linalg.norm(N,axis=1); distances[~safe]=np.inf
    first=int(np.argmin(distances))
    chosen=[first]
    for a in np.linspace(0,2*np.pi,5,endpoint=False):
        u=np.array([np.cos(a),np.sin(a)])
        score=np.linalg.norm(N-.43*u,axis=1)
        score[chosen]=np.inf
        score[~safe]=np.inf
        chosen.append(int(np.argmin(score)))
    evaluation=[dict(point=f"P{i}",**{k:poses[j][k] for k in ("episode","xy","yaw_deg","B_cm","C_cm")})
                for i,j in enumerate(chosen,1)]
    hold=np.array([r["grip"]["opening_pct"] for r in poses if r["grip"] is not None])
    mm=hold*.995
    grip=dict(n=len(hold),median_pct=float(np.median(hold)),min_pct=float(hold.min()),max_pct=float(hold.max()),
              median_mm=float(np.median(mm)),min_mm=float(mm.min()),max_mm=float(mm.max()))
    yaw=np.array([r["yaw_deg"] for r in poses])
    # Axial circular center, because 90 and -90 denote the same long-edge direction.
    mid=float((np.degrees(np.arctan2(np.sin(np.radians(2*yaw)).mean(),np.cos(np.radians(2*yaw)).mean()))/2+90)%180-90)
    result=dict(bounds_xy=[lo.tolist(),hi.tolist()],scene_default_xy=center.tolist(),scene_default_yaw_deg=mid,
        tray_overlap_episode_ids=[r["episode"] for r,b in zip(poses,safe) if not b],
        vision_fk_translation_px=shift.tolist(),raw_offset_px=offsets.tolist(),rejections=rejects,poses=poses,
        cells=cells,evaluation=evaluation,grasp_opening=grip,yaw_range_deg=[float(yaw.min()),float(yaw.max())])
    dump(out/"placement.json",result)
    position_sheet(result,out)
    print(json.dumps({k:v for k,v in result.items() if k not in ("poses","raw_offset_px")},ensure_ascii=False))
if __name__=="__main__": main()
