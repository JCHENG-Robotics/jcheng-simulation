#!/usr/bin/env python3
"""Patch only Plan 02 named numbers, without regenerating any scene.

All coordinates/dimensions are meters in the world axes. --scene-root permits
only the real mujoco tree or its explicitly authorized tmp_layout_test copy.
In phase A use ONLY the copy, never the real tree. dry-run never writes.
"""
from __future__ import annotations
import argparse, ast, json, os, re, sys, subprocess
from pathlib import Path
sys.dont_write_bytecode=True
os.environ['PYTHONDONTWRITEBYTECODE']='1'
ROOT=Path(__file__).resolve().parents[1]
SCENES=('scenes/single_arm_box.xml','scenes/single_arm_box_photo.xml')
GENERATORS=('scripts/scene/make_single_arm_scene.py','scripts/scene/make_photo_task_scene.py')
import mujoco as mj
import numpy as np
import xml.etree.ElementTree as ET


def require(condition,message):
    if not condition:raise ValueError(message)


def fmt(values):return ' '.join(f'{float(x):.10g}' for x in values)


def unique(parent,expr):
    found=parent.findall(expr);require(len(found)==1,f'Expected exactly one {expr}; got {len(found)}')
    return found[0]


def xml_attribute(text,tag,name,attr,value,changes,path):
    pattern=rf'<{tag}\b(?=[^>]*\bname="{re.escape(name)}")[^>]*>'
    matches=list(re.finditer(pattern,text));require(len(matches)==1,f'{path}: {tag} {name} matches={len(matches)}')
    match=matches[0];token=match.group();attrs=list(re.finditer(rf'\b{attr}="([^"]*)"',token))
    require(len(attrs)==1,f'{path}: {name}.{attr} matches={len(attrs)}')
    a=attrs[0];old=a.group(1);new=fmt(value)
    changes.append(dict(file=path,item=f'{name}.{attr}',old=old,new=new,changed=old!=new))
    replaced=token[:a.start(1)]+new+token[a.end(1):]
    return text[:match.start()]+replaced+text[match.end():]


def parameters(text,values,path,changes):
    """Parse assignments without executing generators. One occurrence per name."""
    module=ast.parse(text);lines=text.splitlines(keepends=True);seen={k:0 for k in values}
    for node in module.body:
        if not isinstance(node,ast.Assign) or len(node.targets)!=1:continue
        target=node.targets[0]
        names=[target.id] if isinstance(target,ast.Name) else [n.id for n in target.elts] if isinstance(target,ast.Tuple) and all(isinstance(n,ast.Name) for n in target.elts) else []
        if not set(names)&values.keys():continue
        require(all(n in values for n in names),f'Unexpected combined assignment: {names}')
        require(node.lineno==node.end_lineno,f'{path}: multiline parameter assignment refused')
        for n in names:seen[n]+=1
        lineno=node.lineno-1;line=lines[lineno]
        # Offsets from ast are UTF-8 byte positions; these assignment prefixes are ASCII.
        start=node.value.col_offset;end=node.value.end_col_offset
        require(line[:end].isascii(),f'{path}: non-ASCII before value; refuse unsafe offsets')
        old=line[start:end]
        if len(names)==1:
            value=values[names[0]];new=f'({fmt(value).replace(" ", ", ")})' if isinstance(value,(list,tuple,np.ndarray)) else f'{value:.10g}'
        else:new=', '.join(f'{values[n]:.10g}' for n in names)
        changes.append(dict(file=path,item=', '.join(names),old=old,new=new,changed=old!=new))
        lines[lineno]=line[:start]+new+line[end:]
    require(all(v==1 for v in seen.values()),f'{path}: each parameter must match once, got {seen}')
    return ''.join(lines)


def read_layout(scene_root):
    root=ET.fromstring((scene_root/SCENES[0]).read_text())
    frame=unique(root,".//body[@name='goal_frame']")
    require(np.allclose(np.fromstring(frame.get('pos','0 0 0'),sep=' '),0),'Nonzero goal_frame transform unsupported')
    require(not any(k in frame.attrib for k in ('quat','euler','axisangle','xyaxes','zaxis')),'Rotated frame unsupported')
    gs={name:unique(frame,f"./geom[@name='{name}']") for name in ('line_x0','line_x1','line_y0','line_y1')}
    ps={n:np.fromstring(g.attrib['pos'],sep=' ') for n,g in gs.items()}
    ss={n:np.fromstring(g.attrib['size'],sep=' ') for n,g in gs.items()}
    outer=[min(ps[n][0]-ss[n][0] for n in gs),max(ps[n][0]+ss[n][0] for n in gs),
           min(ps[n][1]-ss[n][1] for n in gs),max(ps[n][1]+ss[n][1] for n in gs)]
    width=2*ss['line_x0'][0]
    require(all(abs(v-width)<1e-8 for v in (2*ss['line_x1'][0],2*ss['line_y0'][1],2*ss['line_y1'][1])),'Inconsistent tape width')
    box=unique(root,".//body[@name='target']")
    return dict(center=[sum(outer[:2])/2,sum(outer[2:])/2],outer=[outer[1]-outer[0],outer[3]-outer[2]],line_w=width,
        box=np.fromstring(box.attrib['pos'],sep=' '),base=np.fromstring(unique(ET.fromstring((scene_root/'parts/robot_right.xml').read_text()),".//body[@name='base_link_R']").attrib['pos'],sep=' '))


def plan(root,args):
    old=read_layout(root)
    center=np.array(args.frame_center if args.frame_center is not None else old['center'],float)
    outer=np.array(args.frame_outer if args.frame_outer is not None else old['outer'],float)
    width=args.line_w if args.line_w is not None else old['line_w']
    box=np.array(args.box_xy if args.box_xy is not None else old['box'][:2],float)
    base=np.array(args.base_xy if args.base_xy is not None else old['base'][:2],float)
    require(np.isfinite(np.r_[center,outer,width,box,base]).all(),'All parameters must be finite')
    require(width>0 and np.all(outer>2*width),'Tape width must leave a positive inner opening')
    require(args.mode!='frame' or args.base_xy is None,'--base-xy requires --mode base')
    require(args.mode!='base' or args.base_xy is not None,'--mode base requires --base-xy')
    require(args.mode!='frame' or args.frame_center is not None,'--mode frame requires --frame-center')
    lo=center-outer/2;hi=center+outer/2
    require(0<=lo[0]<hi[0]<=1.30 and -.43<=lo[1]<hi[1]<=.43,'Frame outer edges must remain on table')
    require(0<=box[0]<=1.30 and -.43<=box[1]<=.43,'Box center must remain on table')
    require(0<=base[0]<=1.30 and -.43<=base[1]<=.43,'Base center must remain on table')
    changes=[];updates={}
    specs={'line_x0':([lo[0]+width/2,center[1]],[width/2,outer[1]/2]),
           'line_x1':([hi[0]-width/2,center[1]],[width/2,outer[1]/2]),
           'line_y0':([center[0],lo[1]+width/2],[outer[0]/2,width/2]),
           'line_y1':([center[0],hi[1]-width/2],[outer[0]/2,width/2])}
    for path in SCENES:
        text=(root/path).read_text();xml=ET.fromstring(text);frame=unique(xml,".//body[@name='goal_frame']")
        require(np.allclose(np.fromstring(frame.get('pos','0 0 0'),sep=' '),0),'Frame must be in world axes')
        require(not any(k in frame.attrib for k in ('quat','euler','axisangle','xyaxes','zaxis')),'Rotated frame unsupported')
        for name,(xy,sz) in specs.items():
            g=unique(frame,f"./geom[@name='{name}']")
            p=np.fromstring(g.attrib['pos'],sep=' ');s=np.fromstring(g.attrib['size'],sep=' ')
            text=xml_attribute(text,'geom',name,'pos',[*xy,p[2]],changes,path)
            text=xml_attribute(text,'geom',name,'size',[*sz,s[2]],changes,path)
        z=np.fromstring(unique(xml,".//body[@name='target']").attrib['pos'],sep=' ')[2]
        text=xml_attribute(text,'body','target','pos',[*box,z],changes,path);updates[path]=text
    if args.mode=='base':
        path='parts/robot_right.xml';updates[path]=xml_attribute((root/path).read_text(),'body','base_link_R','pos',[*base,old['base'][2]],changes,path)
    values=dict(D_X=1.30-hi[0],D_Y=.43-hi[1],FRAME_L=outer[0],FRAME_W=outer[1],LINE_W=width,BOX_XY=box)
    for path in GENERATORS:updates[path]=parameters((root/path).read_text(),values,path,changes)
    return updates,changes,dict(center=center,outer=outer,line_w=width,box=box,base=base)


def selfcheck(root,target):
    checks=[]
    for path in SCENES:
        m=mj.MjModel.from_xml_path(str(root/path));d=mj.MjData(m);mj.mj_forward(m,d)
        x0,x1,y0,y1=[m.geom(n).id for n in ('line_x0','line_x1','line_y0','line_y1')]
        p=d.geom_xpos;s=m.geom_size
        center=np.array([(p[x0,0]+s[x0,0]+p[x1,0]-s[x1,0])/2,(p[y0,1]+s[y0,1]+p[y1,1]-s[y1,1])/2])
        error=float(np.linalg.norm(center-target['center']));require(error<.001,f'{path}: center error {error}')
        adr=int(m.jnt_qposadr[m.joint('target_free').id]);require(np.max(np.abs(m.qpos0[adr:adr+2]-target['box']))<1e-8,'Wrong box spawn')
        require(np.max(np.abs(m.body('base_link_R').pos[:2]-target['base']))<1e-8,'Wrong base position')
        turns=[]
        for deg in (-25,25):
            mj.mj_resetData(m,d)
            for suffix in ('','_R'):
                for j,val in ((2,.65),(3,-1.25)):
                    d.qpos[m.jnt_qposadr[m.joint(f'joint{j}{suffix}').id]]=val
            for aid in range(m.nu):
                jid=int(m.actuator_trnid[aid,0]);d.ctrl[aid]=d.qpos[m.jnt_qposadr[jid]]
            a=m.actuator('act_joint1_R').id;j=int(m.jnt_qposadr[m.joint('joint1_R').id]);d.ctrl[a]=np.radians(deg)
            mj.mj_forward(m,d)
            for _ in range(2000):mj.mj_step(m,d)
            mj.mj_forward(m,d);actual=float(np.degrees(d.qpos[j]));err=abs(actual-deg)
            require(np.isfinite(d.qpos).all() and err<1,f'{path}: joint1 command {deg}, actual {actual}')
            turns.append(dict(command_deg=deg,actual_deg=actual,error_deg=err,physics_steps=2000))
        checks.append(dict(scene=path,load=True,center_error_m=error,box_xy=m.qpos0[adr:adr+2].tolist(),joint1=turns))
    return checks


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--mode',choices=('frame','base'),required=True)
    for name in ('frame-center','frame-outer','base-xy','box-xy'):ap.add_argument('--'+name,type=float,nargs=2)
    ap.add_argument('--line-w',type=float);ap.add_argument('--dry-run',action='store_true')
    ap.add_argument('--scene-root',type=Path,default=ROOT/'mujoco');args=ap.parse_args()
    require(Path(sys.executable).absolute()==Path.home()/'wyt/envs/lr_mj317/bin/python','Use the authorized Python interpreter')
    require(mj.__version__=='3.17.0','Use MuJoCo 3.17.0')
    root=args.scene_root.expanduser().absolute()
    require(root in (ROOT/'mujoco',ROOT/'tmp_layout_test'),'Only the authorized real tree or tmp_layout_test is allowed')
    require(root.resolve()==root and not root.is_symlink(),'Scene root must not be a symlink')
    updates,changes,target=plan(root,args)
    for path in updates:require((root/path).resolve().is_relative_to(root),'Refuse symlink outside scene root')
    for c in changes:print(f"{c['file']} :: {c['item']}: {c['old']} → {c['new']}"+(' [unchanged]' if not c['changed'] else ''),flush=True)
    if args.dry_run:print('DRY_RUN: no files written');return
    if root==ROOT/'mujoco':
        status=subprocess.check_output(['git','-C',str(ROOT),'status','--porcelain'],text=True)
        allowed={'BASE_MANIFEST.md5','agx_arm_urdf/','runs/'}
        require(all(s.startswith('?? ') and s[3:] in allowed for s in status.splitlines()),
                'Repository has unexpected changes; stop before editing: '+status)
    originals={path:(root/path).read_bytes() for path in updates}
    try:
        for path,text in updates.items():
            if text.encode()!=originals[path]:(root/path).write_text(text)
        checks=selfcheck(root,target)
    except BaseException:
        for path,data in originals.items():
            if (root/path).read_bytes()!=data:(root/path).write_bytes(data)
        print('Self-check failed; restored all named files.',file=sys.stderr);raise
    print('SELF_CHECK_OK '+json.dumps(checks,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
