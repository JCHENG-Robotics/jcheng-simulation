#!/usr/bin/env python3
"""Plan 02 A3 isolated checks and A4 audit; never invoke mutation on real scenes."""
from pathlib import Path
import argparse,hashlib,json,os,shutil,subprocess,sys
sys.dont_write_bytecode=True
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'runs/layout_1123';PY=Path.home()/'wyt/envs/lr_mj317/bin/python'


def hashes(root):return {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in root.rglob('*') if p.is_file()}


def protected():
    result={}
    for name in ('rjx','dataset','models'):
        base=Path.home()/name;entries=[]
        for p in [base,*base.rglob('*')]:entries.append((p.lstat().st_mtime_ns,str(p)))
        result[str(base)]={'entries':len(entries),'latest':[list(x) for x in sorted(entries,reverse=True)[:25]],'root_mtime_ns':base.stat().st_mtime_ns}
    return result


def test_copy():
    from set_kit_layout import SCENES,GENERATORS
    tmp=ROOT/'tmp_layout_test';assert not tmp.exists(),'Copy already exists; do not overwrite or delete it'
    original=hashes(ROOT/'mujoco');created=False;report=[]
    try:
        shutil.copytree(ROOT/'mujoco',tmp);created=True
        assert hashes(tmp)==original
        for mode,params in [
            ('frame',['--frame-center','.9661126084036142','.1697213814724972','--frame-outer','.164','.142','--line-w','.012','--box-xy','.9281409004967964','-.1463138282373856']),
            ('base',['--base-xy','1.2315','.0468','--box-xy','.9281409004967964','-.1463138282373856'])]:
            for rel in (*SCENES,*GENERATORS,'parts/robot_right.xml'):shutil.copy2(ROOT/'mujoco'/rel,tmp/rel)
            before=hashes(tmp)
            cmd=[str(PY),'-B',str(ROOT/'tools/set_kit_layout.py'),'--scene-root',str(tmp),'--mode',mode,*params]
            def run(extra,suffix,expected=0):
                r=subprocess.run(cmd+extra,cwd=OUT,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                    env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','CUDA_VISIBLE_DEVICES':''})
                (OUT/f'test_{mode}_{suffix}.log').write_text(r.stdout)
                assert r.returncode==expected,(mode,suffix,r.returncode,r.stdout[-3000:])
                return r.stdout
            run(['--dry-run'],'dry_run');assert hashes(tmp)==before,'dry-run modified a file'
            log=run([],'apply');assert 'SELF_CHECK_OK ' in log
            checks=json.loads(log.split('SELF_CHECK_OK ',1)[1])
            after=hashes(tmp);changed=sorted(k for k in before if before[k]!=after[k])
            allowed=set((*SCENES,*GENERATORS))|({'parts/robot_right.xml'} if mode=='base' else set())
            assert set(changed)<=allowed and set(SCENES)<=set(changed),(mode,changed)
            # z and quat of base must remain byte-for-byte numerically equal.
            import xml.etree.ElementTree as ET
            def base(path):return ET.parse(path).find(".//body[@name='base_link_R']").attrib
            a=base(ROOT/'mujoco/parts/robot_right.xml');b=base(tmp/'parts/robot_right.xml')
            assert a['pos'].split()[2]==b['pos'].split()[2] or float(a['pos'].split()[2])==float(b['pos'].split()[2])
            assert a['quat']==b['quat']
            run([],'repeat');assert hashes(tmp)==after,'Repeated run changed bytes'
            # An ambiguous XML name must fail during planning before any mutation.
            p=tmp/SCENES[0];good=p.read_text();p.write_text(good.replace('name="line_x0"','name="missing_line_x0"',1))
            broken=hashes(tmp);run([],'reject_missing_name',expected=1);assert hashes(tmp)==broken
            p.write_text(good)
            report.append(dict(mode=mode,dry_run_no_writes=True,selfchecks=checks,changed_files=changed,
                repeat_idempotent=True,reject_missing_name_without_writes=True,base_z_quat_preserved=True))
        assert hashes(ROOT/'mujoco')==original,'REAL MODEL CHANGED'
    finally:
        if created:
            assert tmp==ROOT/'tmp_layout_test' and tmp.resolve()==tmp and not tmp.is_symlink()
            shutil.rmtree(tmp)
    assert not tmp.exists()
    result=dict(modes=report,temp_copy_deleted=True,real_mujoco_unchanged=hashes(ROOT/'mujoco')==original)
    (OUT/'tool_test_results.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps(result,ensure_ascii=False),flush=True)


def audit_after():
    before=json.loads((OUT/'audit_before.json').read_text())
    protected_now=protected()
    source={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT/'mujoco').rglob('*') if p.is_file()}
    replay=hashlib.sha256((ROOT/'tools/replay_kit.py').read_bytes()).hexdigest()
    now=dict(protected=protected_now,mujoco_sha256=source,replay_sha256=replay,
        git_head=subprocess.check_output(['git','-C',str(ROOT),'rev-parse','HEAD'],text=True).strip(),
        status=subprocess.check_output(['git','-C',str(ROOT),'status','--porcelain'],text=True))
    result=dict(protected_metadata_unchanged=protected_now==before['protected'],
        protected_unchanged_by_directory={p:protected_now[p]==before['protected'][p] for p in protected_now},
        all_mujoco_files_unchanged=source==before['mujoco_sha256'],
        replay_script_unchanged=replay==before['replay_sha256'],temporary_copy_absent=not (ROOT/'tmp_layout_test').exists(),
        tracked_status_clean=not subprocess.check_output(['git','-C',str(ROOT),'status','--porcelain','--untracked-files=no'],text=True).strip())
    (OUT/'audit_after.json').write_text(json.dumps(now,indent=2)+'\n')
    (OUT/'audit_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)
    # Record concurrent external metadata changes honestly; do not modify or
    # restore a protected directory to make its audit appear unchanged.
    assert all(result[k] for k in ('all_mujoco_files_unchanged','replay_script_unchanged',
        'temporary_copy_absent','tracked_status_clean')),result


def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=('test','audit'));args=ap.parse_args()
    assert Path(sys.executable).absolute()==PY
    if args.action=='test':test_copy()
    else:audit_after()


if __name__=='__main__':main()
