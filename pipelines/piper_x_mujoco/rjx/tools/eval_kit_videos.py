"""Export and verify selected closed-loop videos using saved qpos tracks."""
import argparse
import os
from pathlib import Path

from pi05_offline_check import safe_runtime
from eval_pi05_kit import configure_egl, require_idle_gpu, write_json
import numpy as np
from PIL import Image, ImageDraw


def chosen_records(records,n):
    okay=[r for r in records if r['status']=='ok']
    success=[r for r in okay if r['placed']]
    failure=[r for r in okay if not r['placed']]
    a=success[:(n+1)//2]
    b=failure[:n-len(a)]
    return a+b+success[len(a):len(a)+n-len(a)-len(b)]


def render_videos(out,payload,n):
    import av
    import mujoco as mj
    from view_replay import Track, checked_photo_model
    configure_egl()
    model=checked_photo_model(payload.get('goal','frame'))
    transform = None
    if 'variant' in payload:
        from visual_variant import apply_variant, top_transform
        apply_variant(model, payload['variant'])
        transform = top_transform(model, payload['variant'])
    data=mj.MjData(model)
    videos=out/'videos'
    videos.mkdir(exist_ok=True)
    rows=[]
    fps=15
    with mj.Renderer(model,height=480,width=640) as renderer:
        for rec in chosen_records(payload['results'],n):
            eid=rec['episode']
            track=Track(out,eid,model)
            kind='success' if rec['placed'] else 'failed'
            dest=videos/f"ep{eid:02d}_{kind}.mp4"
            part=dest.with_suffix('.mp4.part')
            count=0
            with av.open(str(part),'w',format='mp4',options={'movflags':'+faststart'}) as container:
                stream=container.add_stream('libx264',rate=fps,options={'crf':'22','preset':'fast','threads':'3'})
                stream.width,stream.height,stream.pix_fmt=960,768,'yuv420p'
                for frame in range(0,len(track.qpos),2):
                    track.apply(model,data,frame)
                    canvas=Image.new('RGB',(960,768),'#142039')
                    draw=ImageDraw.Draw(canvas)
                    for i,(label,camera) in enumerate((('TOP','main_cam'),('LEFT WRIST','wrist_cam'),('RIGHT WRIST','wrist_cam_R'))):
                        renderer.update_scene(data,camera=camera)
                        pixels = renderer.render()
                        if i == 0 and transform is not None:
                            pixels = transform(pixels)
                        shot=Image.fromarray(pixels)
                        canvas.paste(shot.resize((320,240)),(i*320,22))
                        draw.text((i*320+7,5),label,fill='white')
                        if i==0:
                            canvas.paste(shot,(160,278))
                    draw.text((12,270),f"{rec['mode']} ep{eid:02d}  frame {frame+1}/{len(track.qpos)}  {kind}",fill='white')
                    pix=av.VideoFrame.from_ndarray(np.asarray(canvas),format='rgb24')
                    for packet in stream.encode(pix):
                        container.mux(packet)
                    count+=1
                for packet in stream.encode():
                    container.mux(packet)
            with av.open(str(part)) as container:
                video=container.streams.video[0]
                assert (video.width,video.height)==(960,768) and int(video.average_rate)==fps
                decoded=sum(1 for _ in container.decode(video))
            assert decoded==count and count>0
            part.replace(dest)
            rows.append(dict(episode=eid,placed=rec['placed'],file=str(dest),rendered_frames=count,
                             decoded_frames=decoded,trajectory_frames=len(track.qpos),fps=fps,
                             resolution=[960,768],viewer_track_pass=True))
            write_json(videos/'manifest.json',rows)
            print('VIDEO',eid,kind,'decoded',decoded,'path',dest,flush=True)
    return rows


def main():
    import json
    p=argparse.ArgumentParser()
    p.add_argument('--run',required=True,type=Path)
    p.add_argument('--videos',type=int,default=4)
    args=p.parse_args()
    out=args.run.expanduser().resolve()
    safe_runtime(out)
    require_idle_gpu()
    os.chdir(out)
    payload=json.loads((out/'results.json').read_text())
    render_videos(out,payload,args.videos)


if __name__=='__main__':
    main()
