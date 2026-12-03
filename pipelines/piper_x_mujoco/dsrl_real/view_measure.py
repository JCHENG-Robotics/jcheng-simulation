"""Reproduce pixel deltas for reviewed 640x480 frame-zero comparison panels."""
import json
from pathlib import Path
import sys

import numpy as np

# Approximate visible rectangles from review. Occluded/unmatched items are omitted.
TOP_TRAY={0:[471,271,532,312],18:[468,270,530,312],36:[461,265,524,302],
          60:[455,260,517,298],89:[448,253,507,293],95:[448,253,507,293]}
RIGHT_BOX={0:[0,299,189,479],18:[455,116,639,373],36:[0,320,46,479],
           60:[0,126,66,359],95:[0,232,56,358]}
RIGHT_TRAY={18:[163,181,383,431],60:[214,254,382,479]}

def center(b):
    return (np.array(b[:2])+b[2:])/2

def main():
    out=Path(sys.argv[1]); images=json.loads((out/"views/sim_boxes.json").read_text())
    pl=json.loads((out/"placement.json").read_text())
    rows=[]
    for r in images:
        e=r["episode"]
        for cam,k,real in (("top","tray",TOP_TRAY[e]),("top","box",None),
                           ("right_wrist","tray",RIGHT_TRAY.get(e)),("right_wrist","box",RIGHT_BOX.get(e))):
            sim=r["matches"][cam]["sim_"+k+"_bbox"]
            src=np.array(pl["poses"][e]["image_xy"]) if cam=="top" and k=="box" else None
            if src is None and real is not None: src=center(real)
            if src is None or sim is None: continue
            d=center(sim)-src
            rows.append(dict(episode=e,camera=cam,object=k,real_box=real,real_center=src.tolist(),sim_box=sim,
                sim_center=center(sim).tolist(),dx=float(d[0]),dy=float(d[1]),distance_px=float(np.linalg.norm(d))))
    summary={}
    for cam,k in (("top","tray"),("top","box"),("right_wrist","tray"),("right_wrist","box")):
        v=[r["distance_px"] for r in rows if (r["camera"],r["object"])==(cam,k)]
        summary[cam+"_"+k]=dict(n=len(v),median_px=float(np.median(v)),min_px=float(min(v)),max_px=float(max(v)))
    result=dict(method="Visible bounding rectangle centers, 640x480. Real top box uses color contour center; real tray/wrist approximate by hand. Truncated boxes remain explicitly clipped in these observations.",summary=summary,rows=rows)
    (out/"view_metrics.json").write_text(json.dumps(result,indent=2)+"\n")
    print(summary)
if __name__=="__main__": main()
