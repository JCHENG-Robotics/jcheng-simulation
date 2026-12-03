"""Check straight edges and fit Plan 05 camera variants using measured landmarks."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from pi05_offline_check import DEFAULT_OUT, dump, safe_runtime
from visual_measure import OUT

# Approximate endpoints in the first frame. Sample only the intact portions.
# The gradient measurement refines each position in a narrow normal strip.
EDGES = {
    'table_back_left': ((160, 145), (243, 149), 11),
    'table_back_right': ((393, 161), (503, 169), 14),
    'table_left_outer': ((73, 312), (8, 421), 22),
    'divider_left': ((320, 200), (282, 472), 30),
    'divider_right': ((388, 177), (387, 470), 32),
    'outlet_left': ((320, 390), (314, 468), 12),
    'outlet_right': ((357, 391), (353, 472), 12),
}


def detect_edges(image):
    import cv2

    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_RGB2GRAY).astype(np.float32), (0,0), .8)
    detected = {}
    for name, (start, end, n) in EDGES.items():
        tangent = np.subtract(end,start).astype(float)
        normal = np.array([-tangent[1],tangent[0]]) / np.linalg.norm(tangent)
        positions = np.linspace(start, end, n)
        offsets = np.linspace(-8, 8, 65)
        points = positions[:,None,:] + normal[None,None,:] * offsets[None,:,None]
        values = cv2.remap(gray, points[:,:,0].astype(np.float32), points[:,:,1].astype(np.float32), cv2.INTER_LINEAR)
        strengths = np.gradient(values, .25, axis=1)
        sign = 1 if name in ('table_back_left','table_back_right','divider_left','outlet_right') else -1
        # Expected polarity determined from the dark stripe, white surface and outlet trim.
        if name.startswith('outlet'):
            sign *= -1
        indices = (sign * strengths).argmax(axis=1)
        strengths = (sign * strengths)[np.arange(n), indices]
        valid = ((indices > 2) & (indices < len(offsets)-3) & (strengths > 8))
        detected[name] = points[np.arange(n), indices][valid]
    return detected


def residual_from_line(points):
    centered = points - points.mean(axis=0)
    return centered @ np.linalg.svd(centered, full_matrices=False)[2][-1]


def scan():
    OUT.mkdir(exist_ok=True)
    with np.load(DEFAULT_OUT/'offline_inputs.npz') as inputs:
        images = inputs['images_top'][::6]
    scenes = [detect_edges(image) for image in images]
    rows, consensus = [], {}
    color = ['#ff534a','#ffdc49','#f5fdff','#6cff67','#67efff','#f485fd','#ffa15b']
    overlay=Image.fromarray(images[0])
    draw=ImageDraw.Draw(overlay)
    for i, (label, segments) in enumerate(zip(EDGES, zip(*(x.values() for x in scenes)), strict=True)):
        usable = []
        for demo, points in enumerate(segments):
            if len(points) < 6:
                rows.append(dict(label=label, demo=demo, points=points.tolist(), usable=False))
                continue
            initial = residual_from_line(points)
            valid = abs(initial - np.median(initial)) < max(2.5, 4*np.median(abs(initial-np.median(initial))))
            fit = points[valid]
            if len(fit) < 6:
                continue
            residual = residual_from_line(fit)
            sample_edge = (np.linalg.norm(fit - [319.5,239.5], axis=1) > 175)
            rows.append(dict(label=label, demo=demo, points=fit.tolist(), usable=True,
                             rms_px=float(np.sqrt(np.mean(residual**2))), max_px=float(np.max(abs(residual))),
                             edge_max_px=float(max(abs(residual[sample_edge]),default=0)),
                             excluded=int((~valid).sum())))
            usable.append(fit)
            if demo == 0:
                for x,y in fit:
                    draw.ellipse((x-2,y-2,x+2,y+2),fill=color[i])
                draw.text(tuple(fit[0]+[3,7]),label,fill=color[i],stroke_width=1,stroke_fill='black')
        if usable:
            consensus[label] = usable[0]
    overlay.save(OUT/'camera_straight_edges.jpg',quality=95)
    metrics = {}
    for name in EDGES:
        rr=[row for row in rows if row['label']==name and row['usable']]
        metrics[name]=dict(usable=len(rr), rms_median_px=float(np.median([r['rms_px'] for r in rr])) if rr else None,
                           edge_max_median_px=float(np.median([r['edge_max_px'] for r in rr])) if rr else None,
                           max_px=max((r['max_px'] for r in rr),default=None))
    evidence = dict(images=len(images), edge_band_radius_px=175, metrics=metrics, rows=rows,
                    line_points={k:v.tolist() for k,v in consensus.items()})
    dump(OUT,'camera_straight_edges.json',evidence)
    return evidence


def fit(name, base, measurements=None, radial=True):
    import cv2
    from fit_main_cam import first_frame_model

    _, model, data = first_frame_model()
    camera_id = model.camera('main_cam').id
    offset = data.xpos[model.body('main_cam').id]
    position = data.cam_xpos[camera_id]
    rot = Rotation.from_matrix(data.cam_xmat[camera_id].reshape(3,3)).as_rotvec()
    start = np.r_[position, rot, model.cam_fovy[camera_id], 0.]
    plan03 = json.loads((DEFAULT_OUT/'active_step2_resume.json').read_text())
    points = json.loads(Path(plan03['supplemental_landmarks']).read_text())['points']
    xyz = np.array([point['world_xyz'] for point in points])
    uv = np.array([point['real_xy'] for point in points])
    ids = [point['id'] for point in points]
    weights = np.array([1. if i <= 10 else .15 if i in (11,12,13,14,16) else 0. for i in ids])
    lower = np.array([-1.,-2.,.43,-2.,-2.,-2.,25.,-.12])
    upper = np.array([2.5,1.5,3.,2.,2.,2.,110.,.12])
    for i,value in enumerate(measurements.get('world_xyz', [None]*3) if measurements else [None]*3):
        if value is not None:
            lower[i], upper[i] = value-.02, value+.02
            start[i] = value
    if measurements and measurements.get('vertical_fov') is not None:
        fov = measurements['vertical_fov']
        lower[6], upper[6], start[6] = fov-2, fov+2, fov
    if measurements and measurements.get('down_angle_deg') is not None:
        start[3:6] = [np.deg2rad(90-measurements['down_angle_deg']),0,0]
    if not radial:
        lower[7],upper[7] = -1e-12,1e-12
    scan_data = json.loads((OUT/'camera_straight_edges.json').read_text())
    lines = [np.asarray(points) for label,points in scan_data['line_points'].items() if not label.startswith('outlet')]
    center = np.array([319.5,239.5])

    def project(x):
        local = (xyz-x[:3]) @ Rotation.from_rotvec(x[3:6]).as_matrix()
        f = 240/np.tan(np.deg2rad(x[6]/2))
        xy = local[:,:2] * [1,-1] / np.maximum(-local[:,2,None], .02)
        return center + f*xy*(1+x[7]*np.sum(xy**2,axis=1,keepdims=True))

    def line_residual(x):
        f = 240/np.tan(np.deg2rad(x[6]/2))
        k = np.array([[f,0,center[0]],[0,f,center[1]],[0,0,1]])
        return np.concatenate([
            residual_from_line(cv2.undistortPointsIter(line.reshape(-1,1,2), k,
                np.array([x[7],0,0,0,0.]), None, k, (3,40,1e-7)).reshape(-1,2))
            for line in lines
        ])

    def residual(x):
        return np.r_[((project(x)-uv)*np.sqrt(weights[:,None])).ravel(), 2*line_residual(x)]

    solved = least_squares(residual, start, bounds=(lower,upper), loss='soft_l1', f_scale=3)
    if not solved.success:
        raise RuntimeError(solved.message)
    x = solved.x
    if not radial:
        x[7] = 0
    quat = Rotation.from_rotvec(x[3:6]).as_quat()[[3,0,1,2]]
    config = json.loads((OUT/'configs'/f'{base}.json').read_text())
    config['camera'] = dict(position=(x[:3]-offset).tolist(),quaternion=quat.tolist(),fovy=float(x[6]))
    if radial:
        config['distortion'] = [float(x[7]), 0.]
    dump(OUT/'configs', f'{name}.json', config)
    err = np.linalg.norm(project(x)-uv,axis=1)
    info = dict(parameters=x.tolist(),height_above_table_cm=float((x[2]-.38)*100),
                line_rms_before_px=float(np.sqrt(np.mean(line_residual(np.r_[x[:7],0.])**2))),
                line_rms_after_px=float(np.sqrt(np.mean(line_residual(x)**2))),
                measurements=measurements, limits_active=solved.active_mask.tolist(),
                reprojection_px=[dict(id=i,name=p['name'],weight=float(w),distance_px=float(e),predicted=pred.tolist(),
                                      real=p['real_xy']) for i,p,w,e,pred in zip(ids,points,weights,err,project(x),strict=True)])
    dump(OUT,f'{name}_fit.json',info)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=('scan','fit'))
    parser.add_argument('--name')
    parser.add_argument('--base')
    parser.add_argument('--measurements',type=Path)
    parser.add_argument('--no-radial',action='store_true')
    args=parser.parse_args()
    safe_runtime(OUT)
    if args.mode == 'scan':
        print(scan()['metrics'])
    else:
        fit(args.name,args.base,json.loads(args.measurements.read_text()) if args.measurements else None,
            radial=not args.no_radial)


if __name__ == '__main__':
    main()
