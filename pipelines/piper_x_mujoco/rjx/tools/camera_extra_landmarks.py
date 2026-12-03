"""Prepare the seven additional landmarks requested for plan 03 camera review."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from fit_main_cam import (
    DEFAULT_OUT, ROOT, SCENE, choose_software_egl, first_frame_model, font,
    mj, np, projection,
)
import cv2
from PIL import Image, ImageDraw

CAM_XML = ROOT / 'mujoco/parts/main_cam.xml'
TEXTURE = ROOT / 'mujoco/assets/tex/table_photo.png'


def socket_corners(rgb, bounds):
    x0, y0, x1, y1 = bounds
    gray = cv2.cvtColor(rgb[y0:y1, x0:x1], cv2.COLOR_RGB2GRAY)
    results = []
    for threshold in (88, 98, 108, 118, 128):
        mask = (gray >= threshold).astype(np.uint8) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        contour = max(contours, key=cv2.contourArea)
        hull = cv2.convexHull(contour)
        if cv2.contourArea(hull) < gray.size * .25:
            continue
        perimeter = cv2.arcLength(hull, True)
        for fraction in (.012, .018, .023, .03, .04):
            polygon = cv2.approxPolyDP(hull, fraction * perimeter, True).reshape(-1, 2)
            if len(polygon) == 4:
                rows = polygon[np.argsort(polygon[:, 1])].reshape(2, 2, 2)
                results.append(np.vstack([row[np.argsort(row[:, 0])] for row in rows]) + [x0, y0])
                break
    if len(results) < 3:
        raise RuntimeError(f'Socket detection unstable in {bounds}: {len(results)} thresholds')
    points = np.median(results, axis=0)
    spread = np.max(np.linalg.norm(results - points, axis=-1), axis=0)
    return points, spread, len(results)


def side_intersection(rgb, x_bounds, y_bounds, sign, edge):
    """Fit the brightness edge of a divider side, then cross the table edge."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(float)
    x0, x1 = x_bounds
    lo, hi = y_bounds
    ys = np.arange(lo, hi)
    smooth = cv2.GaussianBlur(gray, (5, 5), 1.0)
    difference = sign * (smooth[:, 2:] - smooth[:, :-2])
    xs = np.argmax(difference[lo:hi, x0-1:x1-1], axis=1) + x0
    for _ in range(3):
        slope, intercept = np.polyfit(ys, xs, 1)
        residual = np.abs(xs - (slope * ys + intercept))
        keep = residual <= max(1.25, 2.5 * np.median(residual))
        if keep.sum() < 8:
            raise RuntimeError(f'Insufficient divider edge points in {x_bounds}, {y_bounds}')
        xs, ys = xs[keep], ys[keep]
    height = (edge[0] * intercept + edge[1]) / (1 - edge[0] * slope)
    return [float(slope * height + intercept), float(height)], {
        'rows_used': len(ys), 'line_x_per_y': [float(slope), float(intercept)],
        'line_residual_px': float(np.mean(np.abs(xs - (slope * ys + intercept)))),
    }


def texture_vertices():
    element = ET.parse(SCENE).find("./asset/mesh[@name='table_skin_mesh']")
    vertices = np.fromstring(element.get('vertex'), sep=' ').reshape(-1, 3)
    uv = np.fromstring(element.get('texcoord'), sep=' ').reshape(-1, 2)
    affine = np.linalg.lstsq(np.column_stack([uv, np.ones(len(uv))]), vertices, rcond=None)[0]
    np.testing.assert_allclose(np.column_stack([uv, np.ones(len(uv))]) @ affine, vertices, atol=1e-10)
    return affine


def render(model, data):
    choose_software_egl()
    with mj.Renderer(model, height=480, width=640) as renderer:
        renderer.update_scene(data, camera='main_cam')
        return renderer.render().copy()


def make_overlay(out, real, sim, points):
    bg, ink = '#f0f4f8', '#14283b'
    colors = {'confirmed': '#168b40', 'auto_texture': '#006ab0', 'estimated': '#ba5300'}
    canvas = Image.new('RGB', (1600, 1330), bg)
    draw = ImageDraw.Draw(canvas)
    draw.text((20, 13), '第 2 步｜补充相机对应点', font=font(28), fill=ink)
    draw.text((20, 54), '绿：1–10 已确认     蓝：自动找图中边角，仿真坐标来自贴图     橙：遮挡或估计，不能当精确实测', font=font(21), fill=ink)

    def tile(src, key, pos, size, bounds, ids):
        x0, y0, x1, y1 = bounds
        z = Image.fromarray(src).crop(bounds).resize(size)
        layer = ImageDraw.Draw(z)
        sx, sy = size[0]/(x1-x0), size[1]/(y1-y0)
        labels = {11:(-43,-26),12:(12,-26),13:(-43,-6),14:(12,-6),
                  15:(-47,-20),16:(12,-20),17:(-54,14)}
        for point in points:
            i = point['id']
            if i not in ids:
                continue
            x, y = point[key]
            if not (x0 <= x < x1 and y0 <= y < y1):
                continue
            x, y = (x-x0)*sx, (y-y0)*sy
            dx, dy = labels.get(i, (-11, -23))
            lx = np.clip(x+dx, 1, size[0]-32)
            ly = np.clip(y+dy, 1, size[1]-23)
            c = colors[point['kind']]
            layer.line((x,y,lx+12,ly+9),fill=c,width=2)
            layer.ellipse((x-4,y-4,x+4,y+4),outline='#ffffff',width=2)
            layer.rectangle((lx,ly,lx+28,ly+22),fill=c)
            layer.text((lx+3,ly),str(i),font=font(16),fill='white')
        canvas.paste(z, pos)

    for x, src, key, name in [(0,real,'real_xy','真机 ep03 第 0 帧'),
                               (800,sim,'sim_xy','仿真｜原相机、平移后的底板')]:
        draw.text((x+20, 90),name,font=font(22),fill=ink)
        tile(src,key,(x,125),(800,600),(0,0,640,480),[9,10,*range(11,18)])
    draw.text((20,737),'11–14 插座外框（真机 / 仿真）',font=font(21),fill=ink)
    draw.text((820,737),'15–16 分隔条后沿（真机 / 仿真）',font=font(21),fill=ink)
    tile(real,'real_xy',(20,773),(370,385),(285,370,385,480),range(11,15))
    tile(sim,'sim_xy',(407,773),(370,385),(280,365,390,480),range(11,15))
    tile(real,'real_xy',(820,773),(372,255),(285,110,430,208),[15,16])
    tile(sim,'sim_xy',(1207,773),(372,255),(240,142,390,243),[15,16])
    draw.text((820,1040),'17 右臂底座中心｜估计（真机 / 仿真）',font=font(21),fill=ink)
    tile(real,'real_xy',(820,1074),(372,245),(552,235,640,345),[17])
    tile(sim,'sim_xy',(1207,1074),(372,245),(540,250,640,366),[17])
    draw.text((20,1175),'11、12：左上、右上。13、14：左下、右下。',font=font(19),fill=ink)
    draw.text((20,1210),'15：左侧交点，篮子挡住，沿可见边延长估计。',font=font(19),fill=ink)
    draw.text((20,1245),'16：右侧交点。17：底板上表面的转轴投影。',font=font(19),fill=ink)
    canvas.save(out/'cam_points_extended_review.jpg', quality=96)


def main():
    active = json.loads((DEFAULT_OUT/'active_step2_resume.json').read_text())
    out = Path(active['directory'])
    assert out.resolve().is_relative_to(DEFAULT_OUT.resolve())
    assert active['confirmed_point_ids'] == list(range(1,11))
    raw = json.loads((DEFAULT_OUT/'cam_points_proposed.json').read_text())
    assert hashlib.sha256(CAM_XML.read_bytes()).hexdigest() == raw['camera_xml_sha256']
    real, model, data = first_frame_model()
    sim = render(model, data)
    tex = np.asarray(Image.open(TEXTURE).convert('RGB'))
    sampled, real_spread, real_count = socket_corners(real, (306,380,364,480))
    tex_socket, tex_spread, tex_count = socket_corners(tex, (499,445,582,587))
    # The source image's rows increase with model texcoord v. Consequently its
    # bottom socket corners are the top two in the camera image.
    tex_socket = tex_socket[[2,3,0,1]]
    tex_spread = tex_spread[[2,3,0,1]]
    rear_real = np.polyfit([raw['points'][i]['real_xy'][0] for i in (8,9)],
                          [raw['points'][i]['real_xy'][1] for i in (8,9)], 1)
    r15, r15_detail = side_intersection(real,(296,324),(233,280),-1,rear_real)
    r16, r16_detail = side_intersection(real,(380,396),(178,231),+1,rear_real)
    t15, t15_detail = side_intersection(tex,(418,451),(930,1010),-1,[0,tex.shape[0]-.5])
    t16, t16_detail = side_intersection(tex,(587,612),(930,1010),+1,[0,tex.shape[0]-.5])
    texture_xy = np.vstack([tex_socket, t15, t16])
    uv = (texture_xy + .5) / [tex.shape[1],tex.shape[0]]
    world_tex = np.column_stack([uv,np.ones(6)]) @ texture_vertices()
    rbase = data.xpos[model.body('base_link_R').id].copy()
    plate = model.geom('robot_plate_R_geom').id
    np.testing.assert_allclose(rbase[:2], data.geom_xpos[plate,:2], atol=1e-10)
    np.testing.assert_allclose(rbase[2], data.geom_xpos[plate,2]+model.geom_size[plate,2], atol=1e-10)
    real_xy = np.vstack([sampled,r15,r16,[621.,310.]])
    world = np.vstack([world_tex,rbase])
    sim_xy = projection(model,data,world)
    # Independently verify UV orientation and socket corner identity from pixels.
    rendered_socket, _, _ = socket_corners(sim,(308,372,374,475))
    rendered_difference = np.linalg.norm(rendered_socket-sim_xy[:4],axis=1)
    if max(rendered_difference) > 6:
        raise RuntimeError(f'Texture landmark mapping differs from render: {rendered_difference}')
    points = [dict(p, kind='confirmed', confirmed=True, sim_xy=p['before_sim_xy']) for p in raw['points']]
    names = ['插座左上角','插座右上角','插座左下角','插座右下角',
             '分隔条与后沿左侧交点','分隔条与后沿右侧交点','右臂底座中心']
    for j, name in enumerate(names):
        points.append(dict(id=j+11,name=name,real_xy=real_xy[j].tolist(),
                           world_xyz=world[j].tolist(),sim_xy=sim_xy[j].tolist(),
                           kind='estimated' if j in (4,6) else 'auto_texture',
                           confirmed=False, texture_xy=texture_xy[j].tolist() if j<6 else None,
                           source='table_skin_mesh UV and table_photo.png' if j<6 else 'base_link_R origin at plate top',
                           note={4:'篮子遮挡，沿可见分隔条侧边延长估计',
                                 5:'自动找侧边，与已确认的后沿相交',
                                 6:'真机转轴在右侧、被机身和线缆遮挡，标记仅示候选区域'}.get(j,'多组亮度阈值取外四边形角的中位数')))
    result = dict(episode=3,frame=0,scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
                  camera_xml_sha256=raw['camera_xml_sha256'],texture_sha256=hashlib.sha256(TEXTURE.read_bytes()).hexdigest(),
                  plate_commit=active['plate_commit'],points=points,
                  checks=dict(real_socket_thresholds=real_count,texture_socket_thresholds=tex_count,
                              real_socket_spread_px=real_spread.tolist(),texture_socket_spread_px=tex_spread.tolist(),
                              render_socket_uv_check_px=rendered_difference.tolist(),
                              divider_real_left=r15_detail,divider_real_right=r16_detail,
                              divider_texture_left=t15_detail,divider_texture_right=t16_detail))
    (out/'cam_points_extended.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    make_overlay(out,real,sim,points)
    lines = ['# 俯视相机补充对应点', '',
             '1–10 号点已确认。原图 640×480，左上角为 (0,0)。', '',
             '| 编号 | 位置 | 真机像素 (x, y) | 仿真世界坐标 (m) | 像素怎么找 |',
             '|---|---|---|---|---|']
    for p in points[10:]:
        xy=', '.join(f'{x:.1f}' for x in p['real_xy'])
        xyz=', '.join(f'{x:.4f}' for x in p['world_xyz'])
        lines.append(f"| {p['id']} | {p['name']} | ({xy}) | ({xyz}) | {p['note']} |")
    lines.extend(['',
        '11–16 的仿真坐标来自桌面贴图的位置，没有独立的尺量数据。它们在画面上分布更开，但都在桌面上，且贴图可能带有制作时的相机误差。',
        '',
        '15 和 17 用橙色标出。17 对应仿真一号关节转轴在底板上表面的位置，真机画面中只能圈出疑似区域。',
        ''])
    (out/'cam_points_extended_review.md').write_text('\n'.join(lines))
    print(json.dumps(result,ensure_ascii=False))


if __name__ == '__main__':
    main()
