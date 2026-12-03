"""Prepare square real-image box crops and light tuning configurations."""
import argparse
import json

import cv2
import numpy as np
from PIL import Image

from pi05_offline_check import DEFAULT_OUT, ROOT, dump, safe_runtime

OUT = ROOT / 'runs/visual_04'
BASELINES = ('cam_fit', 'cam_old')
SCALES = (20, 30, 40, 43, 44, 45, 46, 47, 48, 49, 50, 60, 70, 80)


def rectify(image, corners, side):
    edge = side - 1
    transform = cv2.getPerspectiveTransform(np.float32(corners), np.float32([[0,0], [edge,0], [edge,edge], [0,edge]]))
    return cv2.warpPerspective(image, transform, (side,side), flags=cv2.INTER_CUBIC)


def init():
    configs = OUT/'configs'
    from fit_main_cam import first_frame_model
    _, model, _ = first_frame_model()
    texture = model.texture('tex_obj').id
    size = (int(model.tex_width[texture]), int(model.tex_height[texture]))

    with np.load(DEFAULT_OUT/'offline_inputs.npz') as inputs:
        top = rectify(inputs['images_top'][0], [[455,292],[491,298],[498,317],[459,313]], 192)
        wrist = rectify(inputs['images_right_wrist'][1], [[244,209],[493,235],[466,357],[226,333]], 256)
    Image.fromarray(top).save(OUT/'box_texture_source_top.png')
    Image.fromarray(wrist).save(OUT/'box_texture_source_wrist.png')
    # The wrist crop resolves the molded grid. Center its color on the top
    # crop to use the same square image on all faces.
    output = np.clip(wrist.astype(float) - wrist.mean(axis=(0,1)) + top.mean(axis=(0,1)), 0,255).astype(np.uint8)
    Image.fromarray(output).resize(size, Image.Resampling.LANCZOS).save(configs/'box_real_grid.png')
    for base in BASELINES:
        variant = json.loads((configs/f'{base}.json').read_text())
        for i in SCALES:
            dump(configs,f'tune_{base}_{i}.json',dict(variant,light_scale=i/100))


def select(base):
    rows = json.loads((OUT/base/'colors.json').read_text())
    samples = [r['regions']['box']['rgb'] for r in rows if r['source']=='real' and r['regions']['box']]
    rgba = [*(np.mean(samples,axis=0)/255).tolist(),1.]
    configs = OUT/'configs'
    table = []
    for i in SCALES:
        rows = json.loads((OUT/f'tune_{base}_{i}'/'colors.json').read_text())
        scenes = {}
        for camera in ('top','right_wrist'):
            data = [r for r in rows if r['view']==camera]
            luma = {source:float(np.mean([r['regions']['table']['luma'] for r in data
                                          if r['source']==source and r['regions']['table']])) for source in ('real','sim')}
            boxes = [r['regions']['box'] for r in data if r['source']=='sim' and r['regions']['box']]
            scenes[camera] = dict(luma=luma,rel_error=abs(luma['sim']/luma['real']-1),
                                  near_white_box=float(np.mean([r['near_white_fraction'] for r in boxes])))
        table.append(dict(scale=i/100,views=scenes,worst_table_error=max(s['rel_error'] for s in scenes.values()),
                          worst_white=max(s['near_white_box'] for s in scenes.values())))
    compliant = [r for r in table if r['worst_table_error']<=.10 and r['worst_white']<=.05]
    selected = min(compliant or table,key=lambda r:r['worst_table_error']+r['worst_white'])
    dump(OUT,'light_tuning.json',dict(camera=base,selected=selected,candidates=table,rgba=rgba))
    common = json.loads((configs/f'{base}.json').read_text())
    color = dict(material=dict(rgba=rgba,specular=.01,shininess=.05))
    tex = dict(texture='box_real_grid.png',material=dict(rgba=[1.,1.,1.,1.],specular=.01,shininess=.05))
    light = dict(light_scale=selected['scale'])
    for name, fields in dict(box_color=color, box_tex=tex, light_dim=light,
                             box_color_light_dim=color|light, box_tex_light_dim=tex|light).items():
        dump(configs,f'{name}.json',common|fields)
    print('LIGHT',selected,'COLOR',rgba,flush=True)


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('init','select'))
    p.add_argument('--base',choices=BASELINES)
    args=p.parse_args()
    safe_runtime(OUT)
    if args.mode=='init':
        init()
    else:
        select(args.base)
