"""In-memory appearance overrides for Plan 05, shared by inference and videos."""
import json
from pathlib import Path

import numpy as np


def load_variant(path):
    path = Path(path).expanduser().resolve(strict=True)
    variant = json.loads(path.read_text())
    if 'texture' in variant:
        variant['texture'] = str((path.parent / variant['texture']).resolve(strict=True))
    return variant


def apply_variant(model, variant):
    if 'camera' in variant:
        camera = variant['camera']
        body = model.body('main_cam_body')
        body.pos[:] = camera['position']
        quat = np.asarray(camera['quaternion'])
        body.quat[:] = quat / np.linalg.norm(quat)
        model.cam_fovy[model.camera('main_cam').id] = camera['fovy']
    if 'material' in variant:
        material = model.mat('mat_box')
        for name, value in variant['material'].items():
            getattr(model, 'mat_' + name)[material.id] = value
    if 'light_scale' in variant:
        scale = variant['light_scale']
        for name in ('ambient', 'diffuse', 'specular'):
            getattr(model.vis.headlight, name)[:] *= scale
        key = model.light('key').id
        for name in ('ambient', 'diffuse', 'specular'):
            getattr(model, 'light_' + name)[key] *= scale
    if 'texture' in variant:
        from PIL import Image

        # This scene's object-photo texture is allocated but has no geom using it.
        # Reuse the allocation before Renderer creation so the XML stays frozen.
        texture = model.texture('tex_obj').id
        users = np.flatnonzero(np.any(model.mat_texid == texture, axis=1))
        if np.isin(model.geom_matid, users).any():
            raise ValueError('Texture slot is already used by a geom')
        original = model.mat('mat_obj_photo').id
        box = model.mat('mat_box').id
        height, width = int(model.tex_height[texture]), int(model.tex_width[texture])
        channels, address = int(model.tex_nchannel[texture]), int(model.tex_adr[texture])
        if channels != 3:
            raise ValueError(f'Expected RGB texture, got {channels} channels')
        with Image.open(variant['texture']) as texture_image:
            pixels = np.asarray(texture_image.convert('RGB').resize((width, height), Image.Resampling.LANCZOS))
        model.tex_data[address:address+pixels.size] = pixels.ravel()
        model.mat_texid[box] = model.mat_texid[original]
        model.mat_texrepeat[box] = model.mat_texrepeat[original]
        model.mat_texuniform[box] = model.mat_texuniform[original]


def top_transform(model, variant, height=480, width=640):
    if 'distortion' not in variant:
        return None
    import cv2

    f = height / (2 * np.tan(np.deg2rad(model.cam_fovy[model.camera('main_cam').id]) / 2))
    cx, cy = (width - 1) / 2, (height - 1) / 2
    camera = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
    k1, k2 = variant['distortion']
    yy, xx = np.indices((height, width), dtype=np.float32)
    coords = np.stack((xx, yy), axis=-1).reshape(-1, 1, 2)
    maps = cv2.undistortPointsIter(coords, camera, np.array([k1, k2, 0, 0, 0.]),
                                   None, camera, (3, 40, 1e-7)).reshape(height, width, 2)

    def transform(image):
        return cv2.remap(image, maps, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    return transform
