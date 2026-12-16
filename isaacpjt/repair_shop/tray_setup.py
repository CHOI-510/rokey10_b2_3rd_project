"""Align the mobile tray contact surfaces with their configured work height."""
from pxr import Gf


def set_tray_surface_height(stage, height_m):
    height_m = float(height_m)
    if height_m <= 0.0:
        raise ValueError('tray surface height must be positive')
    for name in ('Tray1', 'Tray2'):
        path = f'/World/{name}/Top'
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            continue
        translate = prim.GetAttribute('xformOp:translate')
        scale = prim.GetAttribute('xformOp:scale')
        if not translate or not scale:
            raise RuntimeError(f'{path} needs translate and scale xform ops')
        center = translate.Get()
        size = scale.Get()
        half_height = height_m - float(center[2])
        if half_height <= 0.0:
            raise ValueError(f'{path} center is above requested surface height')
        # USD Cube size=1 uses +/-0.5 local extents, so scale is its full height.
        scale.Set(Gf.Vec3f(float(size[0]), float(size[1]), 2.0 * half_height))
