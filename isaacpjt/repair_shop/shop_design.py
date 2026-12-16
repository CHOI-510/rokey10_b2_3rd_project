"""Compose the non-physical visual design layer over the loaded shop stage."""
from __future__ import annotations

import os


def apply_design_layer(stage, layer_path: str) -> None:
    """Add the shop styling as a session sublayer without editing the base USD."""
    from pxr import Sdf

    path = os.path.abspath(layer_path)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'shop design layer is missing: {path}')
    if Sdf.Layer.FindOrOpen(path) is None:
        raise RuntimeError(f'cannot open shop design layer: {path}')

    session = stage.GetSessionLayer()
    sublayers = list(session.subLayerPaths)
    if path not in [os.path.abspath(p) for p in sublayers]:
        session.subLayerPaths = [path, *sublayers]
