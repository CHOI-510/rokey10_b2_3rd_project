"""Compatibility import for the independent Isaac suction workflows."""

from shop_config import _load_module

detect_horizontal_box = _load_module('stock_box_geometry').detect_horizontal_box
