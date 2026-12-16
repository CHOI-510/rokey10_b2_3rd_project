"""Explicit inventory item to segmentation model routing."""

from dataclasses import dataclass


@dataclass(frozen=True)
class ModelTarget:
    group: str
    class_name: str


# Names were read from the supplied model.names dictionaries.
ITEM_TO_MODEL = {
    'toolbox_A': ModelTarget('toolbox_AB', 'toolbox_A'),
    'toolbox_B': ModelTarget('toolbox_AB', 'toolbox_B'),
    'bulb_box': ModelTarget('retail_3cls', 'bulb_box'),
    'engine_oil': ModelTarget('retail_3cls', 'engine_oil'),
    'washer_fluid': ModelTarget('retail_3cls', 'washer_fluid'),
}

MODEL_GROUP_TO_CLASSES = {
    'toolbox_AB': ('toolbox_A', 'toolbox_B'),
    'retail_3cls': ('bulb_box', 'engine_oil', 'washer_fluid'),
}

ITEM_TO_SEG13 = {
    'driver': 'drill',
    'wrench': 'spanner',
    'part_A': 'socket_wrench',
    'socket_wrench': 'socket_wrench',
    'spanner': 'spanner',
    'drill': 'drill',
    'bulb': 'bulb',
    'front_bumper': 'front_bumper',
    'rear_bumper': 'rear_bumper',
}


def resolve_item_model(item, *, legacy_weights, toolbox_weights, retail_weights):
    """Return (weight group, path, class label), or None for unsupported item IDs."""
    target = ITEM_TO_MODEL.get(item)
    if target is not None:
        paths = {'toolbox_AB': toolbox_weights, 'retail_3cls': retail_weights}
        return target.group, str(paths[target.group] or ''), target.class_name
    class_name = ITEM_TO_SEG13.get(item)
    if class_name is not None:
        return 'seg13', str(legacy_weights or ''), class_name
    return None
