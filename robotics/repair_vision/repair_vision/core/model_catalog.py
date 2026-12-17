"""Explicit inventory item to segmentation model routing."""

from dataclasses import dataclass

from repair_common.config_loader import ConfigLoader


@dataclass(frozen=True)
class ModelTarget:
    group: str
    class_name: str


MODEL_GROUPS = ConfigLoader().load('vision/models.yaml')['groups']
ITEM_TO_MODEL = {
    item: ModelTarget(group, label)
    for group, spec in MODEL_GROUPS.items() if group != 'seg13'
    for item, label in spec['classes'].items()
}
MODEL_GROUP_TO_CLASSES = {group: tuple(spec['classes'].values()) for group, spec in MODEL_GROUPS.items()
                          if group != 'seg13'}
ITEM_TO_SEG13 = MODEL_GROUPS['seg13']['classes']


def resolve_item_model(item, *, legacy_weights, toolbox_weights, retail_weights, stock_weights=""):
    """Return (weight group, path, class label), or None for unsupported item IDs."""
    target = ITEM_TO_MODEL.get(item)
    if target is not None:
        paths = {'toolbox_AB': toolbox_weights, 'retail_3cls': retail_weights, 'stock_boxes': stock_weights}
        return target.group, str(paths[target.group] or ''), target.class_name
    class_name = ITEM_TO_SEG13.get(item)
    if class_name is not None:
        return 'seg13', str(legacy_weights or ''), class_name
    return None
