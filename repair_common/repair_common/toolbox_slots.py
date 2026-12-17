"""Shared identity mapping between reservations and Isaac prims."""


def slot_specs(config):
    slots = {}
    for rack, entries in config['racks'].items():
        for name, entry in entries.items():
            slot_id = f'{rack}_{name}'
            item = entry['item']
            # Keep the two original paths for standalone arm regression tools.
            prim_name = item if rack == 'tool_rack' and name in ('a1', 'b1') else slot_id
            slots[slot_id] = {
                **entry, 'rack': rack, 'asset': item, 'prim': f'/World/items/{prim_name}',
            }
    return slots
