"""Parse scene start-state options: --preplace ITEM=X,Y,Z and --park-vehicle VEHICLE=LIFT."""
import math


def parse_preplace(entries, items):
    """Return [(item, [x, y, z]), ...] or raise ValueError naming the bad entry."""
    result = []
    for entry in entries:
        name, separator, values = entry.partition('=')
        if not separator or name not in items or not items[name].get('prim'):
            raise ValueError(f'--preplace {entry}: expected ITEM=X,Y,Z with a registered scene item')
        try:
            position = [float(value) for value in values.split(',')]
        except ValueError:
            position = []
        if len(position) != 3 or not all(map(math.isfinite, position)):
            raise ValueError(f'--preplace {entry}: position must be three finite metres X,Y,Z')
        result.append((name, position))
    return result


def parse_park_vehicles(entries, equipment):
    """Return {vehicle: lift} for --park-vehicle VEHICLE=LIFT entries or raise ValueError."""
    result = {}
    for entry in entries:
        vehicle, separator, lift = entry.partition('=')
        spec = equipment.get(vehicle) or {}
        if (not separator or spec.get('kind') != 'vehicle'
                or (equipment.get(lift) or {}).get('kind') != 'lift' or vehicle in result):
            raise ValueError(f'--park-vehicle {entry}: expected VEHICLE=LIFT with registered equipment, once per vehicle')
        result[vehicle] = lift
    if len(set(result.values())) != len(result):
        raise ValueError('--park-vehicle: one vehicle per lift')
    return result
