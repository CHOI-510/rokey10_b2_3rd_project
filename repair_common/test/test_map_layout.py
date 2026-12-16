from repair_common import map_layout


def test_default_map_has_places_and_zones_without_traffic_overlay():
    layout = map_layout.build()
    assert layout['points'] and layout['zones']
    assert layout['edges'] == [] and layout['zone_edges'] == {}
