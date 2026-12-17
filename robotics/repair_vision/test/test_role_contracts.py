from repair_vision.core.role_contracts import OUTPUT_CONTRACTS, navigation_inputs, surveillance_inputs


def test_navigation_and_surveillance_have_independent_contracts():
    navigation = navigation_inputs(['robot1', 'robot2'], 'nav_cam/rgb')
    surveillance = surveillance_inputs({'cameras': [{'id': 'CCTV_01', 'topic': '/cctv/cctv_01/image_raw'}]})
    assert navigation == {'robot1': '/robot1/nav_cam/rgb', 'robot2': '/robot2/nav_cam/rgb'}
    assert surveillance == {'CCTV_01': '/cctv/cctv_01/image_raw'}
    assert OUTPUT_CONTRACTS['navigation'][0] != OUTPUT_CONTRACTS['surveillance'][0]
    assert OUTPUT_CONTRACTS['surveillance'][2] == 'map'
