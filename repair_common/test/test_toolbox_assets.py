"""공구상자 A/B 는 몸통 수직 파지용(폭 110 mm · 손잡이 없음)만 쓴다 (#65).
장면 USD 는 repair_equipment/asset/ 를, sim_config 는 isaacpjt/repair_shop/assets/toolbox/ 를 참조한다 → 두 벌이 같아야 한다 (#76 회귀 방지)."""
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCENE = ROOT / 'repair_equipment/asset'
SIM = ROOT / 'isaacpjt/repair_shop/assets/toolbox'


@pytest.mark.parametrize('name', ['Toolbox_A_Gripper.usda', 'Toolbox_B_Gripper.usda'])
def test_toolbox_is_narrow_without_handle_in_both_copies(name):
    if not (SCENE / name).exists() or not (SIM / name).exists():
        pytest.skip('Isaac 에셋 없음')
    scene, sim = (SCENE / name).read_text(), (SIM / name).read_text()
    assert scene == sim, f'{name}: repair_equipment/asset 와 assets/toolbox 가 다르다'
    assert 'grasp:bodyWidth = 0.11' in scene
    for handle in ('HandlePost', 'GripBar'):
        assert handle not in scene, f'{name}: 손잡이({handle})가 남아 있다'
