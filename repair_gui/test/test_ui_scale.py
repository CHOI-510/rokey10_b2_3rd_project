"""화면 크기 배율 (Qt 불필요)."""
import pytest
from repair_gui import ui_scale as u


@pytest.fixture(autouse=True)
def _restore():
    k = u._k
    yield
    u._k = k


@pytest.mark.parametrize('w,h,user,want', [
    (1920, 1080, '', 1.35), (2560, 1600, '', 1.8), (3840, 2160, '', 2.7),
    (1366, 768, '', 1.0),                       # 작은 화면은 예전 크기 아래로 줄이지 않는다
    (1920, 1080, '1.2', 1.62), (1920, 1080, 'abc', 1.35), (1920, 1080, '0', 1.35), (1920, 1080, 'nan', 1.35),
])
def test_factor(w, h, user, want):
    assert u.factor(w, h, user) == pytest.approx(want, abs=0.01)


def test_css_scales_sizes_but_not_lines(monkeypatch):
    monkeypatch.delenv('REPAIR_GUI_SCALE', raising=False)
    u.setup(1920, 1080)
    assert u.css('font-size:13px;border:1px solid #100;padding:8px 10px') == \
        'font-size:18px;border:1px solid #100;padding:11px 14px'
