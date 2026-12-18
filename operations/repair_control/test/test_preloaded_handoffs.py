"""Demo shortcut: control can start with items already handed off to a workplace."""
import pytest

from repair_control.ops import parse_preloaded_handoffs


def test_parses_pairs_and_ignores_blank_text():
    assert parse_preloaded_handoffs('') == []
    assert parse_preloaded_handoffs(None) == []
    assert parse_preloaded_handoffs(' lift_1:toolbox_A , lift_2:toolbox_B ') == [
        ('lift_1', 'toolbox_A'), ('lift_2', 'toolbox_B')]


@pytest.mark.parametrize('text', ['lift_1', 'lift_1:', ':toolbox_A', 'lift_1:toolbox_A,broken'])
def test_rejects_entries_without_workplace_and_item(text):
    with pytest.raises(ValueError, match='preloaded_handoffs'):
        parse_preloaded_handoffs(text)
