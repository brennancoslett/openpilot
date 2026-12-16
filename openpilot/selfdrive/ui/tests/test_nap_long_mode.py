"""The speed-control selector maps one choice onto the two params opendbc reads."""
import pytest

from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  LONG_MODE_PEDAL, LONG_MODE_STALK, LONG_MODE_STOCK, get_long_mode, set_long_mode,
)


class FakeParams(dict):
  def get_bool(self, key):
    return bool(self.get(key, False))

  def put_bool(self, key, value, block=False):
    self[key] = bool(value)


@pytest.mark.parametrize("mode, pedal, no_pedal_acc", [
  (LONG_MODE_STOCK, False, False),
  (LONG_MODE_STALK, False, True),
  (LONG_MODE_PEDAL, True, False),
])
def test_round_trip(mode, pedal, no_pedal_acc):
  p = FakeParams(NAPPedalEnabled=True, NAPNoPedalACCEnabled=True)
  set_long_mode(p, mode)
  assert (p.get_bool("NAPPedalEnabled"), p.get_bool("NAPNoPedalACCEnabled")) == (pedal, no_pedal_acc)
  assert get_long_mode(p) == mode


def test_pedal_wins_when_both_are_set():
  # matches the runtime rule: no_pedal_acc = nap_conf.no_pedal_acc and not use_pedal
  assert get_long_mode(FakeParams(NAPPedalEnabled=True, NAPNoPedalACCEnabled=True)) == LONG_MODE_PEDAL
