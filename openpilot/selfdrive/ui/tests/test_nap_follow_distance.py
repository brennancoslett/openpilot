"""The comma 4 follow-distance button: what it shows is what is stored."""
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  FOLLOW_DISTANCE_KEY, follow_distance_label, step_follow_distance,
)
from opendbc.car.tesla.preap.nap_params import DEFAULTS, NAPParamKeys


class LaggyParams(dict):
  """A non-blocking put lands later, like the async writer thread in Params."""
  def get(self, key, return_default=False):
    return super().get(key)

  def put(self, key, value, block=False):
    if block:
      self[key] = value


def test_key_and_default_match_opendbc():
  assert FOLLOW_DISTANCE_KEY == NAPParamKeys.FOLLOW_DISTANCE
  assert DEFAULTS[NAPParamKeys.FOLLOW_DISTANCE] == 1


def test_tap_to_model_stores_1():
  p = LaggyParams(NAPFollowDistance=7)
  assert step_follow_distance(p) == 1
  assert p["NAPFollowDistance"] == 1
  assert follow_distance_label(1) == "1 (model)"


def test_taps_step_one_at_a_time():
  p = LaggyParams(NAPFollowDistance=5)
  assert [step_follow_distance(p) for _ in range(4)] == [6, 7, 1, 2]
  assert p["NAPFollowDistance"] == 2


def test_out_of_range_recovers_to_default():
  p = LaggyParams(NAPFollowDistance=9)
  assert follow_distance_label(None) == "personality"
  assert step_follow_distance(p) == 1
