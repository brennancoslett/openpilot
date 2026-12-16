"""Shared NAP settings content.

Constants and user-facing text used by the NAP settings panels. Both UI trees
import from here so the safety-critical instruction strings (EPAS flash,
calibration, restore) have a single source.
"""

from openpilot.system.ui.lib.multilang import tr_noop

# Preset values for float/int params exposed as multiple-button selectors.
BRAKE_FACTOR_PRESETS = [0.5, 1.0, 1.5, 2.0]
PEDAL_CAN_BUS_VALUES = [0, 2]

# Longitudinal mode: one choice, stored in the two params opendbc already reads
# (nap_conf.use_pedal / nap_conf.no_pedal_acc), so the car side is unchanged.
# Both are read at fingerprint time, so a change needs a reboot.
LONG_MODE_STOCK = 0  # stock cruise; openpilot steers only
LONG_MODE_STALK = 1  # no-pedal ACC: openpilot sets speed by spoofing the cruise stalk
LONG_MODE_PEDAL = 2  # Comma Pedal interceptor


def get_long_mode(params) -> int:
  # The pedal wins when both are set, as it does at runtime.
  if params.get_bool("NAPPedalEnabled"):
    return LONG_MODE_PEDAL
  if params.get_bool("NAPNoPedalACCEnabled"):
    return LONG_MODE_STALK
  return LONG_MODE_STOCK


def set_long_mode(params, mode: int) -> None:
  # Blocking writes: the panel reads the mode back when it is closed, and a
  # queued write could still be in flight then.
  params.put_bool("NAPPedalEnabled", mode == LONG_MODE_PEDAL, block=True)
  params.put_bool("NAPNoPedalACCEnabled", mode == LONG_MODE_STALK, block=True)

# Follow distance is a 1..7 enum; values match the tap-spoof step on the stalk.
FOLLOW_DISTANCE_MIN = 1
FOLLOW_DISTANCE_MAX = 7
# Gap each setting holds; 1 leaves it to the driving model (see long_mpc.NAP_T_FOLLOW).
FOLLOW_DISTANCE_SECONDS = {2: 2.0, 3: 2.2, 4: 2.4, 5: 2.6, 6: 2.8, 7: 3.0}
FOLLOW_DISTANCE_KEY = "NAPFollowDistance"
FOLLOW_DISTANCE_DEFAULT = 1


def get_follow_distance(params) -> int | None:
  """The stored follow distance, or None when it is out of range (the planner then uses the personality)."""
  value = params.get(FOLLOW_DISTANCE_KEY, return_default=True)
  return value if isinstance(value, int) and FOLLOW_DISTANCE_MIN <= value <= FOLLOW_DISTANCE_MAX else None


def follow_distance_label(value: int | None) -> str:
  if value is None:
    return "personality"
  if value == FOLLOW_DISTANCE_MIN:
    return f"{value} (model)"
  return f"{value} ({FOLLOW_DISTANCE_SECONDS[value]:.1f} s)"


def step_follow_distance(params) -> int:
  """One tap of the comma 4 button: 1..7, wrapping 7 -> 1. Returns the value stored.

  Blocking write: a queued one is still in flight when the button redraws and
  when the next tap reads it, so both saw the old value. The label then
  trailed a tap behind -- "1 (model)" on screen with 2 stored -- and each tap
  stepped from a stale value.
  """
  current = get_follow_distance(params)
  if current is None:
    nxt = FOLLOW_DISTANCE_DEFAULT  # recover to the default gap, not straight to the tightest one
  else:
    nxt = FOLLOW_DISTANCE_MIN if current >= FOLLOW_DISTANCE_MAX else current + 1
  params.put(FOLLOW_DISTANCE_KEY, nxt, block=True)
  return nxt

# Radar lateral offset bounds (meters). Added to radar yRel in
# radar_interface.py. Negative = shift toward left; positive = toward right.
# ~0.27 is typical for the 3D-printed factory-location mount.
RADAR_OFFSET_MIN = -2.0
RADAR_OFFSET_MAX = 2.0


CALIBRATE_PEDAL_INSTRUCTIONS = tr_noop("""Keep the car ON for calibration.

1. Stop the vehicle and disengage assistance.
2. Select Neutral and hold the brake.
3. Release the accelerator.
4. Check that the pedal connector is seated.
5. Select the pedal's CAN bus below.

Start pauses driving assistance. Cancel stops calibration.
Settings are saved only after calibration succeeds.

When finished, turn the car off to Exit,
or choose Restart device. No automatic restart.""")



CALIBRATE_RADAR_INSTRUCTIONS = """\
NAP Radar Calibrator

This script displays filtered radar points to help align the Bosch radar.

PRECONDITIONS:
  1. Vehicle must be safely parked
  2. Radar must be properly mounted and connected
  3. Place a calibration target 3-10m ahead, centered on the vehicle axis

The calibration display will show:
  - Radar points within 2.5-14.5m ahead
  - Lateral offset from center
  - Adjust radar aim until target shows ~0.0m lateral

Press START when ready to begin."""


TEST_RADAR_INSTRUCTIONS = """\
NAP Radar Test

This script displays live radar data for testing and verification.

The test will show:
  - All detected radar points
  - Distance and relative velocity
  - Track status and confidence

This is useful for:
  - Verifying radar installation
  - Checking radar alignment
  - Debugging radar issues

Press START to begin the radar test."""


FLASH_EPAS_INSTRUCTIONS = """\
EPAS Firmware Flash

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will modify your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the flash if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the flash will brick the EPAS module

RISKS:
  - Incorrect firmware can disable power steering
  - Interrupted flash can brick the EPAS module
  - This modification may void warranties

Only proceed if you:
  - Fully understand the implications
  - Have backup EPAS firmware available
  - Are comfortable with the risks involved

Press START only if you accept these risks."""


BACKUP_EPAS_INSTRUCTIONS = """\
EPAS Firmware Backup

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on. If the car
   is not on, the script will time out.)

This action only reads the stock EPAS firmware and saves it.
No flashing or firmware modifications are performed.

Run this before any Flash operation so you have a local backup.

PRECONDITIONS:
  - Stable 12V power
  - Do not power-cycle during extraction

Press START to extract the EPAS firmware backup."""


RESTORE_EPAS_INSTRUCTIONS = """\
EPAS Firmware Restore

STEP 1 — POWER THE CAR ON NOW:
  - Key fob inside the car
  - Foot on the brake
  - Car should be in Park and stay there
  - Do not drive
  (The EPAS ECU only responds when the car is on.)

WARNING: This will reflash your steering system firmware!

POWER REQUIREMENTS:
  - 12V battery must be healthy and at a normal charge
  - Do NOT start the restore if the car has been sitting cold
    with marginal voltage
  - Power loss DURING the restore will brick the EPAS module

This operation:
  - Uses the extracted stock EPAS firmware image
  - May take several minutes to complete
  - Should NOT be interrupted once started

RISKS:
  - Interrupted flash can brick the EPAS module
  - Incorrect image can disable power steering

Only proceed if you:
  - Need to return to stock EPAS firmware
  - Understand and accept the risks

Press START only if you accept these risks."""


ACKNOWLEDGMENTS_INTRO = "Special thanks to the following members. This project wouldn't be possible without you:"

ACKNOWLEDGMENTS_NAMES = [
  "Boggyver and the Tinkla Project",
  "Lukas Loetkolben",
  "Johnmr1",
  "SeriouslySerious",
  "Pod042",
  "1FrostlySlime",
]


def acknowledgments_html() -> str:
  """Render the acknowledgments block as HTML for HtmlRenderer."""
  names_html = "<br>".join(f"<b>{n}</b>" for n in ACKNOWLEDGMENTS_NAMES)
  return f"<p>{ACKNOWLEDGMENTS_INTRO}</p><p>{names_html}</p>"


def acknowledgments_text() -> str:
  """Render the acknowledgments block as plain text."""
  bullets = "\n".join(f"  {n}" for n in ACKNOWLEDGMENTS_NAMES)
  return f"{ACKNOWLEDGMENTS_INTRO}\n\n{bullets}"


def find_preset_index(presets: list, value, default: int = 0) -> int:
  """Find the closest matching preset index for a given value."""
  try:
    return presets.index(value)
  except ValueError:
    return min(range(len(presets)), key=lambda i: abs(presets[i] - value))


def pedal_calibration_entry_block_reason() -> str | None:
  """Pedal-only exception: parked offroad, or ignition-on stationary/disengaged."""
  from openpilot.selfdrive.ui.ui_state import ui_state
  from scripts.nap.pedal_session import admission_from_submaster
  return admission_from_submaster(ui_state.sm)


def pedal_calibration_entry_enabled() -> bool:
  """True when Calibrate Pedal may open the in-process wizard.

  Engaged or moving stay blocked. Waiting for vehicle state still opens
  the wizard so Start can show the reason instead of hiding the entry.
  """
  reason = pedal_calibration_entry_block_reason()
  if reason is None:
    return True
  return "waiting" in reason
