"""NAP settings panel for the comma 4 / mici UI tree.

Mirrors selfdrive/ui/layouts/settings/nap.py for the BigButton/NavScroller
vocabulary used on the comma 4. Phase 1 stub: three controls (pedal
interceptor toggle, radar enabled toggle, flash EPAS button).
Subsequent phases add the rest.
"""
from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigMultiToggle, BigParamControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, BigInputDialog
from openpilot.selfdrive.ui.mici.layouts.settings.nap_script import launch_script, open_pedal_wizard
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  BACKUP_EPAS_INSTRUCTIONS,
  FLASH_EPAS_INSTRUCTIONS,
  FOLLOW_DISTANCE_MAX,
  FOLLOW_DISTANCE_MIN,
  FOLLOW_DISTANCE_SECONDS,
  PEDAL_CAN_BUS_VALUES,
  RADAR_OFFSET_MAX,
  RADAR_OFFSET_MIN,
  RESTORE_EPAS_INSTRUCTIONS,
  get_long_mode,
  pedal_calibration_entry_enabled,
  set_long_mode,
)
from openpilot.selfdrive.ui.radar.radar_view import RadarMonitorDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from opendbc.car.tesla.preap.nap_params import DEFAULTS, NAPParamKeys


def _reboot_dialog() -> None:
  def confirm():
    Params().put_bool("DoReboot", True)
  icon = gui_app.texture("icons_mici/settings/device/reboot.png", 64, 70)
  gui_app.push_widget(BigConfirmationDialog("slide to\nreboot now", icon, confirm))


def _reboot_on_toggle(_):
  _reboot_dialog()


def _confirm_then_flash(slider_title: str, runner_title: str, instructions: str, module: str):
  """Slide-to-confirm dialog before launching a destructive EPAS script.

  Adds a deliberate gesture before an irreversible firmware operation.
  Read-only operations (extract, calibration, test) skip this.
  """
  def confirm():
    launch_script(runner_title, instructions, module)
  icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
  gui_app.push_widget(BigConfirmationDialog(slider_title, icon, confirm, red=True))


class LongModeToggle(BigMultiToggle):
  """Stock CC / stalk spam / pedal, one tap per step.

  Tapping through the options must not prompt for a reboot at every step, so
  this only writes the params; the panel offers the reboot once, on the way
  out, if the selection differs from the mode the car booted in.
  """
  OPTIONS = ["stock CC", "stalk spam", "pedal"]

  def __init__(self):
    super().__init__("cruise mode", self.OPTIONS, select_callback=self._on_select)
    self._params = Params()
    self.refresh()

  def _on_select(self, value: str):
    set_long_mode(self._params, self.OPTIONS.index(value))

  def refresh(self):
    self.set_value(self.OPTIONS[get_long_mode(self._params)])

  def show_event(self):
    super().show_event()
    self.refresh()


class FollowDistanceButton(BigButton):
  """Steps NAPFollowDistance through 1..7 on each tap, wrapping 7 -> 1.

  BigMultiToggle can't hold this: it stacks one 35 px pill per option inside
  a 180 px button, and seven pills overflow it. The value is re-read whenever
  the panel is shown because the cruise stalk's distance dial writes the same
  param (opendbc preap/carstate.py).
  """
  def __init__(self):
    super().__init__("follow distance", "")
    self._params = Params()
    self.set_click_callback(self._step)
    self.refresh()

  def _current(self) -> int | None:
    value = self._params.get(NAPParamKeys.FOLLOW_DISTANCE, return_default=True)
    return value if isinstance(value, int) and FOLLOW_DISTANCE_MIN <= value <= FOLLOW_DISTANCE_MAX else None

  @staticmethod
  def label(value: int | None) -> str:
    # Out of range, the planner ignores the param and follows the driving
    # personality's gap instead, so say that rather than show a number.
    if value is None:
      return "personality"
    if value == FOLLOW_DISTANCE_MIN:
      return f"{value} (model)"
    return f"{value} ({FOLLOW_DISTANCE_SECONDS[value]:.1f} s)"

  def _step(self):
    current = self._current()
    if current is None:
      # Recover to the default gap, not straight to the tightest one.
      nxt = DEFAULTS[NAPParamKeys.FOLLOW_DISTANCE]
    else:
      nxt = FOLLOW_DISTANCE_MIN if current >= FOLLOW_DISTANCE_MAX else current + 1
    self._params.put(NAPParamKeys.FOLLOW_DISTANCE, nxt)
    self.refresh()

  def refresh(self):
    self.set_value(self.label(self._current()))

  def show_event(self):
    super().show_event()
    self.refresh()


class RadarSettingsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    radar_enabled = BigParamControl("radar enabled", NAPParamKeys.RADAR_ENABLED,
                                    toggle_callback=_reboot_on_toggle)
    radar_enabled.set_enabled(ui_state.is_offroad)

    radar_upside_down = BigParamControl("radar upside down", NAPParamKeys.RADAR_UPSIDE_DOWN,
                                        toggle_callback=_reboot_on_toggle)
    radar_upside_down.set_enabled(ui_state.is_offroad)

    ignore_hw_fail = BigParamControl("ignore radar hardware fail", NAPParamKeys.RADAR_IGNORE_HW_FAIL)

    def on_radar_hud(checked):
      ui_state.radar_hud = checked

    radar_hud = BigParamControl("radar HUD", NAPParamKeys.RADAR_HUD, toggle_callback=on_radar_hud)

    radar_offset_btn = BigButton("radar lateral offset", self._radar_offset_label())
    radar_offset_btn.set_click_callback(lambda: self._open_radar_offset_input(radar_offset_btn))

    donor_vin_btn = BigButton("donor radar vin", self._radar_vin_label())
    donor_vin_btn.set_click_callback(lambda: self._open_radar_vin_input(donor_vin_btn))

    read_vin_btn = BigButton("read vin", self._read_vin_label())
    read_vin_btn.set_click_callback(lambda: self._on_read_vin(read_vin_btn))

    radar_position = BigMultiValueParamToggle(
      "donor radar position",
      NAPParamKeys.RADAR_POSITION,
      values=[0, 1, 2],
      labels=["0", "1", "2"],
      default_value=0,
    )

    radar_epas = BigMultiValueParamToggle(
      "donor epas type",
      NAPParamKeys.RADAR_EPAS_TYPE,
      values=[0, 1, 2, 3, 4],
      labels=["0", "1", "2", "3", "4"],
      default_value=0,
    )

    live_radar_btn = BigButton("live radar", "open")
    live_radar_btn.set_click_callback(lambda: gui_app.push_widget(RadarMonitorDialog()))

    self._scroller.add_widgets([
      radar_enabled,
      radar_upside_down,
      ignore_hw_fail,
      radar_hud,
      radar_offset_btn,
      donor_vin_btn,
      read_vin_btn,
      radar_position,
      radar_epas,
      live_radar_btn,
    ])

  def _radar_offset_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      return f"{float(raw or 0):+.2f}m"
    except (TypeError, ValueError):
      return "+0.00m"

  def _radar_vin_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_DONOR_VIN, return_default=True) or ""
    if isinstance(raw, bytes):
      raw = raw.decode("ascii", errors="ignore")
    vin = "".join(ch for ch in str(raw).upper() if ch.isalnum())
    return vin if len(vin) == 17 else "not set"

  def _read_vin_label(self) -> str:
    return "reading..." if self._params.get_bool(NAPParamKeys.RADAR_READ_VIN) else "read"

  def _open_radar_offset_input(self, btn: BigButton) -> None:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      default_text = f"{float(raw or 0):.2f}"
    except (TypeError, ValueError):
      default_text = "0.00"

    def on_confirm(text: str) -> None:
      try:
        v = float(text)
      except (TypeError, ValueError):
        return
      v = max(RADAR_OFFSET_MIN, min(RADAR_OFFSET_MAX, v))
      try:
        self._params.put(NAPParamKeys.RADAR_OFFSET, v)
      except Exception:
        return
      btn.set_value(self._radar_offset_label())

    gui_app.push_widget(BigInputDialog(
      f"radar offset (m, {RADAR_OFFSET_MIN} to {RADAR_OFFSET_MAX})",
      default_text=default_text,
      confirm_callback=on_confirm,
    ))

  def _open_radar_vin_input(self, btn: BigButton) -> None:
    current = self._radar_vin_label()

    def on_confirm(text: str) -> None:
      vin = "".join(ch for ch in (text or "").upper() if ch.isalnum())
      try:
        self._params.put(NAPParamKeys.RADAR_DONOR_VIN, vin if len(vin) == 17 else "")
      except Exception:
        return
      btn.set_value(self._radar_vin_label())

    gui_app.push_widget(BigInputDialog(
      "donor radar vin",
      default_text="" if current == "not set" else current,
      minimum_length=0,
      confirm_callback=on_confirm,
    ))

  def _on_read_vin(self, btn: BigButton) -> None:
    if ui_state.engaged:
      gui_app.push_widget(BigDialog("disengage first", "VIN read is blocked while engaged."))
      return

    def confirm():
      self._params.put_bool(NAPParamKeys.RADAR_READ_VIN, True)
      btn.set_value(self._read_vin_label())

    icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
    gui_app.push_widget(BigConfirmationDialog("slide to\nread vin", icon, confirm))


class NAPLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._params.put_bool(NAPParamKeys.FORCE_PRE_AP, True)

    # set_enabled accepts bool | Callable[[], bool]. Pass methods directly
    # (e.g. ui_state.is_offroad), NOT lambdas-wrapping-methods. The form
    # `lambda: ui_state.is_offroad` returns the bound method object —
    # always truthy — and silently leaves destructive actions clickable
    # while onroad.

    # ── Longitudinal control ─────────────────────────
    # Stock CC / stalk spam / pedal. All three are read at fingerprint time;
    # the reboot is offered once when leaving the panel (see hide_event).
    self._boot_long_mode = get_long_mode(self._params)
    long_mode = LongModeToggle()
    long_mode.set_enabled(ui_state.is_offroad)

    adaptive_accel = BigParamControl("adaptive accel limits", NAPParamKeys.ADAPTIVE_ACCEL)
    # The planner re-reads it every second: applies mid-drive, no reboot.
    dynamic_experimental = BigParamControl("dynamic experimental", NAPParamKeys.DYNAMIC_EXPERIMENTAL)

    # The planner re-reads NAPFollowDistance every second, so this applies
    # mid-drive without a reboot.
    follow_distance = FollowDistanceButton()

    # Pedal mode: releasing the brake at a stop resumes the set speed. Read
    # live by carstate, so no reboot.
    auto_resume = BigParamControl("resume after stop", NAPParamKeys.AUTO_RESUME)

    # ── Pedal hardware ───────────────────────────────
    # default_value=2 matches NAPPedalCanBus declared default in params_keys.h
    # and the runtime fallback ("any nonzero is bus 2"). If the param is set
    # to an out-of-range value (1, etc.), the widget rewrites it to 2 rather
    # than render bus 0 while the runtime acts as bus 2.
    pedal_can_bus = BigMultiValueParamToggle(
      "pedal can bus",
      NAPParamKeys.PEDAL_CAN_BUS,
      values=PEDAL_CAN_BUS_VALUES,
      labels=["bus 0", "bus 2"],
      default_value=2,
      toggle_callback=_reboot_on_toggle,
    )
    pedal_can_bus.set_enabled(ui_state.is_offroad)

    pedal_calib_status = BigButton(
      "pedal calibration",
      "calibrated" if self._params.get_bool(NAPParamKeys.PEDAL_CALIB_DONE) else "not calibrated",
    )

    # Pedal calibration is hosted in-process. Engaged/moving stay blocked;
    # waiting for vehicle state still opens the wizard so Start can show why.
    calibrate_pedal_btn = BigButton("calibrate pedal", "start")
    calibrate_pedal_btn.set_click_callback(open_pedal_wizard)
    calibrate_pedal_btn.set_enabled(pedal_calibration_entry_enabled)

    radar_settings_btn = BigButton("radar settings", "open")
    radar_settings_btn.set_click_callback(lambda: gui_app.push_widget(RadarSettingsLayoutMici()))

    # ── iBooster (locked off) ────────────────────────
    ibooster_enabled = BigParamControl("ibooster enabled", NAPParamKeys.IBOOSTER_ENABLED)
    ibooster_enabled.set_enabled(False)

    # ── Display ──────────────────────────────────────
    # Pins the onroad MAX box up for the whole drive instead of letting it fade
    # a moment after the set speed settles, and moves the driver-monitoring icon
    # to the bottom-right so the two don't share the top-left corner. Mainly for
    # no-pedal ACC, where the stock cluster's own readout blanks between spoofed
    # presses. ui_state re-reads params every 5 s, so no reboot.
    always_show_max_speed = BigParamControl("always show max speed",
                                            NAPParamKeys.ALWAYS_SHOW_MAX_SPEED)

    # ── Advanced (locked on) ─────────────────────────
    force_pre_ap = BigParamControl("force pre-ap mode", NAPParamKeys.FORCE_PRE_AP)
    force_pre_ap.set_enabled(False)

    # ── Actions ──────────────────────────────────────
    backup_epas_btn = BigButton("backup epas", "extract")
    backup_epas_btn.set_click_callback(
      lambda: launch_script("Backup EPAS Firmware", BACKUP_EPAS_INSTRUCTIONS,
                            "scripts.nap.extract_epas",
                            ))
    backup_epas_btn.set_enabled(ui_state.is_offroad)

    flash_epas_btn = BigButton("flash epas", "flash")
    flash_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nflash epas",
        "Flash EPAS Firmware", FLASH_EPAS_INSTRUCTIONS, "scripts.nap.flash_epas",
      ))
    flash_epas_btn.set_enabled(ui_state.is_offroad)

    restore_epas_btn = BigButton("restore epas", "restore")
    restore_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nrestore epas",
        "Restore EPAS Firmware", RESTORE_EPAS_INSTRUCTIONS, "scripts.nap.restore_epas",
      ))
    restore_epas_btn.set_enabled(ui_state.is_offroad)

    self._scroller.add_widgets([
      long_mode,
      adaptive_accel,
      dynamic_experimental,
      follow_distance,
      auto_resume,
      pedal_can_bus,
      pedal_calib_status,
      calibrate_pedal_btn,
      radar_settings_btn,
      ibooster_enabled,
      always_show_max_speed,
      force_pre_ap,
      backup_epas_btn,
      flash_epas_btn,
      restore_epas_btn,
    ])


  def hide_event(self):
    super().hide_event()
    # Leaving the panel: if the speed-control mode now differs from the one the
    # car booted in, it only takes effect after a reboot, so offer it once here
    # rather than after every tap through the options. Offroad only -- the
    # selector is offroad-gated, and this must never appear over a drive.
    if ui_state.is_offroad() and get_long_mode(self._params) != self._boot_long_mode:
      _reboot_dialog()
