<div align="center" style="text-align: center;">

<h1>NAPalm</h1>

<p>
  <b>NotAutopilot, now with C4.</b>
  <br>
  Pre-Autopilot Tesla Model S support on openpilot 1.0, for the comma 4.
</p>

Install: `https://installer.comma.ai/brennancoslett/napalm-release`

Development builds: `https://installer.comma.ai/brennancoslett/napalm-dev`

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

</div>

---

## What is NAPalm?

NAPalm is a personal fork of [NotAutopilot](https://github.com/NotAutopilot/openpilot) (NAP), the openpilot fork that brings lane keeping and adaptive cruise to 2012–2014 pre-Autopilot Tesla Model S. It carries NAP's pre-AP stack onto [openpilot 1.0](https://github.com/commaai/openpilot) and adds:

- **comma 4 support** — the NAP settings and onroad UI on the comma 4's interface.
- **Stalk-spam cruise** — openpilot speed control with no pedal hardware, by driving the car's stock cruise through the cruise stalk.
- A set of pedal-mode, stalk and UI changes, listed below.

It is not an official NAP release. For NAP itself, see the [NAP Discord](https://discord.gg/notautopilot); for things specific to this fork, open an issue here.

> **Status:** early. The 1.0 port and stalk-spam cruise are being road-tested on one car (comma 4, pre-AP Model S with a Comma Pedal fitted). Expect rough edges; read the limitations below before driving.

## Branches

| Branch | Purpose |
|---|---|
| `napalm-release` | Road-tested releases. What the main installer link above installs. |
| `napalm-dev` | Current development. Newest changes, less tested. |

Branches mirror NAP's `nap-*` names. The car code lives in the [opendbc fork](https://github.com/brennancoslett/opendbc), on the branch of the same name, and is pulled in as the `opendbc_repo` submodule.

## Cruise modes

**Settings → NAP → cruise mode** picks how speed is controlled. It is changeable only while parked, and a change takes effect after a reboot: on the comma 4 you tap through the options, and a reboot is offered once when you leave the panel.

| Mode | What controls speed | Hardware |
|---|---|---|
| **stock CC** | The car's own cruise control. openpilot steers. | None |
| **stalk spam** | openpilot, by spoofing cruise-stalk presses to move the stock cruise set speed. | None |
| **pedal** | openpilot, directly, through a Comma Pedal interceptor. | Comma Pedal |

### Stalk spam (no-pedal ACC)

openpilot plans speed as usual, and the car's stock cruise is walked toward that plan one stalk press at a time, never above the set speed you chose.

- **Slowing is regen only.** Stock cruise has no friction brakes, and on its own it slows the car at most about 0.65 m/s². When openpilot needs more than that, it first drops the set speed by 5 mph and gives the car a moment to respond. If the car still isn't slowing enough, it cancels stock cruise, which lets the car coast on full regen, and shows **"Regen Limit Reached — Press Brake to Slow Down"** (the same prompt as pedal mode). **You are the brakes**, and it cannot stop for a stopped car.
- **Stock cruise needs about 18 mph.** Below that, it drops to lateral only.
- **Panda safety** allows only the cruise-stalk values that are valid, permits the speed presses only in this mode, and limits them to one every 300 ms.
- If stock cruise does not come up, or the car drops it, openpilot drops speed control too (keeping steering) and plays the cruise-disabled prompt, so the screen never shows speed control that nothing is running.
- **Trying it with a pedal fitted:** pick *stalk spam* and reboot. openpilot never asks the pedal for control in this mode, so the pedal times out and passes your foot straight through. No unplugging needed; pick *pedal* and reboot to go back.

### Stalk gestures

These apply in pedal and stalk-spam modes.

| Gesture | Effect |
|---|---|
| Pull once | Steering only |
| Pull twice (quickly) | Steering and speed, set to the current speed |
| Pull three times | Resume the last set speed |
| Pull four times | Set the map speed limit plus your offset |
| Push forward | Cancel everything |
| Stalk up / down | Raise / lower the set speed (1 or 5 mph) |

## What else differs from NAP

**openpilot 1.0 base**
- The new driving model and planner. The model chooses its own following gap, so **follow distance** now means: **1** (default) keeps the model's gap, about 2 s; **2–7** hold at least 2.0–3.0 s.
- The cruise stalk's distance dial changes the setting only when you actually turn it. Before, the start of a drive could reset it.
- **Dynamic Experimental Control** (Settings → NAP, on by default). The 1.0 model's own speed plan takes over only when it's needed: a stop or slowdown it predicts ahead, standing still, or a forward-collision warning. The rest of the time the cruise planner holds your set speed. Turn it off and the model is always part of the speed plan; it often slows early and holds below the set speed on open road.

**comma 4 UI**
- NAP settings panel, including the cruise-mode selector and a follow-distance button. The button saves the value it shows; before, it ran one tap behind, so it could show 1 while 2 was saved.
- The MCU's map speed limit shown as a sign in the top right; the confidence ball stops below it.
- The MAX box is pinned, and the driver-monitoring icon moved to make room.

**Pedal mode**
- Pedal tuning: commands bounded to the calibrated regen floor, overrides ending at the calibrated neutral, and the zero-torque point seeded from calibration.
- Speed planning stays inside the pre-AP regen envelope, and the brake prompt comes from the closing distance to the lead, not just the plan.
- A brisker launch when resuming from a stop.
- **Resume After Stop** (Settings → NAP, off by default). After you brake to a stop, releasing the brake resumes your last set speed, with no stalk pull needed.
- The brake prompt uses the car's current regen limit, read from CAN, so it comes earlier when regen is reduced (for example, with a cold battery).

**Stock cruise and stalk**
- Pre-AP `DI_state` field decode fixed.
- Driver gas override detected while stock cruise is engaged.
- The MAX box holds steady while a burst of stalk pulls resolves.
- The four-pull alert shows the set speed you actually get.

**Chimes**
- Green-light and lead-departure chimes, ported from [sunnypilot](https://github.com/sunnypilot/sunnypilot).

**Developer tools**
- `tools/nap/office_replay.py` replays a recorded drive into the onroad UI on the device, for bench testing with no car. Prepare frames on a PC with `tools/nap/office_prep.sh`.

## Known limitations

- Stalk-spam cruise is regen only, needs about 18 mph, and cannot stop the car; see above.
- The 1.0 driving model can cut toward the inside of tight right-hand turns and on-ramps. Be ready to take over there.
- Steering-only with your foot on the accelerator shows the grey "overriding" state in pedal and stalk-spam modes.
- Tested on the comma 4 only. The comma 3X settings UI is updated but untested.

## Credits

[NotAutopilot](https://github.com/NotAutopilot/openpilot), which this fork builds on, and its lineage: [Tinkla](https://tinkla.us/t/index) and [xnor-tech's openpilot](https://github.com/xnor-tech/openpilot). [sunnypilot](https://github.com/sunnypilot/sunnypilot) for the green-light and lead-departure chimes. [comma.ai](https://comma.ai) for openpilot and the comma 4.

## Safety and Testing

* openpilot observes [ISO26262](https://en.wikipedia.org/wiki/ISO_26262) guidelines, see [SAFETY.md](docs/SAFETY.md) for more details.
* openpilot has software-in-the-loop [tests](.github/workflows/tests.yaml) that run on every commit.
* The code enforcing the safety model is written in C, see [opendbc](https://github.com/commaai/opendbc#code-rigor) and [panda](https://github.com/commaai/panda#code-rigor) code rigor for more details.
* opendbc has software-in-the-loop [safety tests](https://github.com/commaai/opendbc/tree/master/opendbc/safety/tests) for every supported car.
* Internally, we have a hardware-in-the-loop [test suite](alfred.toml) that builds and tests openpilot on device.
* panda has additional hardware-in-the-loop [tests](https://github.com/commaai/panda/tree/master/tests/hitl).
* We run the latest openpilot in a testing closet containing 10 comma devices continuously replaying routes.

<details>
<summary>MIT Licensed</summary>

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**
</details>

<details>
<summary>User Data and comma Account</summary>

By default, openpilot uploads driving data to our servers. You can also access your data through [comma connect](https://connect.comma.ai/). We use your data to train better models and improve openpilot for everyone.

openpilot is open source software, and users can disable data collection if they wish.

openpilot logs the road-facing cameras, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera and microphone are only logged if you explicitly opt-in in settings.

By using openpilot, you agree to [our Privacy Policy](https://comma.ai/privacy). You understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.
</details>
