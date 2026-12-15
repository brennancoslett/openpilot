#!/usr/bin/env python3
"""Bench-test the onroad UI on the device by replaying one of its own drives.

openpilot is stopped, the UI is started on its own, and the logged messages of a
route on /data/media are published in real time, so the screen behaves as it did
on the road: engagement, alerts, speeds, the model path and the radar HUD. Touch
works as usual. Nothing talks to the car: pandad and controls are not running.

The road camera comes from JPEGs that office_prep.sh decodes from the route's
qcamera.ts on a PC (the device has no video decoder). Without them the road
view is a flat gray frame.

  cd /data/openpilot && python -m openpilot.tools.nap.office_replay 00000154--7f6e1737c3 --segments 1-2

Ctrl-C stops the replay and the UI. Reboot to bring openpilot back.
"""
import argparse
import glob
import io
import os
import signal
import subprocess
import sys
import time

import numpy as np

from msgq.visionipc import VisionIpcServer
from openpilot.cereal import messaging
from openpilot.cereal.services import SERVICE_LIST
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.tools.lib.logreader import LogReader

REALDATA = "/data/media/0/realdata"
FRAMES_ROOT = "/data/nap_office"
# Not replayed: the UI publishes these itself, or they are bulky and nothing on screen reads them.
SKIP = {"initData", "sentinel", "logMessage", "errorLogMessage", "procLog", "uiDebug", "userBookmark", "bookmarkButton",
        "ubloxRaw", "thumbnail", "qRoadEncodeIdx", "qNarrowRoadEncodeIdx", "narrowRoadEncodeIdx", "wideRoadEncodeIdx",
        "cabinEncodeIdx", "sendcan", "operatingSystemLog"}
GRAY_W, GRAY_H = 526, 330


def parse_segments(spec: str) -> list[int]:
  out: list[int] = []
  for part in spec.split(","):
    lo, _, hi = part.partition("-")
    out.extend(range(int(lo), int(hi or lo) + 1))
  return out


def stop_openpilot() -> None:
  if subprocess.run(["pgrep", "-f", "^python3 ./manager.py"], capture_output=True).returncode != 0:
    return
  print("stopping openpilot")
  subprocess.run(["pkill", "-TERM", "-f", "^python3 ./manager.py"])
  for _ in range(100):
    if subprocess.run(["pgrep", "-f", "^python3 ./manager.py"], capture_output=True).returncode != 0:
      return
    time.sleep(0.1)
  sys.exit("openpilot did not stop")


def nv12_from_jpeg(data: bytes) -> tuple[bytes, int, int]:
  from PIL import Image
  img = Image.open(io.BytesIO(data)).convert("YCbCr")
  w, h = img.width & ~1, img.height & ~1
  ycc = np.asarray(img, dtype=np.uint8)[:h, :w]
  uv = ycc[::2, ::2, 1:].reshape(-1)  # interleaved Cb Cr at quarter resolution
  return ycc[:, :, 0].tobytes() + uv.tobytes(), w, h


class Segment:
  def __init__(self, route: str, seg: int):
    path = f"{REALDATA}/{route}--{seg}/rlog.zst"
    print(f"loading {path}")
    self.msgs = [(m.logMonoTime, m.which(), m.as_builder().to_bytes()) for m in LogReader(path) if m.which() not in SKIP]
    self.msgs.sort(key=lambda x: x[0])
    # road camera frameId -> index into the qcamera file, from the log
    self.qcam_index = {m.qNarrowRoadEncodeIdx.frameId: m.qNarrowRoadEncodeIdx.segmentId
                       for m in LogReader(path) if m.which() == "qNarrowRoadEncodeIdx"}
    self.frames = sorted(glob.glob(f"{FRAMES_ROOT}/{route}--{seg}/*.jpg"))
    if not self.frames:
      print(f"  no frames in {FRAMES_ROOT}/{route}--{seg}: the road view will be gray")

  def frame_for(self, frame_id: int) -> bytes | None:
    idx = self.qcam_index.get(frame_id)
    if idx is None or idx >= len(self.frames):
      return None
    with open(self.frames[idx], "rb") as f:
      return f.read()


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("route", help="route name on the device, e.g. 00000154--7f6e1737c3")
  parser.add_argument("--segments", default="0", help="segments to play, e.g. 1-2 or 0,3 (default 0)")
  parser.add_argument("--once", action="store_true", help="play once instead of looping")
  args = parser.parse_args()
  sys.stdout.reconfigure(line_buffering=True)

  segments = [Segment(args.route, s) for s in parse_segments(args.segments)]
  services = sorted({w for s in segments for _, w, _ in s.msgs} & set(SERVICE_LIST))

  stop_openpilot()
  env = dict(os.environ, PYTHONPATH="/data/openpilot")
  ui = subprocess.Popen([sys.executable, "-m", "openpilot.selfdrive.ui.ui"], cwd="/data/openpilot", env=env)

  pm = messaging.PubMaster(services)
  vipc = VisionIpcServer("camerad")
  gray = np.full(GRAY_W * GRAY_H * 3 // 2, 96, dtype=np.uint8).tobytes()
  first = segments[0].frames[0] if segments[0].frames else None
  w, h = (nv12_from_jpeg(open(first, "rb").read())[1:] if first else (GRAY_W, GRAY_H))
  if (w, h) != (GRAY_W, GRAY_H):
    gray = np.full(w * h * 3 // 2, 96, dtype=np.uint8).tobytes()
  for stream in (VisionStreamType.VISION_STREAM_NARROW_ROAD, VisionStreamType.VISION_STREAM_WIDE_ROAD):
    vipc.create_buffers(stream, 4, w, h)
  vipc.start_listener()

  stop = False

  def _stop(*_):
    nonlocal stop
    stop = True
  signal.signal(signal.SIGINT, _stop)
  signal.signal(signal.SIGTERM, _stop)

  print(f"replaying {len(segments)} segment(s), {len(services)} services. Ctrl-C to stop.")
  try:
    while not stop:
      for seg in segments:
        t0_log, t0 = seg.msgs[0][0], time.monotonic()
        for log_t, which, data in seg.msgs:
          if stop or ui.poll() is not None:
            break
          delay = (log_t - t0_log) / 1e9 - (time.monotonic() - t0)
          if delay > 0:
            time.sleep(delay)
          pm.send(which, data)
          if which in ("narrowRoadCameraState", "wideRoadCameraState"):
            evt = messaging.log_from_bytes(data)
            cam = getattr(evt, which)
            jpg = seg.frame_for(cam.frameId) if which == "narrowRoadCameraState" else None
            yuv = nv12_from_jpeg(jpg)[0] if jpg else gray
            stream = VisionStreamType.VISION_STREAM_NARROW_ROAD if which == "narrowRoadCameraState" \
              else VisionStreamType.VISION_STREAM_WIDE_ROAD
            if len(yuv) == len(gray):
              vipc.send(stream, yuv, cam.frameId, cam.timestampSof, cam.timestampEof)
        if stop or ui.poll() is not None:
          break
      if args.once:
        break
  finally:
    if ui.poll() is None:
      ui.terminate()
      try:
        ui.wait(5)
      except subprocess.TimeoutExpired:
        ui.kill()
    print(f"ui exited with {ui.returncode}. Reboot to bring openpilot back: sync && sudo reboot")


if __name__ == "__main__":
  main()
