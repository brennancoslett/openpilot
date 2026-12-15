#!/usr/bin/env bash
# Decode a route's qcamera video on this PC and copy the frames to the device,
# for office_replay.py's road view (the device has no video decoder).
#
#   office_prep.sh 00000154--7f6e1737c3 1 2      # route, then segment numbers
#
# Needs ffmpeg, and ssh access to the device as "comma" (override with DEVICE=).
set -euo pipefail

DEVICE="${DEVICE:-comma}"
ROUTE="$1"; shift
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

for SEG in "$@"; do
  NAME="$ROUTE--$SEG"
  echo "== $NAME"
  scp -q "$DEVICE:/data/media/0/realdata/$NAME/qcamera.ts" "$WORK/$NAME.ts"
  mkdir -p "$WORK/$NAME"
  # frame N of the file becomes 0000N.jpg: office_replay maps logged frameIds to these indices
  ffmpeg -v error -i "$WORK/$NAME.ts" -start_number 0 -q:v 4 "$WORK/$NAME/%05d.jpg"
  echo "   $(ls "$WORK/$NAME" | wc -l) frames, $(du -sh "$WORK/$NAME" | cut -f1)"
  ssh "$DEVICE" "mkdir -p /data/nap_office/$NAME"
  tar -C "$WORK/$NAME" -cf - . | ssh "$DEVICE" "tar -C /data/nap_office/$NAME -xf - && sync"
done
