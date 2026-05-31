#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Clone upstream VINS-Fusion at the pinned commit and apply the no-ROS/imx95 patch.
set -eu
PINNED=be55a937a57436548ddfb1bd324bc1e9a9e828e0   # VINS-Fusion upstream HEAD used for these notes (2026-05-30)
HERE="$(cd "$(dirname "$0")" && pwd)"
DST="VINS-Fusion"
[ -d "$DST" ] && { echo "$DST exists; remove first"; exit 1; }
git clone https://github.com/HKUST-Aerial-Robotics/VINS-Fusion.git "$DST"
( cd "$DST" && git checkout -q "$PINNED" 2>/dev/null || echo "note: pinned commit not in shallow history; using current master" )
( cd "$DST" && patch -p1 < "$HERE/patches/vins-fusion-noros-imx95.patch" )
echo "Done. Build via the standalone/ CMake (points VINS at this dir). See phase0_vinsfusion_inventory.md."
