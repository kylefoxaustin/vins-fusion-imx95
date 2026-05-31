#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# [vins-fusion-imx95] Assemble an initramfs that runs the no-ROS VINS-Fusion stereo-inertial
# driver headless in qemu-imx95. Mirrors the candidate-1 (ORB-SLAM3) pattern: extend the booting
# Yocto glibc trim with the cross-built binary + lib dependency-closure + EuRoC stereo+IMU subset +
# config; custom /init runs it, prints stats, powers off. Non-modifying (all under this dir).
set -eu
QW=~/Documents/GitHub/vins-fusion-imx95/qemu_work
XB="$QW/vins-cross-build"                 # cross build dir (vins_euroc)
DEPS="$QW/deps-install"                    # cross ceres + opencv
ART=~/Documents/qemu-imx95-artifacts       # shared qemu-imx95 rootfs artifacts (candidate-1 host setup)
FULL="$ART/rootfs23/full"
TRIM_CPIO="$ART/rootfs23/trim.cpio.gz"
CFGDIR=~/Documents/GitHub/vins-fusion-imx95/upstream/VINS-Fusion/config/euroc
MAV0=~/Documents/GitHub/orbslam3-imx95/datasets/MH_01/mav0
BUILD="$QW/initramfs_build"
NFRAMES="${NFRAMES:-250}"
OBJ=aarch64-linux-gnu-objdump

rm -rf "$BUILD"; mkdir -p "$BUILD"
echo "[1] unpack trim base"; ( cd "$BUILD" && zcat "$TRIM_CPIO" | cpio -idm 2>/dev/null )
mkdir -p "$BUILD/opt/vins/bin" "$BUILD/opt/vins/lib" "$BUILD/opt/vins/data" "$BUILD/opt/vins/config"

echo "[2] binary + cross libs (ceres + opencv)"
cp "$XB/vins_euroc" "$BUILD/opt/vins/bin/"
cp -a "$DEPS/lib/"libceres.so*      "$BUILD/opt/vins/lib/" 2>/dev/null || true
cp -a "$DEPS/lib/"libopencv_*.so*   "$BUILD/opt/vins/lib/" 2>/dev/null || true

echo "[3] dependency-closure: pull missing NEEDED from full rootfs into /usr/lib"
have(){ find "$BUILD/usr/lib" "$BUILD/lib" "$BUILD/opt/vins/lib" -name "$1" 2>/dev/null | grep -q .; }
findfull(){ find "$FULL" -name "$1" 2>/dev/null | head -1; }
queue=$(for f in "$BUILD/opt/vins/bin/vins_euroc" "$BUILD/opt/vins/lib/"*.so*; do $OBJ -p "$f" 2>/dev/null | awk '/NEEDED/{print $2}'; done | sort -u)
processed=""
while [ -n "$queue" ]; do
  next=""
  for so in $queue; do
    case " $processed " in *" $so "*) continue;; esac
    processed="$processed $so"
    if have "$so"; then continue; fi
    src=$(findfull "$so")
    if [ -n "$src" ]; then cp -aL "$src" "$BUILD/usr/lib/" && echo "    + $so"; next="$next $($OBJ -p "$src" 2>/dev/null | awk '/NEEDED/{print $2}')";
    else echo "    ! MISSING: $so"; fi
  done
  queue=$(echo "$next" | tr ' ' '\n' | sort -u)
done

echo "[4] config (single-thread) + cam calibs + EuRoC stereo+IMU subset ($NFRAMES frames)"
cp "$CFGDIR/euroc_stereo_imu_config_st.yaml" "$BUILD/opt/vins/config/"
cp "$CFGDIR/cam0_mei.yaml" "$CFGDIR/cam1_mei.yaml" "$BUILD/opt/vins/config/"
mkdir -p "$BUILD/opt/vins/data/mav0/cam0/data" "$BUILD/opt/vins/data/mav0/cam1/data" "$BUILD/opt/vins/data/mav0/imu0"
cp "$MAV0/imu0/data.csv" "$BUILD/opt/vins/data/mav0/imu0/"
for cam in cam0 cam1; do
  ls "$MAV0/$cam/data" | head -$NFRAMES | while read f; do cp "$MAV0/$cam/data/$f" "$BUILD/opt/vins/data/mav0/$cam/data/"; done
done

echo "[5] custom /init"
cat > "$BUILD/init" <<'INIT'
#!/bin/bash
export PATH=/usr/bin:/usr/sbin TERM=linux
export LD_LIBRARY_PATH=/opt/vins/lib:/usr/lib
mount -t proc proc /proc; mount -t sysfs sysfs /sys
mount -t devtmpfs dev /dev 2>/dev/null; mount -t tmpfs tmpfs /tmp
echo "=== VINS-Fusion (stereo-inertial, no-ROS) headless on imx95 (A55, TCG) ==="
echo "cores: $(grep -c ^processor /proc/cpuinfo)"; free -h | awk '/Mem/{print "RAM: "$2" total, "$7" avail"}'
C=/opt/vins/config; D=/opt/vins/data/mav0
echo "frames: $(ls $D/cam0/data/*.png 2>/dev/null | wc -l) stereo pairs; imu: $(wc -l < $D/imu0/data.csv) lines"
echo "--- ldd vins_euroc ---"; LD_TRACE_LOADED_OBJECTS=1 /opt/vins/bin/vins_euroc 2>&1 | grep -iE "not found" && echo "  (missing libs!)" || echo "  all libs resolved"
echo "=== RUN ==="; cd /tmp
T0=$(cut -d' ' -f1 /proc/uptime)
/opt/vins/bin/vins_euroc $C/euroc_stereo_imu_config_st.yaml $D 0 2>&1
RC=$?
T1=$(cut -d' ' -f1 /proc/uptime)
echo "=== vins_euroc exit=$RC  wall=$(awk "BEGIN{print $T1-$T0}")s ==="
echo "=== DONE — powering off ==="
# The Yocto rootfs's /sbin/poweroff is systemd-flavored and no-ops without an init manager.
# Use busybox's direct reboot() syscall + a sysrq fallback — both hit the kernel poweroff path
# (device_shutdown → PSCI SYSTEM_OFF), which exits QEMU cleanly on the SDHCI-fixed emulator.
echo 1 > /proc/sys/kernel/sysrq 2>/dev/null
busybox poweroff -f 2>/dev/null || /bin/busybox poweroff -f 2>/dev/null
sleep 1
echo o > /proc/sysrq-trigger 2>/dev/null
sleep 8; exec bash
INIT
chmod +x "$BUILD/init"

echo "[6] repack"; OUT="$QW/vins-initramfs.cpio.gz"
( cd "$BUILD" && find . | cpio -o -H newc 2>/dev/null | gzip -1 > "$OUT" )
echo "[done] $OUT ($(du -h "$OUT" | cut -f1))"
