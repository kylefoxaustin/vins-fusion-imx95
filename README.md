<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
# VINS-Fusion → NXP i.MX 95 (qemu-imx95)

**Maintainer:** @kylefoxaustin  ·  **License:** GPL-3.0-or-later (see LICENSE; patches/ retain their upstream GPLv3 headers)
A **no-ROS / headless** build of [VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion)
(HKUST stereo visual-**inertial** SLAM) — characterized on an x86 baseline and then **cross-compiled and
run end-to-end on an emulated NXP i.MX 95 (Cortex-A55)** under
[qemu-imx95](https://github.com/kylefoxaustin/qemu-imx95).

VINS-Fusion is a substantial real-world C++ stack (OpenCV + Eigen + **Ceres-Solver**, normally ROS/catkin-
coupled). This repo records getting it built **without ROS**, measured, and running on the i.MX 95 target
class. It is a companion to [orbslam3-imx95](https://github.com/kylefoxaustin/orbslam3-imx95) (a pure-visual
SLAM build, ORB-SLAM3) and reuses the same cross-build approach — confirming it generalizes to a heavier,
Ceres-dependent, ROS-coupled workload.

## Goals

1. **No-ROS standalone build.** VINS-Fusion has no stock non-ROS target; build the `vins_estimator`
   library directly (ROS logging shim + stubbed RViz visualization + a file-driven driver) — *without*
   installing ROS.
2. **Workload characterization** on x86: build cost, convergence on a standard dataset (EuRoC MH_01
   stereo+IMU), and runtime shape — CPU/memory-bound, cache behavior, threading, RSS, per-frame latency,
   and whether it's latency- or throughput-bound.
3. **Cross-compile + run on i.MX 95** (Cortex-A55) under qemu-imx95 — cross-build the missing deps
   (Ceres, OpenCV) and confirm the visual-inertial fusion converges on the target class.

## Result

VINS-Fusion builds no-ROS/headless and **runs + converges on EuRoC MH_01** on both x86 (full sequence,
78.5 m trajectory) and the emulated i.MX 95 A55 (240 Ceres optimizations, bounded).

| | x86 baseline (i9-14900K P-core) | qemu-imx95 A55 (TCG) |
|---|---|---|
| per-frame median | **15.5 ms** (55.9 fps) | 327 ms *(emulation, not silicon)* |
| convergence (MH_01) | full seq, path 78.5 m | 250-frame subset, 240 opts, bounded |
| RSS | **~114 MB bounded** (sliding window) | fits 8 GB guest |
| compute | IPC 1.77, LLC-miss ~9.5%, ~3.3 cores | same shape |

> The qemu-imx95 number is **TCG functional-emulation throughput, not i.MX 95 silicon performance**
> (~21× the x86 P-core, the same factor seen for ORB-SLAM3). It establishes *functional portability +
> convergence* on the A55 target class. The guest also exits cleanly via PSCI poweroff
> (`reboot: Power down`) on the SDHCI-fixed emulator.

## Repo layout

- [`phase0_vinsfusion_inventory.md`](phase0_vinsfusion_inventory.md) — full document-as-you-go build &
  characterization log (deps, the de-ROS investigation, every fix, runtime + perf-stat numbers, workload
  characterization, surprises). **Start here.**
- `noros_shim/` — minimal `ros/*` + `std_msgs/*` shim (logging macros, `ros::Time`, `ros::NodeHandle`)
  so the core builds without a ROS install.
- `standalone/` — non-catkin `CMakeLists.txt` + `vins_euroc.cpp` (file-driven EuRoC stereo-inertial driver).
- `patches/vins-fusion-noros-imx95.patch` — diff vs upstream VINS-Fusion (pinned `be55a93`): de-ROS
  visualization stub + the single-thread config + the OpenCV-4 `feature_tracker` fix.
- `harness/run_vins.sh` — x86 run harness (wall/RSS/per-thread CPU/perf-stat/solve-time stats).
- `qemu_work/` — `aarch64-toolchain.cmake`, `build_vins_initramfs.sh`, `boot.sh` (cross-build + initramfs
  + qemu launch wrapper).
- `results/` — captured run + perf logs.
- `setup_vins.sh` — clones upstream VINS-Fusion at the pinned commit and applies the patch.

Datasets, the cross sysroot, dep source/build trees, and vendored upstream are **not** committed (large
and reproducible). EuRoC MH_01 (stereo+IMU) is from the ETH Research Collection
(DOI 10.3929/ethz-b-000690084).

## Reproduce

**x86:** `sudo apt-get install -y libceres-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev
libboost-{filesystem,program-options,system}-dev` (+ OpenCV/Eigen), `./setup_vins.sh`, build
`standalone/`, run `harness/run_vins.sh`.

**qemu-imx95 A55:** cross-build Ceres (MINIGLOG/Eigen-only) + OpenCV 4.12 against the Yocto sysroot using
`qemu_work/aarch64-toolchain.cmake`, cross-build `standalone/`, then `qemu_work/build_vins_initramfs.sh`
and `MEM=8G INITRD=qemu_work/vins-initramfs.cpio.gz qemu_work/boot.sh`. Full step-by-step (incl. the
glibc-skew `--allow-shlib-undefined` fix and the busybox-poweroff note) is in the inventory doc.
