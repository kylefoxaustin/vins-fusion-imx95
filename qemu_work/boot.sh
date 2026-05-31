#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# [vins-fusion-imx95] non-modifying qemu-imx95 launch wrapper (reuses candidate-1 host artifacts +
# the existing v1.x qemu build, read-only). -m 8G; INITRD overridable. cpuidle.off=1 required.
set -u
REPO=~/Documents/GitHub/95emulator
ART=~/Documents/qemu-imx95-artifacts
QEMU="${QEMU:-$REPO/build/qemu-system-aarch64}"
SM_ELF="$HOME/Documents/nxp/sources/imx-sm/build/mx95evk/m33_image.elf"
KERNEL="$HOME/Documents/linux-imx95-build/arch/arm64/boot/Image"
DTB="$HOME/Documents/linux-imx95-build/arch/arm64/boot/dts/freescale/imx95-19x19-evk.dtb"
INITRD="${INITRD:-$ART/rootfs23/trim.cpio.gz}"
MEM="${MEM:-8G}"
CMDLINE="earlycon=lpuart32,mmio32,0x44380010 console=ttyLP0,115200 cpuidle.off=1 rdinit=/init"
exec "$QEMU" -M imx95-19x19-evk -m "$MEM" -display none \
  -kernel "$KERNEL" -dtb "$DTB" -initrd "$INITRD" -append "$CMDLINE" \
  -device loader,file="$SM_ELF",cpu-num=6 -serial mon:stdio -serial null "$@"
