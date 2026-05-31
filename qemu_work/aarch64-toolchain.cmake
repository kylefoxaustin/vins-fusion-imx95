# SPDX-License-Identifier: GPL-3.0-or-later
# [vins-fusion-imx95] aarch64 cross toolchain — reuses candidate-1's Yocto sysroot (read-only),
# adds Eigen (arch-independent host headers) + the no-ROS shim. glibc-skew handled at link with
# -Wl,--allow-shlib-undefined (target glibc 2.41 > toolchain 2.35), per candidate-1 lessons.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER   aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
set(CMAKE_SYSROOT      /home/kyle/Documents/GitHub/orbslam3-imx95/qemu_work/sysroot)
set(CMAKE_FIND_ROOT_PATH /home/kyle/Documents/GitHub/orbslam3-imx95/qemu_work/sysroot)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
include_directories(SYSTEM /usr/include/eigen3 /home/kyle/Documents/GitHub/vins-fusion-imx95/noros_shim /home/kyle/Documents/GitHub/vins-fusion-imx95/qemu_work/xinc)
set(CMAKE_CXX_FLAGS_INIT "-mcpu=cortex-a55")
set(CMAKE_C_FLAGS_INIT   "-mcpu=cortex-a55")
set(CMAKE_EXE_LINKER_FLAGS_INIT    "-Wl,--allow-shlib-undefined")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-Wl,--allow-shlib-undefined")
