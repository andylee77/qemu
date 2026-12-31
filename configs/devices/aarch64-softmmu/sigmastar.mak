# The SigmaStar Infinity6C machines (ssc377d and its siblings) alone:
#
#   configure --with-devices-aarch64=sigmastar
#
# Every ARM board is selected by default when TCG is enabled; this keeps
# each one out but CONFIG_SIGMASTAR_I6C, and with them the devices only
# they select (the PCI, virtio and I2C device groups among them). A cold
# build of qemu-system-aarch64 then compiles about two thirds of the
# objects, and the binary is a little over half the size. A board added
# to hw/arm/Kconfig later needs its line here. The nitro machine comes
# with its accelerator instead, on an aarch64 Linux host only.
#
# Copyright (c) 2026 andylee77 <andylee77@users.noreply.github.com>
#
# SPDX-License-Identifier: GPL-2.0-or-later

CONFIG_ALLWINNER_H3=n
CONFIG_ALLWINNER_R40=n
CONFIG_ARM_VIRT=n
CONFIG_ASPEED_SOC=n
CONFIG_AXIADO_EVK=n
CONFIG_B_L475E_IOT01A=n
CONFIG_COLLIE=n
CONFIG_CUBIEBOARD=n
CONFIG_DIGIC=n
CONFIG_EMCRAFT_SF2=n
CONFIG_EXYNOS4=n
CONFIG_FSL_IMX25=n
CONFIG_FSL_IMX31=n
CONFIG_FSL_IMX6UL=n
CONFIG_FSL_IMX7=n
CONFIG_FSL_IMX8MM_EVK=n
CONFIG_FSL_IMX8MP_EVK=n
CONFIG_INTEGRATOR=n
CONFIG_MAX78000FTHR=n
CONFIG_MICROBIT=n
CONFIG_MPS2=n
CONFIG_MPS3R=n
CONFIG_MUSCA=n
CONFIG_NETDUINO2=n
CONFIG_NETDUINOPLUS2=n
CONFIG_NITRO_MACHINE=n
CONFIG_NPCM7XX=n
CONFIG_NPCM8XX=n
CONFIG_OLIMEX_STM32_H405=n
CONFIG_RASPI=n
CONFIG_REALVIEW=n
CONFIG_SABRELITE=n
CONFIG_SBSA_REF=n
CONFIG_STELLARIS=n
CONFIG_STM32VLDISCOVERY=n
CONFIG_SX1=n
CONFIG_VERSATILE=n
CONFIG_VEXPRESS=n
CONFIG_VMAPPLE=n
CONFIG_XLNX_VERSAL=n
CONFIG_XLNX_ZYNQMP_ARM=n
CONFIG_ZYNQ=n

CONFIG_SIGMASTAR_I6C=y

# target/arm/tcg/meson.build builds the GICv5 CPU interface into every
# TCG binary, which then needs the GICv5 itself to link
CONFIG_ARM_GICV5=y

# accel/nitro, in a default build on an aarch64 Linux host, calls the
# vsock bus, which only the nitro machine selects
CONFIG_NITRO_VSOCK_BUS=y
