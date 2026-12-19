system_ss.add(when: 'CONFIG_APPLESMC', if_true: files('applesmc.c'))

system_ss.add(when: 'CONFIG_EDU', if_true: files('edu.c'))
system_ss.add(when: 'CONFIG_FW_CFG_DMA', if_true: files('vmcoreinfo.c'))
system_ss.add(when: 'CONFIG_ISA_DEBUG', if_true: files('debugexit.c'))
system_ss.add(when: 'CONFIG_ISA_TESTDEV', if_true: files('pc-testdev.c'))
system_ss.add(when: 'CONFIG_PCI_TESTDEV', if_true: files('pci-testdev.c'))
system_ss.add(when: 'CONFIG_IOMMU_TESTDEV', if_true: files('iommu-testdev.c'))
system_ss.add(when: 'CONFIG_UNIMP', if_true: files('unimp.c'))
system_ss.add(when: 'CONFIG_ATBM_HERA', if_true: files('atbm-hera-smu.c', 'atbm-hera-hif.c', 'atbm-hera-link.c', 'atbm-hera-wifi-stub.c', 'atbm-hera-crypto.c'))
system_ss.add(when: 'CONFIG_EMPTY_SLOT', if_true: files('empty_slot.c'))
system_ss.add(when: 'CONFIG_LED', if_true: files('led.c'))
system_ss.add(when: 'CONFIG_PVPANIC_COMMON', if_true: files('pvpanic.c'))

# ARM devices
system_ss.add(when: 'CONFIG_PL310', if_true: files('arm_l2x0.c'))
system_ss.add(when: 'CONFIG_INTEGRATOR_DEBUG', if_true: files('arm_integrator_debug.c'))
system_ss.add(when: 'CONFIG_A9SCU', if_true: files('a9scu.c'))
system_ss.add(when: 'CONFIG_ARM11SCU', if_true: files('arm11scu.c'))

system_ss.add(when: 'CONFIG_ARM_V7M', if_true: files('armv7m_ras.c'))

# Mac devices
system_ss.add(when: 'CONFIG_MOS6522', if_true: files('mos6522.c'))
stub_ss.add(files('mos6522-stub.c'))
system_ss.add(when: 'CONFIG_DJMEMC', if_true: files('djmemc.c'))
system_ss.add(when: 'CONFIG_IOSB', if_true: files('iosb.c'))

# virt devices
system_ss.add(when: 'CONFIG_VIRT_CTRL', if_true: files('virt_ctrl.c'))

# RISC-V devices
system_ss.add(when: 'CONFIG_K230', if_true: files('k230_ddr.c'))
system_ss.add(when: 'CONFIG_MCHP_PFSOC_DMC', if_true: files('mchp_pfsoc_dmc.c'))
system_ss.add(when: 'CONFIG_MCHP_PFSOC_IOSCB', if_true: files('mchp_pfsoc_ioscb.c'))
system_ss.add(when: 'CONFIG_MCHP_PFSOC_SYSREG', if_true: files('mchp_pfsoc_sysreg.c'))
system_ss.add(when: 'CONFIG_SIFIVE_TEST', if_true: files('sifive_test.c'))
system_ss.add(when: 'CONFIG_SIFIVE_E_PRCI', if_true: files('sifive_e_prci.c'))
system_ss.add(when: 'CONFIG_SIFIVE_E_AON', if_true: files('sifive_e_aon.c'))
system_ss.add(when: 'CONFIG_SIFIVE_U_OTP', if_true: files('sifive_u_otp.c'))
system_ss.add(when: 'CONFIG_SIFIVE_U_PRCI', if_true: files('sifive_u_prci.c'))
system_ss.add(when: 'CONFIG_K230_DECOMP_GZIP', if_true: files('k230_decomp_gzip.c'))
system_ss.add(when: 'CONFIG_SOPHGO_CV1800B_CLK', if_true: files('cv1800b_clk.c'))
system_ss.add(when: 'CONFIG_TENSTORRENT', if_true: files('tt_atlantis_prcm.c'))

subdir('macio')

# ivshmem devices
system_ss.add(when: 'CONFIG_IVSHMEM_DEVICE', if_true: files('ivshmem-pci.c'))
system_ss.add(when: 'CONFIG_IVSHMEM_FLAT_DEVICE', if_true: files('ivshmem-flat.c'))

system_ss.add(when: 'CONFIG_ALLWINNER_SRAMC', if_true: files('allwinner-sramc.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_A10_CCM', if_true: files('allwinner-a10-ccm.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_A10_DRAMC', if_true: files('allwinner-a10-dramc.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_H3', if_true: files('allwinner-h3-ccu.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_H3', if_true: files('allwinner-cpucfg.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_H3', if_true: files('allwinner-h3-dramc.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_H3', if_true: files('allwinner-h3-sysctrl.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_H3', if_true: files('allwinner-sid.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_R40', if_true: files('allwinner-r40-ccu.c'))
system_ss.add(when: 'CONFIG_ALLWINNER_R40', if_true: files('allwinner-r40-dramc.c'))
system_ss.add(when: 'CONFIG_AXP2XX_PMU', if_true: files('axp2xx.c'))
system_ss.add(when: 'CONFIG_REALVIEW', if_true: files('arm_sysctl.c'))
system_ss.add(when: 'CONFIG_ECCMEMCTL', if_true: files('eccmemctl.c'))
system_ss.add(when: 'CONFIG_EXYNOS4', if_true: files('exynos4210_pmu.c', 'exynos4210_clk.c', 'exynos4210_rng.c'))
system_ss.add(when: 'CONFIG_FSL_IMX25_CCM', if_true: files('imx25_ccm.c'))
system_ss.add(when: 'CONFIG_FSL_IMX31_CCM', if_true: files('imx31_ccm.c'))
system_ss.add(when: 'CONFIG_FSL_IMX6_CCM', if_true: files('imx6_ccm.c'))
system_ss.add(when: 'CONFIG_FSL_IMX6_SRC', if_true: files('imx6_src.c'))
system_ss.add(when: 'CONFIG_FSL_IMX6UL_CCM', if_true: files('imx6ul_ccm.c'))
system_ss.add(when: 'CONFIG_FSL_IMX7_CCM', if_true: files('imx7_ccm.c'))
system_ss.add(when: 'CONFIG_FSL_IMX7_GPR', if_true: files('imx7_gpr.c'))
system_ss.add(when: 'CONFIG_FSL_IMX7_SNVS', if_true: files('imx7_snvs.c'))
system_ss.add(when: 'CONFIG_FSL_IMX7_SRC', if_true: files('imx7_src.c'))
system_ss.add(when: 'CONFIG_FSL_IMX8MP_ANALOG', if_true: files('imx8mp_analog.c'))
system_ss.add(when: 'CONFIG_FSL_IMX8MP_CCM', if_true: files('imx8mp_ccm.c'))
system_ss.add(when: 'CONFIG_IMX_CCM', if_true: files('imx_ccm.c'))
system_ss.add(when: 'CONFIG_IMX_RNG', if_true: files('imx_rngc.c'))
system_ss.add(when: 'CONFIG_MAX78000_AES', if_true: files('max78000_aes.c'))
system_ss.add(when: 'CONFIG_MAX78000_GCR', if_true: files('max78000_gcr.c'))
system_ss.add(when: 'CONFIG_MAX78000_ICC', if_true: files('max78000_icc.c'))
system_ss.add(when: 'CONFIG_MAX78000_TRNG', if_true: files('max78000_trng.c'))
system_ss.add(when: 'CONFIG_NPCM7XX', if_true: files(
  'npcm_clk.c',
  'npcm_gcr.c',
  'npcm7xx_mft.c',
  'npcm7xx_pwm.c',
  'npcm7xx_rng.c',
))
system_ss.add(when: 'CONFIG_OMAP', if_true: files(
  'omap_clk.c',
))
system_ss.add(when: 'CONFIG_RASPI', if_true: files(
  'bcm2835_mbox.c',
  'bcm2835_mphi.c',
  'bcm2835_property.c',
  'bcm2835_rng.c',
  'bcm2835_thermal.c',
  'bcm2835_cprman.c',
  'bcm2835_powermgt.c',
  'bcm2838_rng200.c',
  'bcm2838_thermal.c',
))
system_ss.add(when: 'CONFIG_SLAVIO', if_true: files('slavio_misc.c'))
system_ss.add(when: 'CONFIG_ZYNQ', if_true: files('zynq_slcr.c'))
system_ss.add(when: 'CONFIG_XLNX_ZYNQ_DDRC', if_true: files('xlnx-zynq-ddrc.c'))
system_ss.add(when: 'CONFIG_XLNX_ZYNQMP_ARM', if_true: files('xlnx-zynqmp-crf.c'))
system_ss.add(when: 'CONFIG_XLNX_ZYNQMP_ARM', if_true: files('xlnx-zynqmp-apu-ctrl.c'))
system_ss.add(when: 'CONFIG_XLNX_VERSAL', if_true: files(
  'xlnx-versal-crl.c',
  'xlnx-versal-xramc.c',
  'xlnx-versal-pmc-iou-slcr.c',
  'xlnx-versal-cfu.c',
  'xlnx-cfi-if.c',
  'xlnx-versal-cframe-reg.c',
))
system_ss.add(when: 'CONFIG_XLNX_VERSAL_TRNG', if_true: files(
  'xlnx-versal-trng.c',
))
system_ss.add(when: 'CONFIG_STM32_RCC', if_true: files('stm32_rcc.c'))
system_ss.add(when: 'CONFIG_STM32F2XX_SYSCFG', if_true: files('stm32f2xx_syscfg.c'))
system_ss.add(when: 'CONFIG_STM32F4XX_SYSCFG', if_true: files('stm32f4xx_syscfg.c'))
system_ss.add(when: 'CONFIG_STM32F4XX_EXTI', if_true: files('stm32f4xx_exti.c'))
system_ss.add(when: 'CONFIG_STM32L4X5_EXTI', if_true: files('stm32l4x5_exti.c'))
system_ss.add(when: 'CONFIG_STM32L4X5_SYSCFG', if_true: files('stm32l4x5_syscfg.c'))
system_ss.add(when: 'CONFIG_STM32L4X5_RCC', if_true: files('stm32l4x5_rcc.c'))
system_ss.add(when: 'CONFIG_MPS2_FPGAIO', if_true: files('mps2-fpgaio.c'))
system_ss.add(when: 'CONFIG_MPS2_SCC', if_true: files('mps2-scc.c'))

system_ss.add(when: 'CONFIG_TZ_MPC', if_true: files('tz-mpc.c'))
system_ss.add(when: 'CONFIG_TZ_MSC', if_true: files('tz-msc.c'))
system_ss.add(when: 'CONFIG_TZ_PPC', if_true: files('tz-ppc.c'))
system_ss.add(when: 'CONFIG_IOTKIT_SECCTL', if_true: files('iotkit-secctl.c'))
system_ss.add(when: 'CONFIG_IOTKIT_SYSCTL', if_true: files('iotkit-sysctl.c'))
system_ss.add(when: 'CONFIG_IOTKIT_SYSINFO', if_true: files('iotkit-sysinfo.c'))
system_ss.add(when: 'CONFIG_ARMSSE_CPU_PWRCTRL', if_true: files('armsse-cpu-pwrctrl.c'))
system_ss.add(when: 'CONFIG_ARMSSE_CPUID', if_true: files('armsse-cpuid.c'))
system_ss.add(when: 'CONFIG_ARMSSE_MHU', if_true: files('armsse-mhu.c'))

system_ss.add(when: 'CONFIG_PVPANIC_ISA', if_true: files('pvpanic-isa.c'))
system_ss.add(when: 'CONFIG_PVPANIC_PCI', if_true: files('pvpanic-pci.c'))
system_ss.add(when: 'CONFIG_PVPANIC_MMIO', if_true: files('pvpanic-mmio.c'))
system_ss.add(when: 'CONFIG_AUX', if_true: files('auxbus.c'))
system_ss.add(when: 'CONFIG_ASPEED_SOC', if_true: files(
  'aspeed_acry.c',
  'aspeed_hace.c',
  'aspeed_lpc.c',
  'aspeed_ltpi.c',
  'aspeed_pwm.c',
  'aspeed_scu.c',
  'aspeed_sbc.c',
  'aspeed_sdmc.c',
  'aspeed_xdma.c',
  'aspeed_peci.c',
  'aspeed_sli.c'))

system_ss.add(when: 'CONFIG_MSF2', if_true: files('msf2-sysreg.c'))
system_ss.add(when: 'CONFIG_NRF51_SOC', if_true: files('nrf51_rng.c'))

system_ss.add(when: 'CONFIG_GRLIB', if_true: files('grlib_ahb_apb_pnp.c'))

system_ss.add(when: 'CONFIG_I2C_ECHO', if_true: files('i2c-echo.c'))

system_ss.add(when: 'CONFIG_AVR_POWER', if_true: files('avr_power.c'))

system_ss.add(when: 'CONFIG_MAC_VIA', if_true: files('mac_via.c'))

specific_ss.add(when: 'CONFIG_MIPS_CPS', if_true: files('mips_cmgcr.c', 'mips_cpc.c'))
specific_ss.add(when: 'CONFIG_MIPS_ITU', if_true: files('mips_itu.c'))

specific_ss.add(when: 'CONFIG_RISCV_MIPS_CMGCR', if_true: files('riscv_cmgcr.c'))
specific_ss.add(when: 'CONFIG_RISCV_MIPS_CPC', if_true: files('riscv_cpc.c'))
if igvm.found()
   system_ss.add(when: 'CONFIG_FW_CFG_DMA', if_true: files('vmlaunchupdate.c'))
endif

system_ss.add(when: 'CONFIG_SBSA_REF', if_true: files('sbsa_ec.c'))

# Ingenic devices
system_ss.add(when: 'CONFIG_SSTAR_RIU', if_true: files('sstar-riu.c'))
system_ss.add(when: 'CONFIG_SSTAR_FSP', if_true: files('sstar-fsp.c'))
system_ss.add(when: 'CONFIG_SSTAR_MIU_MMU', if_true: files('sstar-miu-mmu.c'))
system_ss.add(when: 'CONFIG_SSTAR_CMDQ', if_true: files('sstar-cmdq.c'))
system_ss.add(when: 'CONFIG_SSTAR_VIF', if_true: files('sstar-vif.c'))
system_ss.add(when: 'CONFIG_SSTAR_ISP', if_true: files('sstar-isp.c'))
system_ss.add(when: 'CONFIG_SSTAR_SCL', if_true: files('sstar-scl.c'))
system_ss.add(when: 'CONFIG_SSTAR_VPU', if_true: files('sstar-vpu.c'))
system_ss.add(when: 'CONFIG_SSTAR_JPE', if_true: files('sstar-jpe.c'))
system_ss.add(when: 'CONFIG_SSTAR_IPU', if_true: files('sstar-ipu.c'))
if config_all_devices.has_key('CONFIG_SSTAR_AESDMA')
  # the RSA engine's modular exponentiation
  sstar_gmp_dep = dependency('gmp', required: false)
  if not sstar_gmp_dep.found()
    error('the SigmaStar crypto engine model needs GMP ' +
          '(libgmp-dev, gmp-devel, mingw64-gmp or Homebrew gmp)')
  endif
  system_ss.add(when: 'CONFIG_SSTAR_AESDMA',
                if_true: [files('sstar-aesdma.c'), sstar_gmp_dep])
endif
system_ss.add(when: 'CONFIG_INGENIC_A1_CPM', if_true: files('ingenic-a1-cpm.c'))
system_ss.add(when: 'CONFIG_INGENIC_A1_RTC', if_true: files('ingenic-a1-rtc.c'))
system_ss.add(when: 'CONFIG_INGENIC_A1_VDAC', if_true: files('ingenic-a1-vdac.c'))
system_ss.add(when: 'CONFIG_INGENIC_CGU', if_true: files('ingenic-cgu.c'))
system_ss.add(when: 'CONFIG_INGENIC_T40_CPM', if_true: files('ingenic-t40-cpm.c'))
system_ss.add(when: 'CONFIG_INGENIC_T31_CPM', if_true: files('ingenic-t31-cpm.c'))
system_ss.add(when: 'CONFIG_INGENIC_ISP', if_true: files('ingenic-isp.c', 'ingenic-isp-hldc.c', 'ingenic-isp-ldc.c', 'ingenic-bus-hang.c', 'ingenic-t20-isp.c', 'ingenic-frame-tap.c', 'ingenic-t30-ncu.c', 'ingenic-mipi-csi.c'))
system_ss.add(when: 'CONFIG_INGENIC_HOLD', if_true: files('ingenic-hold.c'))
system_ss.add(when: 'CONFIG_INGENIC_AVPU_H264', if_true: files('ingenic-avpu-h264.c'))
system_ss.add(when: 'CONFIG_INGENIC_AVPU_HEVC', if_true: files('ingenic-avpu-hevc.c'))
system_ss.add(when: 'CONFIG_INGENIC_AVPU_JPEG', if_true: files('ingenic-avpu-jpeg.c'))
system_ss.add(when: 'CONFIG_INGENIC_AVPU', if_true: files('ingenic-avpu.c', 'ingenic-enc-capture.c', 'ingenic-enc-tap.c'))
system_ss.add(when: 'CONFIG_INGENIC_HELIX', if_true: files('ingenic-helix.c'))
system_ss.add(when: 'CONFIG_INGENIC_RADIX', if_true: files('ingenic-radix.c'))
system_ss.add(when: 'CONFIG_INGENIC_HERA', if_true: files('ingenic-hera.c', 'ingenic-jpeg.c'))
system_ss.add(when: 'CONFIG_INGENIC_IVDC', if_true: files('ingenic-ivdc.c'))
system_ss.add(when: 'CONFIG_INGENIC_DRAWBOX', if_true: files('ingenic-drawbox.c'))
system_ss.add(when: 'CONFIG_INGENIC_I2D', if_true: files('ingenic-i2d.c'))
system_ss.add(when: 'CONFIG_INGENIC_LDC', if_true: files('ingenic-ldc.c'))
system_ss.add(when: 'CONFIG_INGENIC_USBPHY', if_true: files('ingenic-usbphy.c'))
system_ss.add(when: 'CONFIG_INGENIC_DPHY', if_true: files('ingenic-dphy.c'))
system_ss.add(when: 'CONFIG_INGENIC_BUSREGS', if_true: files('ingenic-busregs.c', 'ingenic-t30-dpu.c'))
system_ss.add(when: 'CONFIG_INGENIC_NEMC', if_true: files('ingenic-nemc.c',
                                                           'ingenic-nemc-nand.c'))
system_ss.add(when: 'CONFIG_INGENIC_IPU', if_true: files('ingenic-ipu.c'))
system_ss.add(when: 'CONFIG_INGENIC_DDRC', if_true: files('ingenic-ddrc.c'))
system_ss.add(when: 'CONFIG_INGENIC_A1_SFC', if_true: files('ingenic-a1-sfc.c'))
system_ss.add(when: 'CONFIG_INGENIC_T31_SFC', if_true: files('ingenic-t31-sfc.c'))
system_ss.add(when: 'CONFIG_INGENIC_SPINAND', if_true: files('ingenic-spinand.c'))
system_ss.add(when: 'CONFIG_INGENIC_LZMA', if_true: files('ingenic-lzma.c'))
system_ss.add(when: 'CONFIG_INGENIC_DTRNG', if_true: files('ingenic-dtrng.c'))
system_ss.add(when: 'CONFIG_INGENIC_RISCV', if_true: files('ingenic-riscv.c'))
system_ss.add(when: 'CONFIG_INGENIC_PWM', if_true: files('ingenic-pwm.c'))
system_ss.add(when: 'CONFIG_INGENIC_TNPU', if_true: files('ingenic-tnpu.c'))
system_ss.add(when: 'CONFIG_INGENIC_TNNA', if_true: files('ingenic-tnna.c'))
system_ss.add(when: 'CONFIG_INGENIC_NNA', if_true: files('ingenic-nna.c'))
system_ss.add(when: 'CONFIG_INGENIC_XBURST2_SRAM', if_true: files('ingenic-xburst2-sram.c'))
system_ss.add(when: 'CONFIG_INGENIC_EFUSE_ID', if_true: files('ingenic-efuse-id.c'))
system_ss.add(when: 'CONFIG_INGENIC_AIP', if_true: files('ingenic-aip.c'))
system_ss.add(when: 'CONFIG_INGENIC_A1_IPU', if_true: files('ingenic-a1-ipu.c'))
system_ss.add(when: 'CONFIG_INGENIC_BSCALER', if_true: files('ingenic-bscaler.c'))
system_ss.add(when: 'CONFIG_INGENIC_RTC', if_true: files('ingenic-rtc.c'))
system_ss.add(when: 'CONFIG_WYZE_WCO2_MCU', if_true: files('wyze-wco2-mcu.c'))
system_ss.add(when: 'CONFIG_GPIO_STEPPER', if_true: files('gpio-stepper.c'))
system_ss.add(when: 'CONFIG_MS419XX', if_true: files('ms419xx.c'))
system_ss.add(when: 'CONFIG_TMI815X', if_true: files('tmi815x.c'))
system_ss.add(when: 'CONFIG_MS32006', if_true: files('ms32006.c'))
system_ss.add(when: 'CONFIG_MOTOR_IIC', if_true: files('motor-iic.c'))
system_ss.add(when: 'CONFIG_INGENIC_HASH', if_true: files('ingenic-hash.c'))
system_ss.add(when: 'CONFIG_INGENIC_A1_VC8000D', if_true: files(
  'ingenic-a1-vc8000d.c', 'ingenic-a1-vc8000d-codec.c',
  'ingenic-a1-vc8000d-pp.c'))
system_ss.add(when: ['CONFIG_INGENIC_A1_VC8000D', libavcodec, libavutil],
              if_true: [libavcodec, libavutil, files('ingenic-a1-vc8000d-avc.c')])
system_ss.add(when: 'CONFIG_INGENIC_AES', if_true: files('ingenic-aes.c'))
system_ss.add(when: 'CONFIG_INGENIC_DES', if_true: files('ingenic-des.c'))
if config_all_devices.has_key('CONFIG_INGENIC_RSA')
  # every Ingenic SoC instantiates the RSA engine, so a build without it
  # could not start any Ingenic machine
  gmp_dep = dependency('gmp', required: false)
  if not gmp_dep.found()
    error('the Ingenic RSA engine model needs GMP ' +
          '(libgmp-dev, gmp-devel, mingw64-gmp or Homebrew gmp)')
  endif
  system_ss.add(when: 'CONFIG_INGENIC_RSA', if_true: [files('ingenic-rsa.c'), gmp_dep])
endif

# HPPA devices
system_ss.add(when: 'CONFIG_LASI', if_true: files('lasi.c'))

system_ss.add(when: 'CONFIG_AXIADO_CLK', if_true: files('axiado_clk.c'))

# Qualcomm Hexagon DSP subsystems
system_ss.add(when: 'CONFIG_QCOM_QDSP6SS_CLK', if_true: files('qcom-qdsp6ss-clk.c'))
