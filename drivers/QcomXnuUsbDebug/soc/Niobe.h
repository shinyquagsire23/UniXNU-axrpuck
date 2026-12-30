/* SPDX-License-Identifier: MIT
 * Niobe (SXR2330P, XREAL Android XR Puck "axrpuck") GCC + QSMMUv500 + DWC3 profile.
 *
 * Same register layout as the SM8550 profile: Qualcomm QSCRATCH wrapper, clk_branch2 CBCRs, one GDSC with
 * qcom,support-cfg-gdscr, non-secure qcom,qsmmu-v500 (SMMUv2 programming model), inherited ABL DEVICE-mode PHY and
 * power. Only the resource values differ. The controller is the puck's port1 (usb30_sec, the adb/fastboot port),
 * never usb30_prim (0x0a600000, the glasses port).
 *
 * Sources:
 *   ABL DT    = the FDT ABL hands over (captures/platform/abl_handoff.dtb of the bring-up workspace)
 *   gcc-niobe = drivers/clk/qcom/gcc-niobe.c of the vendor msm-kernel tree (build host ~/kp)
 *   dwc3-msm  = drivers/usb/dwc3/dwc3-msm-core.c of the same tree
 *   lab 17    = UNIXNU_PUCK_BRINGUP.md lab log 17, registers read at the UEFI hand-off (ABL fastboot boot)
 */
#ifndef QUD_NIOBE_H
#define QUD_NIOBE_H
#define QUD_SOC_NAME "niobe-inherited"

/* Development IDs inherited from m1n1 and the SM8550 profile; not a product allocation. Kept identical so one host
 * collector finds every board. */
#define QUD_USB_VID 0x1209u
#define QUD_USB_PID 0x316du
#define QUD_USB_SERIAL "QcomXnuUsbDebug"
#define QUD_USB_PRODUCT "Qualcomm XNU Debug"

/* GCC: ABL DT clock-controller@100000, reg <0x100000 0x1f4200>. The usb30_sec registers sit at 0xa5000..0xa6010,
 * beyond the SM8550 profile's 0x40000 window, so this profile maps 2 MiB (the next region starts at 0x400000). */
#define QUD_GCC_BASE 0x00100000ULL
#define QUD_GCC_BYTES 0x200000u

/* DWC3 port1: ABL DT ssusb@a400000 (qcom,dwc-usb3-msm) reg <0xa400000 0x100000> "core_base"; its dwc3@a400000
 * child is reg <0xa400000 0xd93c>. The 1 MiB window covers the core and the QSCRATCH wrapper (0xf8800).
 * lab 17: GSNPSID 0x33313130 (DWC_usb31), GCTL 0x00102001 (device), DCTL RunStop 0, DSTS DevCtrlHlt. */
#define QUD_DWC3_BASE 0x0a400000ULL
#define QUD_DWC3_BYTES 0x100000u

/* Apps SMMU: ABL DT apps-smmu@15000000, compatible "qcom,qsmmu-v500", reg <0x15000000 0x100000 0x151fe000 0x40>,
 * qcom,use-3-lvl-tables. qcom,handoff-smrs <0x1c00 0x2 0x2000 0x2> belong to other masters (display). */
#define QUD_SMMU_BASE 0x15000000ULL
#define QUD_SMMU_BYTES 0x100000ULL

/* USB stream ID: ABL DT dwc3@a400000 iommus = <&apps_smmu 0xc0 0x0> (dma-coherent). */
#define QUD_STREAM_ID 0xc0u

/* ABL DT dwc3@a400000 qcom,iommu-dma-addr-pool = <0x90000000 0x60000000>: Linux's IOVA pool for this master starts
 * here, and the module's 2 MiB-aligned 32-bit arena fits the builder's constraints (same value as SM8550). The
 * installer scans for a free context bank and stream slot before it writes. */
#define QUD_DMA_IOVA 0x90000000ULL

/* The five CBCRs checked before the DWC3 is touched (gcc-niobe, clk_branch .halt_reg; CLK_OFF is BIT(31)):
 *   master   gcc_usb30_sec_master_clk        0xa5018
 *   cfg_noc  gcc_cfg_noc_usb3_sec_axi_clk    0xa5090
 *   aggre    gcc_aggre_usb3_sec_axi_clk      0xa508c
 *   utmi     gcc_usb30_sec_mock_utmi_clk     0xa5028
 *   sleep    gcc_usb30_sec_sleep_clk         0xa5024
 * Same roles and order as the SM8550 profile (master 0x39018, cfg_noc 0x39088, aggre 0x3908c, utmi 0x39028,
 * sleep 0x39024). lab 17 read all five as 0x00000001 (enabled, running). */
#define QUD_GCC_CBCR_OFFSETS {0xa5018u, 0xa5090u, 0xa508cu, 0xa5028u, 0xa5024u}

/* gcc-niobe gcc_niobe_resets[]: [GCC_USB30_SEC_BCR] = { 0xa5000 }. */
#define QUD_GCC_BCR_OFFSET 0xa5000u

/* ABL DT gcc_usb30_sec_gdsc: qcom,gdsc@1a5004 (reg <0x1a5004 0x4>), qcom,support-cfg-gdscr, so CFG_GDSCR =
 * GDSCR + 4 and power is CFG_GDSCR.POWER_UP_COMPLETE (bit 16), the module's default check (no
 * QUD_GDSC_POWER_BIT_LEGACY). lab 17: GDSCR 0xF822F800 (PWR_ON, HW_CONTROL and SW_COLLAPSE clear). CFG_GDSCR itself
 * has not been read on hardware yet. */
#define QUD_GCC_GDSCR_OFFSET 0xa5004u
#define QUD_GCC_CFG_GDSCR_OFFSET 0xa5008u

/* dwc3-msm: QSCRATCH_REG_OFFSET 0xF8800, HS_PHY_CTRL_REG = +0x10, UTMI_OTG_VBUS_VALID BIT(20), SW_SESSVLD_SEL BIT(28)
 * (core-relative, so the same literal as SM8550). */
#define QUD_QSCRATCH_HS_PHY_CTRL_OFFSET 0xf8810u
#define QUD_QSCRATCH_VBUS_MASK ((1u << 20) | (1u << 28))
/* dwc3-msm SS_PHY_CTRL_REG = QSCRATCH + 0x30, LANE0_PWR_PRESENT BIT(24): the boot firmware's UsbfnDwc3Dxe clears it with
 * the HS VBUS overrides on detach and sets it again on attach (VbusOverrideOff/On). */
#define QUD_QSCRATCH_SS_PHY_CTRL_OFFSET 0xf8830u
#define QUD_QSCRATCH_SS_LANE0_PWR_PRESENT (1u << 24)

/* SuperSpeed: ABL's fastboot runs this port at 10 Gbit/s (macOS, 2026-12-27) and leaves the QMP PHY, its clocks (lab 17: phy_aux,
 * phy_com_aux and phy_pipe CBCRs 0x00000001) and the PS8822 multiplexer as they were; DWC3 dr_mode device, maximum-speed
 * "super-speed-plus" and U1/U2 entry off (snps,dis-u1-entry-quirk, snps,dis-u2-entry-quirk) are the device tree's. */
#define QUD_SUPERSPEED 1

/* The kernel's code has about 1 KiB to spare on this board: the adapter is built for size. */
#define QUD_SMALL_CODE 1

/* PSCI SYSTEM_RESET (0x84000009) through SMC to Gunyah is qualified on this board: the axrpuck panic path
 * (niobe-panic-psci-reset.patch) issued it in xnu11b and xnu13-15 and ABL booted its default (Android) each time.
 * DRAM is not retained. No IMEM reason cell is written (the board hooks are compiled out on arm64e), so the
 * REBOOT control verb and the qcom-usb-diag modes end in a plain reset to ABL's default. */
#define QUD_PSCI_SMC_RESET 1

/* Static buffers. The iPadOS 27 prelink places the native kernel's __DATA at the start of the original collection's
 * __DATA mapping, below the first retained kext data (com.apple.kec.Libm at +0x1e8000 in 24A446), and the kernel
 * without this module already uses about 0x153000 of it: some 590 KiB are left. The module defaults (4 MiB CPU
 * backlog, 16 MiB screenshot snapshot) do not fit. 224 KiB of backlog holds a verbose boot well past the first
 * enumeration; no display driver registers a screenshot provider on this board, so the snapshot is one page. */
#define QUD_LOG_BUFFER_BYTES (224u * 1024u)
#define QUD_SCREENSHOT_MAX_BYTES 4096u
#endif
