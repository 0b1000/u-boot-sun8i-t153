// SPDX-License-Identifier: GPL-2.0+
/*
 * Allwinner T153 (sun8i-t153) DDR4 DRAM controller and PHY driver
 *
 * Copyright (C) 2026 Allwinner T153 Mainline Contributors
 */

#include <config.h>
#include <init.h>
#include <log.h>
#include <asm/io.h>
#include <asm/arch/cpu.h>
#include <asm/arch/dram.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#define T153_SYS_CFG_BASE		0x03000000
#define T153_PRCM_VDD_SYS_REG		0x07010254
#define T153_RTC_DRAM_POWER_REG		0x070901f4
#define T153_BUS_MASTER_EN_REG		0x03606014

#define T153_CCU_MBUS_CFG		(SUNXI_CCM_BASE + 0x0588)
#define T153_CCU_DRAM_BGR		(SUNXI_CCM_BASE + 0x0c0c)

#define MCTL_COM(off)			((void *)(SUNXI_DRAM_COM_BASE + (off)))
#define MCTL_CTL(off)			((void *)(SUNXI_DRAM_CTL0_BASE + (off)))
#define MCTL_PHY(off)			((void *)(SUNXI_DRAM_PHY0_BASE + (off)))

/* uMCTL2 register offsets */
#define CTL_MSTR			0x000
#define CTL_STAT			0x004
#define CTL_MRCTRL0			0x010
#define CTL_MRCTRL1			0x014
#define CTL_MRSTAT			0x018
#define CTL_PWRCTL			0x030
#define CTL_HWLPCTL			0x038
#define CTL_RFSHCTL3			0x060
#define CTL_RFSHTMG			0x064
#define CTL_INIT0			0x0d0
#define CTL_INIT1			0x0d4
#define CTL_INIT3			0x0dc
#define CTL_INIT4			0x0e0
#define CTL_INIT6			0x0e8
#define CTL_INIT7			0x0ec
#define CTL_RANKCTL			0x0f4
#define CTL_DRAMTMG(n)			(0x100 + (n) * 4)
#define CTL_ZQCTL0			0x180
#define CTL_DFITMG0			0x190
#define CTL_DFITMG1			0x194
#define CTL_DFIUPD0			0x1a0
#define CTL_DFIMISC			0x1b0
#define CTL_DFITMG2			0x1b4
#define CTL_DFISTAT			0x1bc
#define CTL_DBICTL			0x1c0
#define CTL_ADDRMAP(n)			(0x200 + (n) * 4)
#define CTL_ODTCFG			0x240
#define CTL_ODTMAP			0x244
#define CTL_SCHED			0x250
#define CTL_SCHED1			0x254
#define CTL_PERFHPR1			0x264
#define CTL_PERFWR1			0x270
#define CTL_SWCTL			0x320
#define CTL_SWSTAT			0x324

static u32 ns_to_t(u32 ns, u32 freq_mhz)
{
	return DIV_ROUND_UP(ns * freq_mhz, 1000);
}

static void mctl_sys_init(const struct dram_para *para)
{
	u32 clk = para->clk;
	u32 mult, n, rem, frac;

	/* Enable RTC DRAM pad power domain */
	setbits_le32(T153_RTC_DRAM_POWER_REG, BIT(2));

	/* Put MBUS and DRAM controller into reset */
	clrsetbits_le32(T153_CCU_MBUS_CFG, BIT(31), BIT(27));
	clrsetbits_le32(T153_CCU_MBUS_CFG, BIT(30), BIT(27));
	udelay(1);

	clrbits_le32(T153_CCU_DRAM_BGR, BIT(0));
	clrbits_le32(T153_CCU_DRAM_BGR, BIT(16));
	udelay(1);

	/* Select MBUS source 1 and release DRAM bus reset */
	clrsetbits_le32(T153_CCU_MBUS_CFG, GENMASK(26, 24), BIT(27) | BIT(24));
	udelay(10);

	setbits_le32(T153_CCU_DRAM_BGR, BIT(16));
	setbits_le32(T153_CCU_MBUS_CFG, BIT(30) | BIT(27));
	udelay(10);

	setbits_le32(T153_CCU_DRAM_BGR, BIT(0));
	setbits_le32(T153_CCU_MBUS_CFG, BIT(31) | BIT(27));

	/* Enable PHY PLL clocks and reset release */
	setbits_le32(MCTL_PHY(0x20), BIT(5));
	setbits_le32(MCTL_PHY(0x30), BIT(1));
	setbits_le32(MCTL_PHY(0x202c), BIT(1));
	setbits_le32(MCTL_PHY(0x30), BIT(16));
	udelay(10);

	/* Program PHY PLL0 integer and fractional dividers */
	mult = (clk >= 600) ? (clk * 2) : (clk * 4);
	n = mult / 24;
	rem = mult % 24;
	frac = (rem << 19) / 24;

	clrsetbits_le32(MCTL_PHY(0x04), GENMASK(30, 4),
			(n << 4) | (frac << 12));

	/* Enable PHY PLL LDO and lock PLL0 */
	clrsetbits_le32(MCTL_PHY(0x14), GENMASK(31, 16), 0xa7000000);
	setbits_le32(MCTL_PHY(0x14), BIT(0));

	setbits_le32(MCTL_PHY(0x00), BIT(31) | BIT(29));
	setbits_le32(MCTL_PHY(0x200), BIT(31) | BIT(29));
	setbits_le32(MCTL_PHY(0x00), BIT(27));
	setbits_le32(MCTL_PHY(0x200), BIT(27));

	mctl_await_completion(MCTL_PHY(0x00), BIT(28), BIT(28));

	/* Configure DRAM clock output divider */
	clrsetbits_le32(MCTL_PHY(0x1c), 0x307,
			BIT(31) | BIT(27) | (clk < 600 ? 1 : 0));

	/* Configure DRAM COM bus clock and release reset */
	clrsetbits_le32(MCTL_COM(0x500), 0xf0, BIT(25) | 0x30);
	writel(0x8000, MCTL_COM(0x0c));
	udelay(10);
}

static void mctl_com_set_bus_config(const struct dram_para *para)
{
	clrsetbits_le32(MCTL_CTL(CTL_SCHED), 0xff08, 0x300c);
	if (para->tpr13 & BIT(28))
		clrsetbits_le32(MCTL_CTL(CTL_SCHED), 0xf, 1);

	clrsetbits_le32(MCTL_CTL(CTL_SCHED1), 0x77000000, 0x330000ff);
	clrsetbits_le32(MCTL_CTL(CTL_PERFWR1), 0xffff, 0x0110);
	clrsetbits_le32(MCTL_CTL(CTL_PERFHPR1), 0xff00ffff, 0x1f000030);
}

static void mctl_com_set_controller_config(const struct dram_para *para)
{
	u32 rank_cfg = (para->para2 >> 12) & 0x7;
	u32 active_ranks = (rank_cfg == 1) ? 3 : 1;
	u32 half_width = (para->para2 & 0x1) ? BIT(12) : 0;
	u32 mstr = 0xc0040010 | (active_ranks << 24) | half_width;

	if (para->tpr13 & BIT(30))
		mstr |= BIT(11); /* Geardown mode */
	else if (para->tpr13 & BIT(5))
		mstr |= BIT(10); /* 2T mode */

	writel(mstr, MCTL_CTL(CTL_MSTR));
}

static void mctl_com_set_controller_odt(const struct dram_para *para)
{
	u32 rank_cfg = (para->para2 >> 12) & 0x7;
	u32 odtmap = (rank_cfg == 1) ? 0x303 : 0x201;
	u32 wr_odt_hold = 6 + ((para->mr4 >> 12) & 0x1);
	u32 odtcfg = (wr_odt_hold << 24) | ((para->mr4 << 10) & 0x70000) | 0x400;

	writel(odtmap, MCTL_CTL(CTL_ODTMAP));
	writel(odtcfg, MCTL_CTL(CTL_ODTCFG));
	writel(odtcfg, MCTL_CTL(CTL_ODTCFG + 0x2000));
	writel(odtcfg, MCTL_CTL(CTL_ODTCFG + 0x3000));
	writel(odtcfg, MCTL_CTL(CTL_ODTCFG + 0x4000));
}

static void mctl_com_set_address_map(const struct dram_para *para)
{
	u32 cols = para->para1 & 0xf;
	u32 rows = (para->para1 >> 4) & 0xff;
	u32 banks = (para->para1 >> 12) & 0x3;
	u32 bg = (para->para1 >> 14) & 0x3;
	u32 rank_cfg = (para->para2 >> 12) & 0x7;
	u32 am2, am3, am4, am5, am6, am7, am8;
	u32 bank_base, row_base;

	writel(0x80000001, MCTL_COM(0x00));
	writel(0x80000001, MCTL_COM(0x04));

	if ((para->para2 & 0x1) && cols > 0)
		cols -= 1;

	/* Column bits */
	am2 = (bg << 8) | (bg << 16) | (bg << 24);
	writel(am2, MCTL_CTL(CTL_ADDRMAP(2)));

	switch (cols) {
	case 8:
		am3 = bg | (bg << 8) | 0x1f1f0000;
		am4 = 0x1f1f;
		break;
	case 9:
		am3 = bg | (bg << 8) | (bg << 16) | 0x1f000000;
		am4 = 0x1f1f;
		break;
	case 10:
		am3 = bg | (bg << 8) | (bg << 16) | (bg << 24);
		am4 = 0x1f1f;
		break;
	case 11:
		am3 = bg | (bg << 8) | (bg << 16) | (bg << 24);
		am4 = bg | 0x1f00;
		break;
	default:
		am3 = bg | (bg << 8) | (bg << 16) | (bg << 24);
		am4 = bg | (bg << 8);
		break;
	}
	writel(am3, MCTL_CTL(CTL_ADDRMAP(3)));
	writel(am4, MCTL_CTL(CTL_ADDRMAP(4)));

	/* Bank groups (DDR4) */
	if (bg == 2)
		am8 = 0x0101;
	else if (bg == 1)
		am8 = 0x3f01;
	else
		am8 = 0x3f3f;
	writel(am8, MCTL_CTL(CTL_ADDRMAP(8)));

	/* Banks */
	bank_base = cols + bg - 2;
	if (banks == 3)
		writel(bank_base | (bank_base << 8) | (bank_base << 16),
		       MCTL_CTL(CTL_ADDRMAP(1)));
	else
		writel(bank_base | (bank_base << 8) | 0x003f0000,
		       MCTL_CTL(CTL_ADDRMAP(1)));

	/* Rows */
	row_base = cols + banks + bg - 6;
	am5 = row_base | (row_base << 8) | (row_base << 16) | (row_base << 24);
	writel(am5, MCTL_CTL(CTL_ADDRMAP(5)));

	switch (rows) {
	case 14:
		am6 = row_base | (row_base << 8) | 0x0f0f0000;
		am7 = 0x0f0f;
		break;
	case 15:
		am6 = row_base | (row_base << 8) | (row_base << 16) | 0x0f000000;
		am7 = 0x0f0f;
		break;
	case 16:
		am6 = am5;
		am7 = 0x0f0f;
		break;
	case 17:
		am6 = am5;
		am7 = row_base | 0x0f00;
		break;
	default:
		am6 = am5;
		am7 = row_base | (row_base << 8);
		break;
	}
	writel(am6, MCTL_CTL(CTL_ADDRMAP(6)));
	writel(am7, MCTL_CTL(CTL_ADDRMAP(7)));

	/* Ranks */
	if (rank_cfg == 1)
		writel(0x1f00 | (rows + cols + banks + bg - 6),
		       MCTL_CTL(CTL_ADDRMAP(0)));
	else
		writel(0x1f1f, MCTL_CTL(CTL_ADDRMAP(0)));
}

static void mctl_com_set_ddr4_timing(struct dram_para *para)
{
	u32 f = para->clk / 2; /* controller clock in MHz */
	u32 t_faw, t_rrd_l, t_rrd_s, t_xp, t_rcd, t_rc, t_wtr_s, t_ras_min;
	u32 t_refi, t_rfc, t_mod, t_cke, t_cksre, t_xs, t_xs_dll, t_ras_max;
	u32 cl, cwl, wr, rl, wl, dfi_rl, dfi_wl;
	u32 t_wr2pre, t_rd2pre, t_rd2wr, t_wr2rd, t_wr2rd_s;
	u32 mr0, mr2;
	int i;

	static const u8 ddr4_cl_tbl[24] = {
		9, 10, 11, 12, 13, 14, 15, 16, 18, 20, 22, 24,
		23, 17, 19, 21, 25, 26, 27, 28, 29, 30, 31, 32
	};
	static const u8 ddr4_cwl_tbl[8] = { 9, 10, 11, 12, 14, 16, 18, 20 };
	static const u8 ddr4_wr_tbl[9] = { 10, 12, 14, 16, 18, 20, 24, 22, 26 };

	t_faw = ns_to_t(35, f);
	t_rrd_l = max_t(u32, ns_to_t(8, f), 2);
	t_rrd_s = max_t(u32, ns_to_t(6, f), 2);
	t_xp = max_t(u32, ns_to_t(10, f), 8);
	t_rcd = ns_to_t(15, f);
	t_rc = ns_to_t(49, f);
	t_wtr_s = max_t(u32, ns_to_t(3, f), 1);
	t_ras_min = ns_to_t(34, f);
	t_refi = (ns_to_t(3900, f) >> 5) & 0xffff;
	t_rfc = ns_to_t(350, f) & 0xffff;
	t_xs = (ns_to_t(360, f) >> 5) & 0xff;
	t_mod = max_t(u32, ns_to_t(15, f), 12);
	t_cke = max_t(u32, ns_to_t(5, f), 2);
	t_cksre = max_t(u32, ns_to_t(10, f), 3);
	t_xs_dll = (ns_to_t(170, f) >> 5) & 0xff;
	t_ras_max = (ns_to_t(70200, f) >> 10) & 0xff;

	/* Select JEDEC DDR4 CL / CWL / WR for target clock */
	if (para->clk <= 666) {
		cl = 10; cwl = 9; wr = 10;
	} else if (para->clk <= 800) {
		cl = 12; cwl = 9; wr = 12;
	} else if (para->clk <= 933) {
		cl = 14; cwl = 10; wr = 14;
	} else if (para->clk <= 1066) {
		cl = 15; cwl = 11; wr = 16;
	} else if (para->clk <= 1200) {
		cl = 17; cwl = 12; wr = 18;
	} else if (para->clk <= 1333) {
		cl = 19; cwl = 14; wr = 20;
	} else if (para->clk <= 1466) {
		cl = 21; cwl = 16; wr = 22;
	} else {
		cl = 22; cwl = 16; wr = 26;
	}

	rl = (cl + 1) / 2;
	wl = (cwl + 1) / 2;
	dfi_rl = (cl - 2) & 0xff;
	dfi_wl = (cwl - 4) & 0xff;

	/* Encode MR0 (CL + WR) and MR2 (CWL) */
	mr0 = 0x100; /* DLL reset */
	for (i = 0; i < ARRAY_SIZE(ddr4_cl_tbl); i++) {
		if (ddr4_cl_tbl[i] == cl) {
			u32 lo = i & 1;
			u32 mid = (i & 0xf) >> 1;
			u32 hi = (i >= 16) ? BIT(12) : 0;

			mr0 |= hi | (mid << 4) | (lo << 2);
			break;
		}
	}
	for (i = 0; i < ARRAY_SIZE(ddr4_wr_tbl); i++) {
		if (ddr4_wr_tbl[i] == wr) {
			mr0 |= (i == 8) ? BIT(13) : (i << 9);
			break;
		}
	}
	/* MR0 is fully recomputed from target clock CL/WR; MR2 keeps non-CWL bits. */
	para->mr0 = mr0;

	mr2 = para->mr2 & ~0x38;
	for (i = 0; i < ARRAY_SIZE(ddr4_cwl_tbl); i++) {
		if (ddr4_cwl_tbl[i] == cwl) {
			mr2 |= (i << 3);
			break;
		}
	}
	para->mr2 = mr2;

	t_wr2pre = (wl + (wr / 2) + 2) & 0xff;
	t_rd2pre = t_rrd_l;
	if (rl + 1 >= t_rd2pre + t_rcd)
		t_rd2pre = (rl + 2 - t_rcd) & 0xff;
	t_rd2wr = (rl + 3 - wl) & 0xff;
	t_wr2rd = (wl + t_rrd_l + 2) & 0xff;
	t_wr2rd_s = (wl + t_wtr_s + 2) & 0xff;

	/* Program primary frequency copy (copy 0) and shadow copies (1..3) */
	for (i = 0; i < 4; i++) {
		u32 base = (i == 0) ? 0 : ((i + 1) << 12);

		writel((t_wr2pre << 24) | (t_faw << 16) |
		       (t_ras_max << 8) | t_ras_min,
		       MCTL_CTL(base + CTL_DRAMTMG(0)));
		writel((t_rrd_s << 16) | (t_rd2pre << 8) | t_rc,
		       MCTL_CTL(base + CTL_DRAMTMG(1)));
		writel((wl << 24) | (rl << 16) | (t_rd2wr << 8) | t_wr2rd,
		       MCTL_CTL(base + CTL_DRAMTMG(2)));
		writel((4 << 12) | t_mod, MCTL_CTL(base + CTL_DRAMTMG(3)));
		writel((t_rcd << 24) | (3 << 16) | (t_rrd_l << 8) | t_rcd,
		       MCTL_CTL(base + CTL_DRAMTMG(4)));
		writel((t_cksre << 24) | (t_cksre << 16) | ((t_cke + 1) << 8) | t_cke,
		       MCTL_CTL(base + CTL_DRAMTMG(5)));
		writel(0x02020000 | (t_rrd_s + 2),
		       MCTL_CTL(base + CTL_DRAMTMG(6)));
		writel((t_xs_dll << 24) | (t_xs_dll << 16) | 0x1000 | t_xs,
		       MCTL_CTL(base + CTL_DRAMTMG(8)));
		writel(0x00020000 | (t_rrd_s << 8) | t_wr2rd_s,
		       MCTL_CTL(base + CTL_DRAMTMG(9)));
		writel(0x000e0c05, MCTL_CTL(base + CTL_DRAMTMG(10)));
		writel(0x440c021c, MCTL_CTL(base + CTL_DRAMTMG(11)));
		writel(t_xp, MCTL_CTL(base + CTL_DRAMTMG(12)));
		writel(0x0a100002, MCTL_CTL(base + CTL_DRAMTMG(13)));
		writel(4, MCTL_CTL(base + CTL_DRAMTMG(14)));

		clrsetbits_le32(MCTL_CTL(base + CTL_RANKCTL), 0xff0, 0xccf);
		writel((0x02808400) | (dfi_rl << 16) | dfi_wl,
		       MCTL_CTL(base + CTL_DFITMG0));
		writel(0x00100202, MCTL_CTL(base + CTL_DFITMG1));
		writel((dfi_rl << 8) | dfi_wl, MCTL_CTL(base + CTL_DFITMG2));
		writel((t_refi << 16) | t_rfc, MCTL_CTL(base + CTL_RFSHTMG));

		writel((para->mr0 << 16) | para->mr1,
		       MCTL_CTL(base + CTL_INIT3));
		writel((para->mr2 << 16) | para->mr3,
		       MCTL_CTL(base + CTL_INIT4));
		writel((para->mr4 << 16) | para->mr5,
		       MCTL_CTL(base + CTL_INIT6));
		writel(para->mr6, MCTL_CTL(base + CTL_INIT7));
	}

	clrsetbits_le32(MCTL_CTL(CTL_INIT0), 0xc0000fff, 0x00000187);
	writel(0x01f20000, MCTL_CTL(CTL_INIT1));
	clrsetbits_le32(MCTL_CTL(0x0d8), 0xff0f, 0x1705);
	writel(0, MCTL_CTL(CTL_DFIMISC));
}

static void mctl_com_set_controller_update(void)
{
	clrsetbits_le32(MCTL_CTL(CTL_DFIUPD0), 0xff, 0xc0000003);
	setbits_le32(MCTL_CTL(CTL_ZQCTL0), 0xc0000000);
	setbits_le32(MCTL_CTL(CTL_ZQCTL0 + 0x2000), 0xc0000000);
	setbits_le32(MCTL_CTL(CTL_ZQCTL0 + 0x3000), 0xc0000000);
	setbits_le32(MCTL_CTL(CTL_ZQCTL0 + 0x4000), 0xc0000000);
}

static void mctl_com_set_controller_dbi(const struct dram_para *para)
{
	if (para->tpr13 & BIT(29))
		setbits_le32(MCTL_CTL(CTL_DBICTL), 0x6);
	if (!(para->mr5 & BIT(10)))
		clrbits_le32(MCTL_CTL(CTL_DBICTL), BIT(0));
}

static void mctl_com_set_controller_before_phy(void)
{
	/* Disable auto-refresh */
	setbits_le32(MCTL_CTL(CTL_RFSHCTL3), BIT(0));

	writel(0, MCTL_CTL(CTL_SWCTL));
	clrbits_le32(MCTL_CTL(CTL_DFIMISC), BIT(0));
	writel(1, MCTL_CTL(CTL_SWCTL));
	mctl_await_completion(MCTL_CTL(CTL_SWSTAT), BIT(0), BIT(0));

	setbits_le32(MCTL_COM(0x0c), BIT(8));
	udelay(5);
}

static void mctl_com_set_controller_after_phy(void)
{
	writel(0, MCTL_CTL(CTL_SWCTL));
	clrbits_le32(MCTL_CTL(CTL_RFSHCTL3), BIT(0));
	writel(1, MCTL_CTL(CTL_SWCTL));
	mctl_await_completion(MCTL_CTL(CTL_SWSTAT), BIT(0), BIT(0));
}

static void mctl_com_init(struct dram_para *para)
{
	clrsetbits_le32(MCTL_COM(0x08), 0xff0000, 31 << 16);
	writel(0, MCTL_CTL(CTL_HWLPCTL));

	mctl_com_set_controller_config(para);
	mctl_com_set_controller_odt(para);
	mctl_com_set_address_map(para);
	mctl_com_set_ddr4_timing(para);
	mctl_com_set_controller_update();
	mctl_com_set_controller_dbi(para);
	mctl_com_set_controller_before_phy();
}

static void mctl_phy_set_rx_vref(const struct dram_para *para)
{
	u32 vref = (para->tpr6 >> 8) & 0x7f;
	int i;

	if (!vref)
		vref = 0x3f;

	for (i = 0; i < 4; i++) {
		clrsetbits_le32(MCTL_PHY(0x2010 + i * 4),
				0x07f00071, (vref << 20) | (3 << 4));
	}
	udelay(5);
}

static void mctl_phy_set_address_remapping(void)
{
	/* T153 DDR4 AC pin remapping table */
	static const u32 ddr4_ac_remap[7] = {
		0x0e000a0b, 0x080d0205, 0x18130414, 0x01090615,
		0x11160310, 0x170f0712, 0x0000190c
	};
	int i;

	writel(0x3fffffff, MCTL_PHY(0x50));
	for (i = 0; i < 7; i++)
		writel(ddr4_ac_remap[i], MCTL_PHY(0x90 + i * 4));
}

static void mctl_phy_set_ac_io_driver(const struct dram_para *para)
{
	u32 ca = para->ca_dri;
	u32 extra = (para->tpr13 & BIT(25)) ? BIT(28) : 0;
	u32 base;

	for (base = 0x3000; base < 0x4000; base += 0x400) {
		u32 b0 = (ca >> 8) & 0xff;
		u32 b1 = (ca >> 16) & 0xff;
		u32 b2 = ca & 0xff;

		clrsetbits_le32(MCTL_PHY(base + 0), 0x030ff000,
				extra | (2 << 24) | BIT(20) |
				((b0 & 0xf) << 16) | ((b0 & 0xf) << 12));
		setbits_le32(MCTL_PHY(base + 0), 0x3);

		clrsetbits_le32(MCTL_PHY(base + 8), 0x000ff000,
				extra | BIT(20) |
				((b1 & 0xf) << 16) | ((b1 & 0xf) << 12));
		setbits_le32(MCTL_PHY(base + 8), 0x3);

		clrsetbits_le32(MCTL_PHY(base + 4), 0x000ff000,
				extra | BIT(20) |
				((b2 & 0xf) << 16) | ((b2 & 0xf) << 12));
		setbits_le32(MCTL_PHY(base + 4), 0x3);
	}
}

static void mctl_phy_set_dbyte_io_driver(const struct dram_para *para)
{
	u32 extra = (para->tpr13 & BIT(25)) ? BIT(26) : 0;
	u32 sub, byte;

	for (sub = 0; sub < 0x1000; sub += 0x400) {
		for (byte = 0; byte < 4; byte++) {
			u32 reg = 0x4000 + sub + byte * 0x1000;
			u32 dri = (para->dx_dri >> (byte * 8)) & 0xf;
			u32 odt = (para->dx_odt >> (byte * 8)) & 0xf;

			clrsetbits_le32(MCTL_PHY(reg), 0x030ff000,
					extra | (2 << 24) | 0x00500000 |
					(dri << 16) | (dri << 12));
			setbits_le32(MCTL_PHY(reg), 0x3);

			clrsetbits_le32(MCTL_PHY(reg + 4), 0x0700ff00,
					(3 << 24) | (odt << 12));
		}
	}
}

static void mctl_phy_ac_delay_compensation(const struct dram_para *para)
{
	u32 tpr10 = para->tpr10;
	u32 i;

	for (i = 0; i < 4; i++) {
		u32 base = 0x3000 + i * 0x400;

		clrsetbits_le32(MCTL_PHY(base + 0x24), 0x1f31,
				((tpr10 << 8) & 0x1f00) |
				((tpr10 >> 1) & 0x30));
		clrsetbits_le32(MCTL_PHY(base + 0x20), 0x7f00,
				tpr10 & 0x7f00);
	}
}

static void mctl_phy_dbyte_delay_compensation(const struct dram_para *para,
					      const u8 rxen_delay[4][4])
{
	/* T153 DDR4 per-bit TX and RX skew compensation */
	static const u32 tx_skew[4] = {
		0x14141412, 0x181f181f, 0x11221316, 0x11101212
	};
	static const u32 rx_skew[4] = {
		0x18161616, 0x1e211b21, 0x1223161d, 0x14161218
	};
	u32 nbytes = (para->para2 & 0x1) ? 2 : 4;
	u32 nranks = (((para->para2 >> 12) & 0x7) == 1) ? 2 : 1;
	u32 r, b;

	for (r = 0; r < nranks; r++) {
		u32 r_off = r * 0x100;

		for (b = 0; b < nbytes; b++) {
			u32 base = 0x4040 + r_off + b * 0x1000;
			u32 tx_lo = tx_skew[(b * 2) & 3];
			u32 tx_hi = tx_skew[(b * 2 + 1) & 3];
			u32 rx_lo = rx_skew[(b * 2) & 3];
			u32 rx_hi = rx_skew[(b * 2 + 1) & 3];
			u32 p0 = (para->para0 >> (b * 8)) & 0xff;
			u32 t11 = (para->tpr11 >> (b * 8)) & 0xff;
			u32 t12 = (para->tpr12 >> (b * 8)) & 0x3f;
			u32 rxen = rxen_delay[r][b] << 1;

			/* Per-bit TX / RX skew registers (8 bits per byte lane) */
			writel(tx_lo, MCTL_PHY(base + 0x30));
			writel(tx_hi, MCTL_PHY(base + 0x34));
			writel(0x20, MCTL_PHY(base + 0x38));
			writel(rx_lo, MCTL_PHY(base + 0x20));
			writel(rx_hi, MCTL_PHY(base + 0x24));
			writel(0x1c00 | (rx_lo & 0x3f), MCTL_PHY(base + 0x28));

			/* Byte-level DQS/DQ/RXEN delays */
			clrsetbits_le32(MCTL_PHY(base + 0x00), 0x1ff, p0);
			clrsetbits_le32(MCTL_PHY(base + 0x04), 0x1ff, t11);
			clrsetbits_le32(MCTL_PHY(base + 0x08), 0x1ff, rxen);
			clrsetbits_le32(MCTL_PHY(base + 0x0c), 0x3f, t12);
			clrsetbits_le32(MCTL_PHY(base + 0x10), 0x3f, t12);
		}
	}

	/* Latch updated delay values into PHY */
	setbits_le32(MCTL_PHY(0x2000), BIT(2));
	clrbits_le32(MCTL_PHY(0x2000), BIT(2));
	clrbits_le32(MCTL_PHY(0xc4), BIT(7));
	setbits_le32(MCTL_PHY(0xc4), BIT(7));
}

static void mctl_phy_init(const struct dram_para *para,
			  const u8 rxen_delay[4][4])
{
	u32 base;

	writel(0x01ff2f70, MCTL_PHY(0x20));
	udelay(10);
	writel(0x01ff6f70, MCTL_PHY(0x20));
	udelay(10);

	setbits_le32(MCTL_PHY(0x30), 0x100f7);
	udelay(10);

	setbits_le32(MCTL_PHY(0x202c), BIT(1));

	/* Configure 2T mode and DDR4 PHY type */
	if (para->tpr13 & BIT(5))
		setbits_le32(MCTL_PHY(0x80), BIT(1));
	else
		clrbits_le32(MCTL_PHY(0x80), BIT(1));
	if (para->tpr13 & BIT(9))
		clrbits_le32(MCTL_PHY(0x80), BIT(3));

	clrsetbits_le32(MCTL_PHY(0x80), 0xf0, 4 << 4);
	clrsetbits_le32(MCTL_PHY(0x2024), BIT(30) | GENMASK(15, 13), 6 << 13);

	for (base = 0x4028; base < 0x8028; base += 0x1000) {
		if (para->tpr13 & BIT(7))
			clrsetbits_le32(MCTL_PHY(base), 0x1f3fff,
					(9 << 16) | 0x00c000c3);
		else
			clrsetbits_le32(MCTL_PHY(base), 0x1f3fff,
					(9 << 16) | 0x3f0);
	}

	setbits_le32(MCTL_PHY(0xc4), 0x60);

	/* DDR4 ZQ/VREF calibration */
	clrsetbits_le32(MCTL_PHY(0x3064), 0x7fe, 0x731);
	mdelay(25);

	mctl_phy_set_rx_vref(para);
	mctl_phy_set_address_remapping();
	mctl_phy_set_ac_io_driver(para);
	mctl_phy_set_dbyte_io_driver(para);

	writel(0x3210, MCTL_PHY(0xb0));
	writel(0x0f, MCTL_PHY(0x54));

	mctl_phy_ac_delay_compensation(para);
	mctl_phy_dbyte_delay_compensation(para, rxen_delay);

	setbits_le32(MCTL_PHY(0x202c), BIT(5));
	udelay(100);
	clrbits_le32(MCTL_PHY(0x202c), BIT(5));

	writel(0x0001f7f7, MCTL_PHY(0x30));
	udelay(100);
	writel(0x01ff6f70, MCTL_PHY(0x20));
	udelay(100);
}

static void mctl_mr_write(u32 mr, u32 val)
{
	mctl_await_completion(MCTL_CTL(CTL_MRSTAT), BIT(0), 0);
	writel(val, MCTL_CTL(CTL_MRCTRL1));
	writel((mr << 12) | 0xf0, MCTL_CTL(CTL_MRCTRL0));
	udelay(10);
	writel(BIT(31) | (mr << 12) | 0xf0, MCTL_CTL(CTL_MRCTRL0));
	udelay(10);
	mctl_await_completion(MCTL_CTL(CTL_MRCTRL0), BIT(31), 0);
}

static void mctl_dfi_init(const struct dram_para *para)
{
	/* Start DFI initialization */
	writel(0, MCTL_CTL(CTL_SWCTL));
	setbits_le32(MCTL_CTL(CTL_DFIMISC), BIT(0));
	setbits_le32(MCTL_CTL(CTL_DFIMISC), BIT(5));
	writel(1, MCTL_CTL(CTL_SWCTL));
	mctl_await_completion(MCTL_CTL(CTL_SWSTAT), BIT(0), BIT(0));

	if (para->tpr13 & BIT(25))
		mctl_await_completion(MCTL_PHY(0x2064), BIT(13), BIT(13));

	mctl_await_completion(MCTL_CTL(CTL_DFISTAT), BIT(0), BIT(0));
	setbits_le32(MCTL_PHY(0x202c), BIT(2) | BIT(0));
	clrbits_le32(MCTL_PHY(0x202c), BIT(2));

	/* Complete DFI initialization and enter normal operating mode */
	setbits_le32(T153_RTC_DRAM_POWER_REG, BIT(2));
	writel(0, MCTL_CTL(CTL_SWCTL));
	clrbits_le32(MCTL_CTL(CTL_DFIMISC), BIT(5));
	clrbits_le32(MCTL_CTL(CTL_PWRCTL), BIT(5));
	writel(1, MCTL_CTL(CTL_SWCTL));
	mctl_await_completion(MCTL_CTL(CTL_SWSTAT), BIT(0), BIT(0));
	mctl_await_completion(MCTL_CTL(CTL_STAT), 0x3, 0x1);

	writel(0, MCTL_CTL(CTL_SWCTL));
	clrbits_le32(MCTL_CTL(CTL_DFIMISC), BIT(0));
	writel(1, MCTL_CTL(CTL_SWCTL));
	mctl_await_completion(MCTL_CTL(CTL_SWSTAT), BIT(0), BIT(0));

	/* Program DDR4 Mode Registers MR0..MR6 (with VrefDQ training exit) */
	mctl_mr_write(0, para->mr0);
	mctl_mr_write(1, para->mr1);
	mctl_mr_write(2, para->mr2);
	mctl_mr_write(3, para->mr3);
	mctl_mr_write(4, para->mr4);
	mctl_mr_write(5, para->mr5);
	mctl_mr_write(6, para->mr6 | BIT(7));
	udelay(10);
	mctl_mr_write(6, para->mr6 | BIT(7));
	udelay(10);
	mctl_mr_write(6, para->mr6 & ~BIT(7));
}

static bool mctl_phy_rxen_calibration(const struct dram_para *para, u32 rank,
				      u8 rxen_delay[4][4])
{
	u32 f = para->clk / 2;
	u32 rank_mask = BIT(rank);
	u32 lane_mask = (para->para2 & 0x1) ? 0x300 : 0xf00;
	u32 t_mod, t_rp, rl_cfg, base, status;
	bool ok;

	setbits_le32(MCTL_PHY(0x20), BIT(12));
	setbits_le32(MCTL_PHY(0x30), BIT(8) | BIT(0));
	setbits_le32(MCTL_PHY(0xc4), BIT(2));

	if (readl(MCTL_PHY(0x80)) & BIT(1))
		setbits_le32(MCTL_PHY(0x1030), BIT(16));
	clrsetbits_le32(MCTL_PHY(0x1030), 0xf, 0x2); /* DDR4 */

	clrsetbits_le32(MCTL_PHY(0x101c), 0xffff, para->mr0);
	clrsetbits_le32(MCTL_PHY(0x1020), 0xffff, para->mr1);
	clrsetbits_le32(MCTL_PHY(0x1024), 0xffff, para->mr2);
	clrsetbits_le32(MCTL_PHY(0x1028), 0xffff, para->mr3);
	clrsetbits_le32(MCTL_PHY(0x102c), 0xffff, para->mr4);

	t_rp = ns_to_t(15, f) & 0xff;
	t_mod = max_t(u32, t_rp, 12);

	clrsetbits_le32(MCTL_PHY(0x1048), 0xff000000, t_rp << 24);
	clrsetbits_le32(MCTL_PHY(0x104c), 0xffff, (t_mod << 8) | 4);
	clrsetbits_le32(MCTL_PHY(0x1054), 0xff000000, 3 << 24);
	clrsetbits_le32(MCTL_PHY(0x1064), 0xff, (t_rp + 1) & 0xff);

	if (para->clk <= 666)
		rl_cfg = 8;
	else if (para->clk <= 800)
		rl_cfg = 10;
	else if (para->clk <= 933)
		rl_cfg = 12;
	else if (para->clk <= 1066)
		rl_cfg = 13;
	else if (para->clk <= 1200)
		rl_cfg = 15;
	else if (para->clk <= 1333)
		rl_cfg = 17;
	else if (para->clk <= 1466)
		rl_cfg = 19;
	else
		rl_cfg = 20;

	writel(0, MCTL_PHY(0x1080));
	clrsetbits_le32(MCTL_PHY(0x107c), 0x3f00, rl_cfg << 8);
	writel(0x221f2e40, MCTL_PHY(0x103c));
	clrsetbits_le32(MCTL_PHY(0x1080), 0xffff0000, 0x00320000);

	setbits_le32(MCTL_PHY(0x80), BIT(0));

	/* Trigger hardware RXEN gate training */
	writel(rank_mask | lane_mask, MCTL_PHY(0x1034));
	setbits_le32(MCTL_PHY(0x1034), BIT(24) | BIT(20));
	mctl_await_completion(MCTL_PHY(0x1034), BIT(31), BIT(31));

	status = readl(MCTL_PHY(0x1040)) >> (rank * 4);
	ok = (para->para2 & 0x1) ? ((status & 0x3) == 0) : ((status & 0xf) == 0);
	if (ok) {
		u32 d0 = readl(MCTL_PHY(0x10d0));
		u32 d1 = readl(MCTL_PHY(0x10d4));

		rxen_delay[rank][0] = (d0 >> 1) & 0xff;
		rxen_delay[rank][1] = (d0 >> 17) & 0xff;
		rxen_delay[rank][2] = (d1 >> 1) & 0xff;
		rxen_delay[rank][3] = (d1 >> 17) & 0xff;
	}

	/* Clean up training mode */
	clrbits_le32(MCTL_PHY(0x1034), BIT(24) | BIT(20));
	clrbits_le32(MCTL_PHY(0x80), BIT(0));
	clrbits_le32(MCTL_PHY(0x30), BIT(8) | BIT(0));
	clrbits_le32(MCTL_PHY(0x1034), ~0xfeeff0f0);
	clrbits_le32(MCTL_PHY(0x20), BIT(12));

	for (base = 0x4028; base < 0x8028; base += 0x1000)
		clrsetbits_le32(MCTL_PHY(base), 0x7f00, 0x300);

	return ok;
}

static unsigned long mctl_calc_dram_size(const struct dram_para *para)
{
	u32 cols = para->para1 & 0xf;
	u32 rows = (para->para1 >> 4) & 0xff;
	u32 banks = (para->para1 >> 12) & 0x3;
	u32 bg = (para->para1 >> 14) & 0x3;
	u32 ranks = (((para->para2 >> 12) & 0x7) == 1) ? 2 : 1;
	u32 width = (para->para2 & 0x1) ? 2 : 4;
	u32 shift = cols + rows + banks + bg;
	u64 size;

	if ((para->para2 & 0x1) && cols == 0)
		return 0;
	if (shift >= 64)
		return 0;

	size = (1ULL << shift) * width * ranks;
	if (size > ULONG_MAX)
		return ULONG_MAX;

	return (unsigned long)size;
}

unsigned long sunxi_dram_init(void)
{
	struct dram_para para = {
		.clk = CONFIG_DRAM_CLK,
		.dx_odt = CONFIG_DRAM_SUNXI_DX_ODT,
		.dx_dri = CONFIG_DRAM_SUNXI_DX_DRI,
		.ca_dri = CONFIG_DRAM_SUNXI_CA_DRI,
		.para0 = CONFIG_DRAM_SUNXI_PARA0,
		.para1 = CONFIG_DRAM_SUNXI_PARA1,
		.para2 = CONFIG_DRAM_SUNXI_PARA2,
		.mr0 = CONFIG_DRAM_SUNXI_MR0,
		.mr1 = CONFIG_DRAM_SUNXI_MR1,
		.mr2 = CONFIG_DRAM_SUNXI_MR2,
		.mr3 = CONFIG_DRAM_SUNXI_MR3,
		.mr4 = CONFIG_DRAM_SUNXI_MR4,
		.mr5 = CONFIG_DRAM_SUNXI_MR5,
		.mr6 = CONFIG_DRAM_SUNXI_MR6,
		.tpr6 = CONFIG_DRAM_SUNXI_TPR6,
		.tpr10 = CONFIG_DRAM_SUNXI_TPR10,
		.tpr11 = CONFIG_DRAM_SUNXI_TPR11,
		.tpr12 = CONFIG_DRAM_SUNXI_TPR12,
		.tpr13 = CONFIG_DRAM_SUNXI_TPR13,
		.tpr14 = CONFIG_DRAM_SUNXI_TPR14,
	};
	u8 rxen_delay[4][4] = { };
	int retries;
	bool cal_ok = false;

	if (para.tpr13 & BIT(4)) {
		clrbits_le32(T153_SYS_CFG_BASE + 0x160, BIT(1));
		writel(0x19220000, T153_SYS_CFG_BASE + 0x188);
		setbits_le32(T153_PRCM_VDD_SYS_REG, BIT(0));
		udelay(10);
	}

	mctl_sys_init(&para);
	mctl_com_set_bus_config(&para);
	mctl_com_init(&para);
	mctl_phy_init(&para, rxen_delay);
	mctl_dfi_init(&para);
	mctl_com_set_controller_after_phy();

	if (!(para.tpr14 & BIT(8))) {
		u32 nranks = (((para.para2 >> 12) & 0x7) == 1) ? 2 : 1;
		u32 rank;

		for (rank = 0; rank < nranks; rank++) {
			cal_ok = false;
			for (retries = 0; retries < 6; retries++) {
				cal_ok = mctl_phy_rxen_calibration(&para, rank,
								   rxen_delay);
				if (cal_ok)
					break;
			}
			if (!cal_ok)
				printf(" RXEN rank %u calibration failed!\n",
				       rank);
		}
	}

	mctl_phy_dbyte_delay_compensation(&para, rxen_delay);
	setbits_le32(T153_BUS_MASTER_EN_REG, BIT(31));
	udelay(10);

	if (!mctl_check_memory(CFG_SYS_SDRAM_BASE))
		return 0;

	return mctl_calc_dram_size(&para);
}
