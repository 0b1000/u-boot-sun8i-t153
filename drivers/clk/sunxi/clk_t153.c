// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/*
 * Copyright (C) 2024 Allwinner Technology Co., Ltd.
 */

#include <asm/io.h>
#include <clk-uclass.h>
#include <dm.h>
#include <errno.h>
#include <clk/sunxi.h>
#include <linux/bitops.h>
#include <linux/kernel.h>

#include <dt-bindings/clock/sun8i-t153-ccu.h>
#include <dt-bindings/reset/sun8i-t153-ccu.h>

static struct ccu_clk_gate t153_gates[] = {
	[CLK_APB0]			= GATE_DUMMY,
	[CLK_APB1]			= GATE_DUMMY,
	[CLK_APB_UART]			= GATE_DUMMY,

	[CLK_MBUS_BUS_GMAC0]		= GATE(0x5e0, BIT(11)),
	[CLK_MBUS_BUS_GMAC1]		= GATE(0x5e0, BIT(12)),

	[CLK_SMHC0]			= GATE(0xd00, BIT(31)),
	[CLK_BUS_SMHC0_AHB]		= GATE(0xd0c, BIT(0)),
	[CLK_SMHC1]			= GATE(0xd10, BIT(31)),
	[CLK_BUS_SMHC1_AHB]		= GATE(0xd1c, BIT(0)),
	[CLK_SMHC2]			= GATE(0xd20, BIT(31)),
	[CLK_BUS_SMHC2_AHB]		= GATE(0xd2c, BIT(0)),
	[CLK_SMHC3]			= GATE(0xd30, BIT(31)),
	[CLK_BUS_SMHC3_AHB]		= GATE(0xd3c, BIT(0)),

	[CLK_BUS_UART0_APB]		= GATE(0xe00, BIT(0)),
	[CLK_BUS_UART1_APB]		= GATE(0xe04, BIT(0)),
	[CLK_BUS_UART2_APB]		= GATE(0xe08, BIT(0)),
	[CLK_BUS_UART3_APB]		= GATE(0xe0c, BIT(0)),
	[CLK_BUS_UART4_APB]		= GATE(0xe10, BIT(0)),
	[CLK_BUS_UART5_APB]		= GATE(0xe14, BIT(0)),
	[CLK_BUS_UART6_APB]		= GATE(0xe18, BIT(0)),
	[CLK_BUS_UART7_APB]		= GATE(0xe20, BIT(0)),
	[CLK_BUS_UART8_APB]		= GATE(0xe24, BIT(0)),
	[CLK_BUS_UART9_APB]		= GATE(0xe28, BIT(0)),

	[CLK_BUS_TWI0_APB]		= GATE(0xe80, BIT(0)),
	[CLK_BUS_TWI1_APB]		= GATE(0xe84, BIT(0)),
	[CLK_BUS_TWI2_APB]		= GATE(0xe88, BIT(0)),
	[CLK_BUS_TWI3_APB]		= GATE(0xe8c, BIT(0)),
	[CLK_BUS_TWI4_APB]		= GATE(0xe90, BIT(0)),
	[CLK_BUS_TWI5_APB]		= GATE(0xe94, BIT(0)),

	[CLK_SPI0]			= GATE(0xf00, BIT(31)),
	[CLK_BUS_SPI0_AHB]		= GATE(0xf04, BIT(0)),
	[CLK_SPI1]			= GATE(0xf08, BIT(31)),
	[CLK_BUS_SPI1_AHB]		= GATE(0xf0c, BIT(0)),
	[CLK_SPI2]			= GATE(0xf10, BIT(31)),
	[CLK_BUS_SPI2_AHB]		= GATE(0xf14, BIT(0)),
	[CLK_SPI3]			= GATE(0xf20, BIT(31)),
	[CLK_BUS_SPI3_AHB]		= GATE(0xf24, BIT(0)),

	[CLK_BUS_USB0]			= GATE(0x1300, BIT(31)),
	[CLK_BUS_USB0_DEV_AHB]		= GATE(0x1304, BIT(8)),
	[CLK_BUS_USB0_EHCI_AHB]		= GATE(0x1304, BIT(4)),
	[CLK_BUS_USB0_OHCI_AHB]		= GATE(0x1304, BIT(0)),
	[CLK_BUS_USB1]			= GATE(0x1308, BIT(31)),
	[CLK_BUS_USB1_EHCI_AHB]		= GATE(0x130c, BIT(4)),
	[CLK_BUS_USB1_OHCI_AHB]		= GATE(0x130c, BIT(0)),
	[CLK_BUS_USB2P0_SYS_PHY_REF]	= GATE(0x1340, BIT(31)),
	[CLK_BUS_USB2P0_SYS_AHB]	= GATE(0x1344, BIT(0)),

	[CLK_GMAC0_PHY]			= GATE(0x1400, BIT(31)),
	[CLK_GMAC0_PTP_REF]		= GATE(0x1404, BIT(31)),
	[CLK_BUS_GMAC0_AHB]		= GATE(0x140c, BIT(0)),
	[CLK_GMAC1_PHY]			= GATE(0x1410, BIT(31)),
	[CLK_GMAC1_PTP_REF]		= GATE(0x1414, BIT(31)),
	[CLK_BUS_GMAC1_AHB]		= GATE(0x141c, BIT(0)),
};

static struct ccu_reset t153_resets[] = {
	[RST_BUS_SMHC0]			= RESET(0xd0c, BIT(16)),
	[RST_BUS_SMHC1]			= RESET(0xd1c, BIT(16)),
	[RST_BUS_SMHC2]			= RESET(0xd2c, BIT(16)),
	[RST_BUS_SMHC3]			= RESET(0xd3c, BIT(16)),

	[RST_BUS_UART0]			= RESET(0xe00, BIT(16)),
	[RST_BUS_UART1]			= RESET(0xe04, BIT(16)),
	[RST_BUS_UART2]			= RESET(0xe08, BIT(16)),
	[RST_BUS_UART3]			= RESET(0xe0c, BIT(16)),
	[RST_BUS_UART4]			= RESET(0xe10, BIT(16)),
	[RST_BUS_UART5]			= RESET(0xe14, BIT(16)),
	[RST_BUS_UART6]			= RESET(0xe18, BIT(16)),
	[RST_BUS_UART7]			= RESET(0xe20, BIT(16)),
	[RST_BUS_UART8]			= RESET(0xe24, BIT(16)),
	[RST_BUS_UART9]			= RESET(0xe28, BIT(16)),

	[RST_BUS_TWI0]			= RESET(0xe80, BIT(16)),
	[RST_BUS_TWI1]			= RESET(0xe84, BIT(16)),
	[RST_BUS_TWI2]			= RESET(0xe88, BIT(16)),
	[RST_BUS_TWI3]			= RESET(0xe8c, BIT(16)),
	[RST_BUS_TWI4]			= RESET(0xe90, BIT(16)),
	[RST_BUS_TWI5]			= RESET(0xe94, BIT(16)),

	[RST_BUS_SPI0]			= RESET(0xf04, BIT(16)),
	[RST_BUS_SPI1]			= RESET(0xf0c, BIT(16)),
	[RST_BUS_SPI2]			= RESET(0xf14, BIT(16)),
	[RST_BUS_SPI3]			= RESET(0xf24, BIT(16)),

	[RST_USB_0_DEV]			= RESET(0x1304, BIT(24)),
	[RST_USB_0_EHCI]		= RESET(0x1304, BIT(20)),
	[RST_USB_0_OHCI]		= RESET(0x1304, BIT(16)),
	[RST_USB_1_EHCI]		= RESET(0x130c, BIT(20)),
	[RST_USB_1_OHCI]		= RESET(0x130c, BIT(16)),
	[RST_USB_2P0_SYS]		= RESET(0x1344, BIT(16)),

	[RST_BUS_GMAC0_TOP_AHB]		= RESET(0x140c, BIT(18)),
	[RST_BUS_GMAC0_AXI]		= RESET(0x140c, BIT(17)),
	[RST_BUS_GMAC0_AHB]		= RESET(0x140c, BIT(16)),
	[RST_BUS_GMAC1_TOP_AHB]		= RESET(0x141c, BIT(18)),
	[RST_BUS_GMAC1_AXI]		= RESET(0x141c, BIT(17)),
	[RST_BUS_GMAC1_AHB]		= RESET(0x141c, BIT(16)),
};

static ulong t153_set_spi_rate(struct ccu_plat *plat, u32 off, ulong rate)
{
	u32 mux, n, m, best_n = 1, best_m = 1;
	ulong parent_rate, target_div, best_rate = 0;

	if (rate <= 24000000UL) {
		mux = 0; /* osc24M */
		parent_rate = 24000000UL;
	} else {
		mux = 3; /* pll-peri0-200m */
		parent_rate = 200000000UL;
	}

	target_div = DIV_ROUND_UP(parent_rate, rate);
	if (target_div >= 32UL * 32UL) {
		best_n = 32;
		best_m = 32;
		best_rate = parent_rate / (32UL * 32UL);
	} else {
		/* Match CCU_FEATURE_DUAL_DIV: rate = (parent / N) / M. */
		for (n = 1; n <= 32; n++) {
			ulong cur_rate;

			m = DIV_ROUND_UP(target_div, n);
			if (m > 32)
				continue;
			cur_rate = parent_rate / (n * m);
			if (cur_rate > best_rate) {
				best_rate = cur_rate;
				best_n = n;
				best_m = m;
				if (best_rate == rate)
					break;
			}
		}
	}

	clrsetbits_le32(plat->base + off,
			GENMASK(26, 24) | GENMASK(12, 8) | GENMASK(4, 0),
			(mux << 24) | ((best_n - 1) << 8) | (best_m - 1));

	return best_rate;
}

static ulong t153_ccu_set_rate(struct ccu_plat *plat, unsigned long id,
			       ulong rate)
{
	u32 off, div;

	switch (id) {
	case CLK_GMAC0_PHY:
		off = 0x1400;
		break;
	case CLK_GMAC1_PHY:
		off = 0x1410;
		break;
	case CLK_SPI0:
		if (!rate)
			return -EINVAL;
		return t153_set_spi_rate(plat, 0xf00, rate);
	default:
		return -ENOSYS;
	}

	if (!rate)
		return -EINVAL;

	/* Both GMAC PHY clocks are divided from fixed pll-peri0-150m. */
	div = DIV_ROUND_UP(150000000UL, rate);
	div = clamp_val(div, 1U, 32U);
	clrsetbits_le32(plat->base + off, GENMASK(4, 0), div - 1);

	return 150000000UL / div;
}

const struct ccu_desc t153_ccu_desc = {
	.gates = t153_gates,
	.resets = t153_resets,
	.num_gates = ARRAY_SIZE(t153_gates),
	.num_resets = ARRAY_SIZE(t153_resets),
	.set_rate = t153_ccu_set_rate,
};
