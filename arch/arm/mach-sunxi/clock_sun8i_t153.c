// SPDX-License-Identifier: GPL-2.0+
/*
 * Allwinner T153 (sun8i-t153) early SPL clock initialization
 *
 * Copyright (C) 2026 Allwinner T153 Mainline Contributors
 */

#include <asm/io.h>
#include <asm/arch/cpu.h>
#include <asm/arch/clock.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#define T153_CPUX_CFG_BASE		0x08140000
#define CCU_T153_CPU_CLK_REG		0x0018
#define CCU_T153_CPU_CLK_DIV_REG	0x0020
#define CCU_T153_PLL_PERI0_REG		0x00a0
#define CCU_T153_PLL_CPU_REG		0x0340
#define CCU_T153_AHB_CFG		0x0500
#define CCU_T153_APB0_CFG		0x0510
#define CCU_T153_APB1_CFG		0x0518
#define CCU_T153_APB_UART_CFG		0x0538
#define CCU_T153_UART0_BGR		0x0e00
#define CCU_T153_TWI0_BGR		0x0e80

#define T153_CPU_CLK_SRC_MASK		GENMASK(26, 24)
#define T153_CPU_CLK_SRC_OSC24M		(0 << 24)
#define T153_CPU_CLK_SRC_PLL_CPU	(3 << 24)

/* PLL_PERI0: 24MHz * 100 = 2400MHz, 2x=/2 (1200MHz), 800M=/3, 480M=/5 */
#define T153_PLL_PERI0_DEFAULT		0xe8216310
/* AHB = PLL_PERI0_600M / 3 = 200MHz */
#define T153_AHB_DEFAULT		0x03000002
/* APB0/APB1 = PLL_PERI0_600M / 6 = 100MHz */
#define T153_APB_DEFAULT		0x03000005

#ifdef CONFIG_XPL_BUILD
void clock_set_pll1(unsigned int clk)
{
	void *const ccm = (void *)SUNXI_CCM_BASE;
	void *const cpux = (void *)T153_CPUX_CFG_BASE;
	u32 val, n;

	/* Do not support clocks < 480MHz without post-divider */
	if (clk < 480000000)
		clk = 480000000;

	n = clk / 24000000;

	/* Switch CPU clock source to 24MHz OSC while changing PLL_CPU */
	clrsetbits_le32(cpux + CCU_T153_CPU_CLK_REG,
			T153_CPU_CLK_SRC_MASK, T153_CPU_CLK_SRC_OSC24M);
	udelay(20);

	val = readl(ccm + CCU_T153_PLL_CPU_REG);
	val &= ~(CCM_PLL_LOCK_EN | CCM_PLL_OUT_EN | GENMASK(15, 8));
	val |= (n << 8) | CCM_PLL_CTRL_EN | CCM_PLL_LDO_EN;
	writel(val, ccm + CCU_T153_PLL_CPU_REG);
	udelay(10);

	val |= CCM_PLL_LOCK_EN;
	writel(val, ccm + CCU_T153_PLL_CPU_REG);

	while (!(readl(ccm + CCU_T153_PLL_CPU_REG) & CCM_PLL_LOCK))
		;
	udelay(20);

	setbits_le32(ccm + CCU_T153_PLL_CPU_REG, CCM_PLL_OUT_EN);

	/* Set AXI div=/2 before switching CPU clock source to PLL_CPU */
	clrsetbits_le32(cpux + CCU_T153_CPU_CLK_DIV_REG, 0x30003, 0x1);
	udelay(10);

	clrsetbits_le32(cpux + CCU_T153_CPU_CLK_REG,
			T153_CPU_CLK_SRC_MASK, T153_CPU_CLK_SRC_PLL_CPU);
	udelay(10);
}

void clock_init_safe(void)
{
	void *const ccm = (void *)SUNXI_CCM_BASE;

	clock_set_pll1(600000000);

	/* Configure PLL_PERI0 to 2400MHz (600MHz / 800MHz / 480MHz outputs) */
	writel(T153_PLL_PERI0_DEFAULT & ~CCM_PLL_LOCK_EN,
	       ccm + CCU_T153_PLL_PERI0_REG);
	udelay(10);
	writel(T153_PLL_PERI0_DEFAULT, ccm + CCU_T153_PLL_PERI0_REG);
	while (!(readl(ccm + CCU_T153_PLL_PERI0_REG) & CCM_PLL_LOCK))
		;
	udelay(20);

	writel(T153_AHB_DEFAULT, ccm + CCU_T153_AHB_CFG);
	writel(T153_APB_DEFAULT, ccm + CCU_T153_APB0_CFG);
	writel(T153_APB_DEFAULT, ccm + CCU_T153_APB1_CFG);
}

void clock_init_uart(void)
{
	void *const ccm = (void *)SUNXI_CCM_BASE;
	u32 reg = CCU_T153_UART0_BGR + (CONFIG_CONS_INDEX - 1) * 4;

	/* Route APB_UART from 24MHz OSC24M (/1) to match CFG_SYS_NS16550_CLK */
	writel(0, ccm + CCU_T153_APB_UART_CFG);

	/* Open bus clock gate and deassert reset for console UART */
	setbits_le32(ccm + reg, BIT(GATE_SHIFT) | BIT(RESET_SHIFT));
}

int clock_twi_onoff(int port, int state)
{
	void *const ccm = (void *)SUNXI_CCM_BASE;
	u32 reg = CCU_T153_TWI0_BGR + port * 4;

	if (state)
		setbits_le32(ccm + reg, BIT(GATE_SHIFT) | BIT(RESET_SHIFT));
	else
		clrbits_le32(ccm + reg, BIT(GATE_SHIFT) | BIT(RESET_SHIFT));

	return 0;
}
#endif /* CONFIG_XPL_BUILD */

/* PLL_PERI0 600MHz clock, used by the MMC driver */
unsigned int clock_get_pll6(void)
{
	void *const ccm = (void *)SUNXI_CCM_BASE;
	u32 rval = readl(ccm + CCU_T153_PLL_PERI0_REG);
	int n = ((rval >> 8) & 0xff) + 1;
	int div1 = ((rval >> 16) & 0x7) + 1;

	return 24000000U * n / 2 / div1;
}
