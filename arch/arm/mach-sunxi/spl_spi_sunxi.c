// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2016 Siarhei Siamashka <siarhei.siamashka@gmail.com>
 */

#include <image.h>
#include <log.h>
#include <spl.h>
#include <asm/arch/spl.h>
#include <asm/arch/sys_proto.h>
#include <asm/gpio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/libfdt.h>
#include <sunxi_gpio.h>

#ifdef CONFIG_SPL_OS_BOOT
#error CONFIG_SPL_OS_BOOT is not supported yet
#endif

/*
 * This is a very simple U-Boot image loading implementation, trying to
 * replicate what the boot ROM is doing when loading the SPL. Because we
 * know the exact pins where the SPI Flash is connected and also know
 * that the Read Data Bytes (03h) command is supported, the hardware
 * configuration is very simple and we don't need the extra flexibility
 * of the SPI framework. Moreover, we rely on the default settings of
 * the SPI controler hardware registers and only adjust what needs to
 * be changed. This is good for the code size and this implementation
 * adds less than 400 bytes to the SPL.
 *
 * There are two variants of the SPI controller in Allwinner SoCs:
 * A10/A13/A20 (sun4i variant) and everything else (sun6i variant).
 * Both of them are supported.
 *
 * The pin mixing part is SoC specific and only A10/A13/A20/H3/A64 are
 * supported at the moment.
 */

/*****************************************************************************/
/* SUN4I variant of the SPI controller                                       */
/*****************************************************************************/

#define SUN4I_SPI0_CCTL             0x1C
#define SUN4I_SPI0_CTL              0x08
#define SUN4I_SPI0_RX               0x00
#define SUN4I_SPI0_TX               0x04
#define SUN4I_SPI0_FIFO_STA         0x28
#define SUN4I_SPI0_BC               0x20
#define SUN4I_SPI0_TC               0x24

#define SUN4I_CTL_ENABLE            BIT(0)
#define SUN4I_CTL_MASTER            BIT(1)
#define SUN4I_CTL_TF_RST            BIT(8)
#define SUN4I_CTL_RF_RST            BIT(9)
#define SUN4I_CTL_XCH               BIT(10)

/*****************************************************************************/
/* SUN6I variant of the SPI controller                                       */
/*****************************************************************************/

#define SUN6I_SPI0_CCTL             0x24
#define SUN6I_SPI0_GCR              0x04
#define SUN6I_SPI0_TCR              0x08
#define SUN6I_SPI0_FCR              0x18
#define SUN6I_SPI0_FIFO_STA         0x1C
#define SUN6I_SPI0_MBC              0x30
#define SUN6I_SPI0_MTC              0x34
#define SUN6I_SPI0_BCC              0x38
#define SUN6I_SPI0_TXD              0x200
#define SUN6I_SPI0_RXD              0x300

#define SUN6I_CTL_ENABLE            BIT(0)
#define SUN6I_CTL_MASTER            BIT(1)
#define SUN6I_CTL_MODE_SEL          BIT(2)
#define SUN6I_CTL_TP                BIT(7)
#define SUN6I_CTL_SRST              BIT(31)
#define SUN6I_TCR_SPOL              BIT(2)
#define SUN6I_TCR_SS_OWNER          BIT(6)
#define SUN6I_TCR_SS_LEVEL          BIT(7)
#define SUN6I_TCR_DHB               BIT(8)
#define SUN6I_TCR_SDM               BIT(13)
#define SUN6I_TCR_XCH               BIT(31)
#define SUN6I_FCR_RF_RST            BIT(15)
#define SUN6I_FCR_TF_RST            BIT(31)

/*****************************************************************************/

#if IS_ENABLED(CONFIG_SUN50I_GEN_H6)
#define CCM_BASE                    0x03001000
#elif IS_ENABLED(CONFIG_MACH_SUN8I_T153)
#define CCM_BASE                    0x02002000
#elif IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2)
#define CCM_BASE                    0x02001000
#else
#define CCM_BASE                    0x01C20000
#endif

#define CCM_AHB_GATING0             (CCM_BASE + 0x60)
#if IS_ENABLED(CONFIG_MACH_SUN8I_T153)
#define CCM_H6_SPI_BGR_REG          (CCM_BASE + 0xf04)
#define CCM_SPI0_CLK                (CCM_BASE + 0xf00)
#elif IS_ENABLED(CONFIG_SUN50I_GEN_H6) || IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2)
#define CCM_H6_SPI_BGR_REG          (CCM_BASE + 0x96c)
#define CCM_SPI0_CLK                (CCM_BASE + 0x940)
#else
#define CCM_H6_SPI_BGR_REG          (CCM_BASE + 0x96c)
#define CCM_SPI0_CLK                (CCM_BASE + 0xA0)
#endif
#define SUN6I_BUS_SOFT_RST_REG0     (CCM_BASE + 0x2C0)

#define AHB_RESET_SPI0_SHIFT        20
#define AHB_GATE_OFFSET_SPI0        20

#define SPI0_CLK_DIV_BY_2           0x1000
#define SPI0_CLK_DIV_BY_4           0x1001
#define SPI0_CLK_DIV_BY_32          0x100f

/*****************************************************************************/

/*
 * Allwinner A10/A20 SoCs were using pins PC0,PC1,PC2,PC23 for booting
 * from SPI Flash, later SoCs are using pins PC0,PC1,PC2,PC3.
 * Newer SoCs are all over the place.
 */
static void spi0_pinmux_setup(unsigned int pin_function)
{
	const u16 spi0_pc_pins[4] = {
#if IS_ENABLED(CONFIG_MACH_SUN8I_R528)
		SUNXI_GPC(2), SUNXI_GPC(3), SUNXI_GPC(4), SUNXI_GPC(5)
#elif IS_ENABLED(CONFIG_MACH_SUN55I_A523)
		SUNXI_GPC(2), SUNXI_GPC(3), SUNXI_GPC(4), SUNXI_GPC(12)
#elif IS_ENABLED(CONFIG_MACH_SUN50I_H616)
		SUNXI_GPC(0), SUNXI_GPC(2), SUNXI_GPC(3), SUNXI_GPC(4)
#elif IS_ENABLED(CONFIG_MACH_SUN50I_H6)
		SUNXI_GPC(0), SUNXI_GPC(2), SUNXI_GPC(3), SUNXI_GPC(5)
#elif IS_ENABLED(CONFIG_MACH_SUN4I) || IS_ENABLED(CONFIG_MACH_SUN7I) || \
      IS_ENABLED(CONFIG_MACH_SUN8I_R40)
		SUNXI_GPC(0), SUNXI_GPC(1), SUNXI_GPC(2), SUNXI_GPC(23)
#else
		SUNXI_GPC(0), SUNXI_GPC(1), SUNXI_GPC(2), SUNXI_GPC(3)
#endif
	};

	for (int i = 0; i < 4; i++)
		sunxi_gpio_set_cfgpin(spi0_pc_pins[i], pin_function);

	if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
		sunxi_gpio_set_cfgpin(SUNXI_GPC(4), pin_function);
		sunxi_gpio_set_cfgpin(SUNXI_GPC(5), pin_function);
		if (pin_function != SUNXI_GPIO_DISABLE) {
			sunxi_gpio_set_drv(SUNXI_GPC(0), 3);
			sunxi_gpio_set_pull(SUNXI_GPC(1), SUNXI_GPIO_PULL_UP);
			sunxi_gpio_set_pull(SUNXI_GPC(4), SUNXI_GPIO_PULL_UP);
			sunxi_gpio_set_pull(SUNXI_GPC(5), SUNXI_GPIO_PULL_UP);
		}
	}
}

static bool is_sun6i_gen_spi(void)
{
	return IS_ENABLED(CONFIG_SUNXI_GEN_SUN6I) ||
	       IS_ENABLED(CONFIG_SUN50I_GEN_H6) ||
	       IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2) ||
	       IS_ENABLED(CONFIG_MACH_SUN8I_V3S);
}

static uintptr_t spi0_base_address(void)
{
	if (IS_ENABLED(CONFIG_MACH_SUN8I_R40))
		return 0x01C05000;

	if (IS_ENABLED(CONFIG_SUN50I_GEN_H6))
		return 0x05010000;

	if (IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2))
		return 0x04025000;

	if (!is_sun6i_gen_spi() ||
	    IS_ENABLED(CONFIG_MACH_SUNIV))
		return 0x01C05000;

	return 0x01C68000;
}

/*
 * Setup 6 MHz from OSC24M (because the BROM is doing the same).
 */
static void spi0_enable_clock(void)
{
	uintptr_t base = spi0_base_address();

	/* Deassert SPI0 reset on SUN6I */
	if (IS_ENABLED(CONFIG_SUN50I_GEN_H6) ||
	    IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2)) {
		if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
			clrbits_le32(CCM_H6_SPI_BGR_REG, (1U << 16) | 0x1);
			udelay(10);
		}
		setbits_le32(CCM_H6_SPI_BGR_REG, (1U << 16) | 0x1);
	} else if (is_sun6i_gen_spi())
		setbits_le32(SUN6I_BUS_SOFT_RST_REG0,
			     (1 << AHB_RESET_SPI0_SHIFT));

	/* Open the SPI0 gate */
	if (!IS_ENABLED(CONFIG_SUN50I_GEN_H6) &&
	    !IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2))
		setbits_le32(CCM_AHB_GATING0, (1 << AHB_GATE_OFFSET_SPI0));

	if (IS_ENABLED(CONFIG_MACH_SUNIV)) {
		/* Divide by 32, clock source is AHB clock 200MHz */
		writel(SPI0_CLK_DIV_BY_32, base + SUN6I_SPI0_CCTL);
	} else if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
		/* 100 MHz from pll-peri0-200m (mux=3) / 2 (M=1) */
		writel(BIT(31) | (3 << 24) | 1, CCM_SPI0_CLK);
	} else {
		/* New SoCs do not have a clock divider inside */
		if (!IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2)) {
			/* Divide by 4 */
			writel(SPI0_CLK_DIV_BY_4,
			       base + (is_sun6i_gen_spi() ? SUN6I_SPI0_CCTL :
			       SUN4I_SPI0_CCTL));
		}

		/* 24MHz from OSC24M */
		writel((1 << 31), CCM_SPI0_CLK);
	}

	if (is_sun6i_gen_spi()) {
		/* Enable SPI in the master mode and do a soft reset */
		setbits_le32(base + SUN6I_SPI0_GCR, SUN6I_CTL_MASTER |
			     SUN6I_CTL_ENABLE |
			     (IS_ENABLED(CONFIG_MACH_SUN8I_T153) ?
			      SUN6I_CTL_TP | SUN6I_CTL_MODE_SEL : 0) |
			     SUN6I_CTL_SRST);
		/* Wait for completion */
		if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
			int timeout = 1000;

			while ((readl(base + SUN6I_SPI0_GCR) &
				SUN6I_CTL_SRST) && --timeout > 0)
				udelay(1);
			if (!timeout)
				return;
		} else {
			while (readl(base + SUN6I_SPI0_GCR) & SUN6I_CTL_SRST)
				;
		}

		if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
			writel(SUN6I_CTL_MASTER | SUN6I_CTL_ENABLE |
			       SUN6I_CTL_TP | SUN6I_CTL_MODE_SEL,
			       base + SUN6I_SPI0_GCR);
			/* Reset TX/RX FIFOs */
			setbits_le32(base + SUN6I_SPI0_FCR,
				     SUN6I_FCR_TF_RST | SUN6I_FCR_RF_RST);
		}

		/*
		 * For new SoCs we should configure sample mode depending on
		 * input clock. As 24MHz from OSC24M is used, we could use
		 * normal sample mode by setting SDM bit in the TCR register.
		 * On T153, new sample mode at 100 MHz uses SDM=0, SDC=0,
		 * SDC1=0 with manual CS0 (deasserted high) and DHB enabled.
		 */
		if (IS_ENABLED(CONFIG_MACH_SUN8I_T153))
			writel(SUN6I_TCR_DHB | SUN6I_TCR_SS_OWNER |
			       SUN6I_TCR_SS_LEVEL | SUN6I_TCR_SPOL,
			       base + SUN6I_SPI0_TCR);
		else if (IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2))
			setbits_le32(base + SUN6I_SPI0_TCR, SUN6I_TCR_SDM);
	} else {
		/* Enable SPI in the master mode and reset FIFO */
		setbits_le32(base + SUN4I_SPI0_CTL, SUN4I_CTL_MASTER |
						    SUN4I_CTL_ENABLE |
						    SUN4I_CTL_TF_RST |
						    SUN4I_CTL_RF_RST);
	}
}

static void spi0_disable_clock(void)
{
	uintptr_t base = spi0_base_address();

	/* Disable the SPI0 controller */
	if (is_sun6i_gen_spi())
		clrbits_le32(base + SUN6I_SPI0_GCR, SUN6I_CTL_MASTER |
					     SUN6I_CTL_ENABLE);
	else
		clrbits_le32(base + SUN4I_SPI0_CTL, SUN4I_CTL_MASTER |
					     SUN4I_CTL_ENABLE);

	/* Disable the SPI0 clock */
	if (!IS_ENABLED(CONFIG_MACH_SUNIV))
		writel(0, CCM_SPI0_CLK);

	/* Close the SPI0 gate */
	if (!IS_ENABLED(CONFIG_SUN50I_GEN_H6) &&
	    !IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2))
		clrbits_le32(CCM_AHB_GATING0, (1 << AHB_GATE_OFFSET_SPI0));

	/* Assert SPI0 reset on SUN6I */
	if (IS_ENABLED(CONFIG_SUN50I_GEN_H6) ||
	    IS_ENABLED(CONFIG_SUNXI_GEN_NCAT2))
		clrbits_le32(CCM_H6_SPI_BGR_REG, (1U << 16) | 0x1);
	else if (is_sun6i_gen_spi())
		clrbits_le32(SUN6I_BUS_SOFT_RST_REG0,
			     (1 << AHB_RESET_SPI0_SHIFT));
}

static void spi0_init(void)
{
	unsigned int pin_function = SUNXI_GPC_SPI0;

	if (IS_ENABLED(CONFIG_MACH_SUN50I) ||
	    IS_ENABLED(CONFIG_SUN50I_GEN_H6) ||
	    IS_ENABLED(CONFIG_MACH_SUN55I_A523))
		pin_function = SUN50I_GPC_SPI0;
	else if (IS_ENABLED(CONFIG_MACH_SUNIV) ||
		 IS_ENABLED(CONFIG_MACH_SUN8I_R528))
		pin_function = SUNIV_GPC_SPI0;

	spi0_pinmux_setup(pin_function);
	spi0_enable_clock();
}

static void spi0_deinit(void)
{
	/* New SoCs can disable pins, older could only set them as input */
	unsigned int pin_function = SUNXI_GPIO_INPUT;

	if (is_sun6i_gen_spi())
		pin_function = SUNXI_GPIO_DISABLE;

	spi0_disable_clock();
	spi0_pinmux_setup(pin_function);
}

/*****************************************************************************/

#define SPI_READ_MAX_SIZE 60 /* FIFO size, minus 4 bytes of the header */
#define SPI_NAND_PAGE_SIZE 2048
#define SPI_NAND_PAGES_PER_BLOCK 64
#define SPI_NAND_MAX_BAD_BLOCKS 16

#if IS_ENABLED(CONFIG_SPL_SPI_SUNXI_NAND)
/*
 * Lightweight SPI-NAND reader for SPL cold boot.
 * Assumes 2048-byte pages, 128 KiB (64-page) erase blocks, and GD5F-compatible
 * status register 0xC0 ECC bits [5:4] (0b10 = uncorrectable).
 */
static u32 spi_nand_skip_pages;
static u32 spi_nand_skipped_blks;
static u32 spi_nand_last_good_blk = ~0U;
static u32 spi_nand_last_page = ~0U;

static void spi0_nand_reset_state(void)
{
	spi_nand_skip_pages = 0;
	spi_nand_skipped_blks = 0;
	spi_nand_last_good_blk = ~0U;
	spi_nand_last_page = ~0U;
}
static int spi0_xfer_sun6i(uintptr_t base, const u8 *tx, u32 tx_len,
			   u8 *rx, u32 rx_len)
{
	u32 total = tx_len + rx_len;
	u32 i;
	int timeout;
	int ret = 0;

	/* Reset TX/RX FIFOs and wait for completion */
	setbits_le32(base + SUN6I_SPI0_FCR,
		     SUN6I_FCR_TF_RST | SUN6I_FCR_RF_RST);
	timeout = 10000;
	while ((readl(base + SUN6I_SPI0_FCR) &
		(SUN6I_FCR_TF_RST | SUN6I_FCR_RF_RST)) && --timeout > 0)
		;
	if (!timeout)
		return -ETIMEDOUT;

	/* Assert CS0 low */
	clrbits_le32(base + SUN6I_SPI0_TCR, SUN6I_TCR_SS_LEVEL);

	if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
		u32 rem = rx_len;

		/* Half-duplex burst with DHB enabled (discards header RX) */
		writel(total, base + SUN6I_SPI0_MBC);
		writel(tx_len, base + SUN6I_SPI0_MTC);
		writel(tx_len, base + SUN6I_SPI0_BCC);

		for (i = 0; i < tx_len; i++)
			writeb(tx[i], base + SUN6I_SPI0_TXD);

		setbits_le32(base + SUN6I_SPI0_TCR, SUN6I_TCR_XCH);

		timeout = 1000000;
		while (rem) {
			u32 cnt = readl(base + SUN6I_SPI0_FIFO_STA) & 0xff;

			if (!cnt) {
				if (--timeout <= 0) {
					ret = -ETIMEDOUT;
					goto out;
				}
				continue;
			}
			cnt = min(cnt, rem);
			if (IS_ALIGNED((unsigned long)rx, 4) && cnt >= 4) {
				u32 words = cnt / 4;

				readsl(base + SUN6I_SPI0_RXD, rx, words);
				rx += words * 4;
				rem -= words * 4;
			} else {
				readsb(base + SUN6I_SPI0_RXD, rx, cnt);
				rx += cnt;
				rem -= cnt;
			}
		}

		timeout = 100000;
		while ((readl(base + SUN6I_SPI0_TCR) & SUN6I_TCR_XCH) &&
		       --timeout > 0)
			;
		if (!timeout)
			ret = -ETIMEDOUT;
	} else {
		/* Full-duplex transfer matching drivers/spi/spi-sunxi.c */
		writel(total, base + SUN6I_SPI0_MBC);
		writel(total, base + SUN6I_SPI0_MTC);
		writel(total, base + SUN6I_SPI0_BCC);

		for (i = 0; i < tx_len; i++)
			writeb(tx[i], base + SUN6I_SPI0_TXD);
		for (i = 0; i < rx_len; i++)
			writeb(0x00, base + SUN6I_SPI0_TXD);

		setbits_le32(base + SUN6I_SPI0_TCR, SUN6I_TCR_XCH);

		timeout = 100000;
		while ((readl(base + SUN6I_SPI0_TCR) & SUN6I_TCR_XCH) &&
		       --timeout > 0)
			;
		if (!timeout) {
			ret = -ETIMEDOUT;
			goto out;
		}

		timeout = 100000;
		while (((readl(base + SUN6I_SPI0_FIFO_STA) & 0xff) < total) &&
		       --timeout > 0)
			;
		if (!timeout) {
			ret = -ETIMEDOUT;
			goto out;
		}

		for (i = 0; i < tx_len; i++)
			readb(base + SUN6I_SPI0_RXD);

		for (i = 0; i < rx_len; i++)
			rx[i] = readb(base + SUN6I_SPI0_RXD);
	}

out:
	/* Deassert CS0 high */
	setbits_le32(base + SUN6I_SPI0_TCR, SUN6I_TCR_SS_LEVEL);

	udelay(1);

	return ret;
}

static int spi0_nand_load_page(uintptr_t base, u32 page)
{
	u8 cmd[4] = { 0x13, (u8)(page >> 16), (u8)(page >> 8), (u8)page };
	u8 feat_cmd[2] = { 0x0f, 0xc0 };
	u8 status = 1;
	int tries = 10000;
	int ret;

	ret = spi0_xfer_sun6i(base, cmd, sizeof(cmd), NULL, 0);
	if (ret)
		return ret;

	/* Poll Get Feature (0x0F, reg 0xC0) until OIP (bit 0) clears */
	while ((status & 0x01) && --tries > 0) {
		ret = spi0_xfer_sun6i(base, feat_cmd, sizeof(feat_cmd),
				      &status, 1);
		if (ret)
			return ret;
	}
	if (status & 0x01)
		return -ETIMEDOUT;

	/* Check GD5F ECC status bits [5:4]: 0b10 indicates uncorrectable error */
	if ((status & 0x30) == 0x20)
		return -EBADMSG;

	return 0;
}

static int spi0_nand_check_bbm(uintptr_t base, u32 blk, bool *bad)
{
	u8 bbm_cmd[4] = { 0x03, (u8)(SPI_NAND_PAGE_SIZE >> 8),
			  (u8)SPI_NAND_PAGE_SIZE, 0x00 };
	u32 start_page = blk * SPI_NAND_PAGES_PER_BLOCK;
	u8 bbm;
	int ret;

	ret = spi0_nand_load_page(base, start_page);
	if (ret)
		return ret;

	/* Check factory bad block marker (OOB byte 0) on block start page */
	ret = spi0_xfer_sun6i(base, bbm_cmd, sizeof(bbm_cmd), &bbm, 1);
	if (ret)
		return ret;

	*bad = (bbm != 0xff);
	return 0;
}

static int spi0_nand_read_data(void *buf, u32 addr, u32 len)
{
	uintptr_t base = spi0_base_address();
	u8 *buf8 = buf;
	int ret;

	while (len > 0) {
		u32 page = (addr / SPI_NAND_PAGE_SIZE) + spi_nand_skip_pages;
		u32 col = addr % SPI_NAND_PAGE_SIZE;
		u32 chunk = min_t(u32, len, SPI_NAND_PAGE_SIZE - col);
		u32 blk = page / SPI_NAND_PAGES_PER_BLOCK;
		u8 cmd[4];

		if (!IS_ENABLED(CONFIG_MACH_SUN8I_T153) &&
		    chunk > SPI_READ_MAX_SIZE)
			chunk = SPI_READ_MAX_SIZE;

		/* Always verify BBM at block start, even when starting mid-block */
		while (blk != spi_nand_last_good_blk) {
			bool bad = false;

			ret = spi0_nand_check_bbm(base, blk, &bad);
			if (ret)
				return ret;
			if (!bad) {
				spi_nand_last_good_blk = blk;
				spi_nand_last_page = blk *
						     SPI_NAND_PAGES_PER_BLOCK;
				break;
			}
			if (++spi_nand_skipped_blks > SPI_NAND_MAX_BAD_BLOCKS)
				return -EIO;
			spi_nand_skip_pages += SPI_NAND_PAGES_PER_BLOCK;
			page += SPI_NAND_PAGES_PER_BLOCK;
			blk++;
		}

		if (page != spi_nand_last_page) {
			ret = spi0_nand_load_page(base, page);
			if (ret)
				return ret;
			spi_nand_last_page = page;
		}

		cmd[0] = 0x03;
		cmd[1] = (u8)(col >> 8);
		cmd[2] = (u8)col;
		cmd[3] = 0x00; /* dummy byte */
		ret = spi0_xfer_sun6i(base, cmd, sizeof(cmd), buf8, chunk);
		if (ret)
			return ret;

		len -= chunk;
		buf8 += chunk;
		addr += chunk;
	}

	return 0;
}
#endif

static void sunxi_spi0_read_data(u8 *buf, u32 addr, u32 bufsize,
				 ulong spi_ctl_reg,
				 ulong spi_ctl_xch_bitmask,
				 ulong spi_fifo_reg,
				 ulong spi_tx_reg,
				 ulong spi_rx_reg,
				 ulong spi_bc_reg,
				 ulong spi_tc_reg,
				 ulong spi_bcc_reg)
{
	writel(4 + bufsize, spi_bc_reg); /* Burst counter (total bytes) */
	writel(4, spi_tc_reg);           /* Transfer counter (bytes to send) */
	if (spi_bcc_reg)
		writel(4, spi_bcc_reg);  /* SUN6I also needs this */

	/* Send the Read Data Bytes (03h) command header */
	writeb(0x03, spi_tx_reg);
	writeb((u8)(addr >> 16), spi_tx_reg);
	writeb((u8)(addr >> 8), spi_tx_reg);
	writeb((u8)(addr), spi_tx_reg);

	/* Start the data transfer */
	setbits_le32(spi_ctl_reg, spi_ctl_xch_bitmask);

	/* Wait until everything is received in the RX FIFO */
	while ((readl(spi_fifo_reg) & 0x7F) < 4 + bufsize)
		;

	/* Skip 4 bytes */
	readl(spi_rx_reg);

	/* Read the data */
	while (bufsize-- > 0)
		*buf++ = readb(spi_rx_reg);

	/* tSHSL time is up to 100 ns in various SPI flash datasheets */
	udelay(1);
}

static int spi0_read_data(void *buf, u32 addr, u32 len)
{
	u8 *buf8 = buf;
	u32 chunk_len;
	uintptr_t base = spi0_base_address();

#if IS_ENABLED(CONFIG_SPL_SPI_SUNXI_NAND)
	if (is_sun6i_gen_spi())
		return spi0_nand_read_data(buf, addr, len);
#endif

	while (len > 0) {
		chunk_len = len;
		if (chunk_len > SPI_READ_MAX_SIZE)
			chunk_len = SPI_READ_MAX_SIZE;

		if (is_sun6i_gen_spi()) {
			sunxi_spi0_read_data(buf8, addr, chunk_len,
					     base + SUN6I_SPI0_TCR,
					     SUN6I_TCR_XCH,
					     base + SUN6I_SPI0_FIFO_STA,
					     base + SUN6I_SPI0_TXD,
					     base + SUN6I_SPI0_RXD,
					     base + SUN6I_SPI0_MBC,
					     base + SUN6I_SPI0_MTC,
					     base + SUN6I_SPI0_BCC);
		} else {
			sunxi_spi0_read_data(buf8, addr, chunk_len,
					     base + SUN4I_SPI0_CTL,
					     SUN4I_CTL_XCH,
					     base + SUN4I_SPI0_FIFO_STA,
					     base + SUN4I_SPI0_TX,
					     base + SUN4I_SPI0_RX,
					     base + SUN4I_SPI0_BC,
					     base + SUN4I_SPI0_TC,
					     0);
		}

		len  -= chunk_len;
		buf8 += chunk_len;
		addr += chunk_len;
	}

	return 0;
}

static ulong spi_load_read(struct spl_load_info *load, ulong sector,
			   ulong count, void *buf)
{
	if (spi0_read_data(buf, sector, count))
		return 0;

	return count;
}

/*****************************************************************************/

static int spl_spi_load_image(struct spl_image_info *spl_image,
			      struct spl_boot_device *bootdev)
{
	int ret = 0;
	struct legacy_img_hdr *header;
	u32 sram_hdr[16];
	uint32_t load_offset = sunxi_get_spl_size();

	header = (struct legacy_img_hdr *)CONFIG_TEXT_BASE;
	load_offset = max_t(uint32_t, load_offset, CONFIG_SYS_SPI_U_BOOT_OFFS);

	spi0_init();
#if IS_ENABLED(CONFIG_SPL_SPI_SUNXI_NAND)
	spi0_nand_reset_state();
#endif

	ret = spi0_read_data(sram_hdr, load_offset, sizeof(sram_hdr));
	if (ret)
		goto out_deinit;
	memcpy(header, sram_hdr, sizeof(sram_hdr));

	if (IS_ENABLED(CONFIG_SPL_LOAD_FIT) &&
	    image_get_magic(header) == FDT_MAGIC) {
		struct spl_load_info load;

		debug("Found FIT image\n");
		spl_load_init(&load, spi_load_read, NULL, 1);
		ret = spl_load_simple_fit(spl_image, &load,
					  load_offset, header);
	} else if (IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
		ret = -EINVAL;
	} else {
		ret = spl_parse_image_header(spl_image, bootdev, header);
		if (ret) {
			spi0_deinit();
			return ret;
		}

		ret = spi0_read_data((void *)spl_image->load_addr,
				     load_offset, spl_image->size);
	}

out_deinit:
	spi0_deinit();

	/*
	 * On T153 SPI-NAND cold boot, spl_boot_device() only supplies
	 * BOOT_DEVICE_SPI with no fallback FEL entry in the boot list, so
	 * jump directly back into BROM FEL instead of hanging on failure.
	 */
	if (ret && IS_ENABLED(CONFIG_MACH_SUN8I_T153)) {
		printf("SPI-NAND boot failed (%d), entering FEL...\n", ret);
		sunxi_enter_fel();
	}

	return ret;
}
/* Use priorty 0 to override the default if it happens to be linked in */
SPL_LOAD_IMAGE_METHOD("sunxi SPI", 0, BOOT_DEVICE_SPI, spl_spi_load_image);
