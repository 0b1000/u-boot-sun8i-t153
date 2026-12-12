/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Allwinner T153 (sun8i-t153) DRAM controller register definitions
 *
 * Copyright (C) 2026 Allwinner T153 Mainline Contributors
 */

#ifndef _SUNXI_DRAM_SUN8I_T153_H
#define _SUNXI_DRAM_SUN8I_T153_H

struct dram_para {
	u32 clk;
	u32 dx_odt;
	u32 dx_dri;
	u32 ca_dri;
	u32 para0;
	u32 para1;
	u32 para2;
	u32 mr0;
	u32 mr1;
	u32 mr2;
	u32 mr3;
	u32 mr4;
	u32 mr5;
	u32 mr6;
	u32 tpr6;
	u32 tpr10;
	u32 tpr11;
	u32 tpr12;
	u32 tpr13;
	u32 tpr14;
};

#endif /* _SUNXI_DRAM_SUN8I_T153_H */
