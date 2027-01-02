/*
 * arch/arm/mach-nevis/mach.c
 *
 * Machine support for the CoolStream nevis receivers (NXP CX2450x)
 *
 * Copyright (C) 2011 Coolstream International Limited
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/bug.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/memblock.h>
#include <linux/string.h>

#include <asm/div64.h>
#include <asm/mach-types.h>
#include <asm/mach/arch.h>
#include <asm/mach/map.h>
#include <asm/setup.h>
#include <asm/system_misc.h>

#include <mach/cx2450x.h>
#include <mach/kal.h>
#include <mach/memmap.h>

#include "common.h"

/* space for the ATAG list of the boot loader, read by cnxt_kal */
#define ATAGLIST_MAX_WORDS		192

/* low memory that belongs to the decoder ARM */
#define DECARM_PHYS_BASE		0x00010000
#define DECARM_MEM_SIZE			0x00010000

/* processor interface (PIT) settings, re-loaded for "locked" boot loaders */
#define PIT_GEN_CLOCK_SYNC		0x00000001
#define PIT_INSTR_BUFFER		0x00000001
#define PIT_INSTR_CONCUR_MEMXFER	0x00000004
#define PIT_INSTR_MEM_BUF		0x00008000
#define PIT_INSTR_PREFETCH_INDICATOR	0x00020000

#define HSX_PIT_GENERAL_REG_VALUE	PIT_GEN_CLOCK_SYNC
#define HSX_PIT_DATA_REG_VALUE		0
#define HSX_PIT_INSTR_REG_VALUE		(0x00800000 | \
					 PIT_INSTR_PREFETCH_INDICATOR | \
					 PIT_INSTR_MEM_BUF | \
					 PIT_INSTR_CONCUR_MEMXFER | \
					 PIT_INSTR_BUFFER)

#define UPPER_PLL_SELECT(x)		(((x) & 0x0F000000UL) >> 24)
#define UPPER_PLL_DIV(x)		(((x) & 0x00FF0000UL) >> 16)

#define PLL_POST_DIV(x)			(((x) & 0x00F00000UL) >> 20)
#define PLL_PRE_DIV(x)			(((x) & 0x000F0000UL) >> 16)
#define PLL_XTAL_CLK_BYPASS(x)		((x) & 0x02000000UL)
#define PLL_FERNUS_DIV_CLK(x)		(((x) & 0x3F000000UL) >> 24)
#define PLL_FERNUS_DIV_2(x)		((x) & 0x00000001UL)

#define PLL_FUSE_REG			0xE0440148

/* MAC address from the boot loader (ATAG_MAC) */
u8 mac_address[6];
EXPORT_SYMBOL(mac_address);

unsigned long ChipID;
EXPORT_SYMBOL(ChipID);

unsigned long ChipRevID;
EXPORT_SYMBOL(ChipRevID);

u32 uKernelAtaglist[ATAGLIST_MAX_WORDS];
EXPORT_SYMBOL(uKernelAtaglist);

/*
 * Memory of the decoder ARM. No ATAG parser ever set these, so they stay 0;
 * cnxt_kal still refers to them.
 */
unsigned int decarm_shared_start;
unsigned int decarm_shared_size;
unsigned int decarm_code_start;
unsigned int decarm_code_size;
EXPORT_SYMBOL(decarm_shared_start);
EXPORT_SYMBOL(decarm_shared_size);
EXPORT_SYMBOL(decarm_code_start);
EXPORT_SYMBOL(decarm_code_size);

unsigned int nevis_kal_uncached0_size;
unsigned int nevis_kal_uncached1_size;
EXPORT_SYMBOL(nevis_kal_uncached0_size);
EXPORT_SYMBOL(nevis_kal_uncached1_size);

unsigned int arm11_pll;

unsigned int GetChipRev(void)
{
	return ChipRevID;
}
EXPORT_SYMBOL(GetChipRev);

unsigned int GetChipID(void)
{
	return ChipID;
}
EXPORT_SYMBOL(GetChipID);

static int __init parse_tag_mac_address(const struct tag *tag)
{
	memcpy(mac_address, tag->u.mac.mac_addr, sizeof(mac_address));
	return 0;
}
__tagtable(ATAG_MAC, parse_tag_mac_address);

static struct map_desc cx2450x_io_desc[] __initdata = {
	{
		.virtual	= ASX_VADDR_BASE,
		.pfn		= __phys_to_pfn(ASX_PHYS_BASE),
		.length		= ASX_IO_SIZE,
		.type		= MT_DEVICE,
	}, {
		.virtual	= EXT_IO_VADDR_BASE,
		.pfn		= __phys_to_pfn(EXT_IO_PHYS_BASE),
		.length		= EXT_IO_SIZE,
		.type		= MT_DEVICE,
	}, {
		.virtual	= TEMPEST_VADDR_BASE,
		.pfn		= __phys_to_pfn(TEMPEST_PHYS_BASE),
		.length		= TEMPEST_IO_SIZE,
		.type		= MT_DEVICE,
	}, {
		.virtual	= APP_VADDR_BASE,
		.pfn		= __phys_to_pfn(APP_PHYS_BASE),
		.length		= APP_IO_SIZE,
		.type		= MT_DEVICE,
	}
};

/*
 * Pin multiplexing of the nevis boxes: the values of the CONFIG_PLL_*
 * options of the 2.6.34 nevis kernel
 */
static const struct {
	u32 reg;
	u32 val;
} cx2450x_pinmux[] __initconst = {
	{ PLL_CONFIG0_REG,		0xBFFFEFFE },
	{ SREG_PRI_MUX_REG_BASE(0),	0x0000D000 },
	{ SREG_PRI_MUX_REG_BASE(1),	0x00000080 },
	{ SREG_PRI_MUX_REG_BASE(2),	0x000021C0 },
	{ SREG_PRI_MUX_REG_BASE(3),	0xFFBFC380 },
	{ SREG_PRI_MUX_REG_BASE(4),	0xFFFC0006 },
	{ SREG_PRI_MUX_REG_BASE(5),	0x0006F209 },
	{ SREG_PRI_MUX_REG_BASE(6),	0x00000002 },
	{ SREG_SEC_MUX_REG_BASE(0),	0x00000000 },
	{ SREG_SEC_MUX_REG_BASE(1),	0x00003000 },
	{ SREG_SEC_MUX_REG_BASE(2),	0x3F7C0000 },
	{ SREG_SEC_MUX_REG_BASE(3),	0x20000000 },
	{ SREG_SEC_MUX_REG_BASE(4),	0x00000000 },
	{ SREG_SEC_MUX_REG_BASE(5),	0x00000000 },
	{ SREG_SEC_MUX_REG_BASE(6),	0x00000000 },
	{ SREG_ALT_PIN_FUNC_REG,	0x00000010 },
};

static void __init cx2450x_map_io(void)
{
	iotable_init(cx2450x_io_desc, ARRAY_SIZE(cx2450x_io_desc));
}

/* keep the ATAG list, its memory is reused later on */
static void __init cx2450x_fixup(struct tag *tags, char **cmdline,
				 struct meminfo *mi)
{
	memcpy(uKernelAtaglist, tags, sizeof(uKernelAtaglist));
}

static bool __init cx2450x_region_free(phys_addr_t base, phys_addr_t size)
{
	return memblock_is_region_memory(base, size) &&
	       !memblock_is_region_reserved(base, size);
}

/*
 * Keep the memory of the decoders out of the page allocator.
 *
 * The uncached region 1 only holds the frame buffer (7.3 MB) of cnxt_fb. Region 0
 * leaves room for 8 recordings at once.
 */
static void __init cx2450x_reserve(void)
{
	memblock_reserve(DECARM_PHYS_BASE, DECARM_MEM_SIZE);

	if (!cx2450x_region_free(KAL_CACHED0_PHYS, KAL_CACHED0_SIZE) ||
	    !cx2450x_region_free(KAL_CONTENT0_PHYS, KAL_CONTENT0_SIZE) ||
	    !cx2450x_region_free(KAL_UNCACHED0_PHYS, KAL_UNCACHED0_SIZE) ||
	    !cx2450x_region_free(KAL_CONTENT1_PHYS, KAL_CONTENT1_SIZE) ||
	    !cx2450x_region_free(KAL_UNCACHED1_PHYS, KAL_UNCACHED1_SIZE)) {
		pr_err("nevis: no memory reserved for cnxt_kal\n");
		return;
	}
	memblock_reserve(KAL_CACHED0_PHYS, KAL_CACHED0_SIZE);
	memblock_reserve(KAL_CONTENT0_PHYS, KAL_CONTENT0_SIZE);
	memblock_reserve(KAL_CONTENT1_PHYS, KAL_CONTENT1_SIZE);
	memblock_remove(KAL_UNCACHED0_PHYS, KAL_UNCACHED0_SIZE);
	memblock_remove(KAL_UNCACHED1_PHYS, KAL_UNCACHED1_SIZE);
	nevis_kal_uncached0_size = KAL_UNCACHED0_SIZE;
	nevis_kal_uncached1_size = KAL_UNCACHED1_SIZE;
}

/*
 * Some revisions report a wrong chip ID over PCI, the fuses tell Pecos and
 * Nevis apart (taken over from CST, which paraphrased cnxt_base)
 */
static void __init cx2450x_detect_chip(void)
{
	void __iomem *addr = IOMEM(PCI_CFG_ADDR_REG);
	void __iomem *data = IOMEM(PCI_CFG_DATA_REG);
	u32 fuse;

	__raw_writel(0x0, addr);		/* vendor/device ID */
	ChipID = __raw_readl(data);
	__raw_writel(0x8, addr);		/* revision ID */
	ChipRevID = __raw_readl(data) & 0xFF;

	if (ChipRevID < 0x10) {
		ChipID = 0x245014F1;
	} else if (ChipRevID == 0x10) {
		if (ChipID == 0x242714F1) {
			fuse = __raw_readl(IOMEM(PLL_FUSE_REG));
			if (!(fuse & 0x01000000))
				ChipID = 0x245014F1;
		} else if (ChipID == 0x245014F1) {
			ChipRevID = 0x20;
		}
	}
}

static void __init cx2450x_init_early(void)
{
	cx2450x_detect_chip();
	arm_pm_idle = cx2450x_mip_idle;
}

static void __init cx2450x_setup_pinmux(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cx2450x_pinmux); i++)
		__raw_writel(cx2450x_pinmux[i].val, IOMEM(cx2450x_pinmux[i].reg));
}

static void __init cx2450x_setup_hsx_pit(void)
{
	__raw_writel(HSX_PIT_GENERAL_REG_VALUE, IOMEM(HSX_PIT_GENERAL_REG));
	__raw_writel(HSX_PIT_DATA_REG_VALUE, IOMEM(HSX_PIT_DATA_REG));
	__raw_writel(HSX_PIT_INSTR_REG_VALUE, IOMEM(HSX_PIT_INSTR_REG));
}

/* rate of the PLL behind the divider pll_div, in Hz */
static unsigned int __init cx2450x_get_pll_rate(u32 pll_select, u32 pll_div)
{
	void __iomem *pll;
	u32 intfrac, ctrl;
	u64 freq;

	if (pll_select > 8 || !pll_div)
		return 0;

	/* pairs of intfrac and control registers, there is no PLL 4 */
	pll = IOMEM(PLL_BASE) + 8 * (pll_select > 3 ? pll_select - 1 : pll_select);
	intfrac = __raw_readl(pll);
	ctrl = __raw_readl(pll + 4);

	if (!PLL_XTAL_CLK_BYPASS(ctrl)) {
		pr_warn("cx2450x: value of bypass clock unknown\n");
		return 0;
	}

	/* Fin / pre_div * (int + frac / (1 << 25)) / post_div */
	if (pll_select == 7) {
		freq = NEVIS_XTAL_FREQUENCY * PLL_FERNUS_DIV_CLK(intfrac);
		if (PLL_FERNUS_DIV_2(intfrac))
			freq >>= 1;
		freq *= NEVIS_XTAL_FREQUENCY;
	} else {
		if (!PLL_PRE_DIV(ctrl) || !PLL_POST_DIV(ctrl))
			return 0;
		freq = (u64)intfrac * NEVIS_XTAL_FREQUENCY;
		do_div(freq, PLL_PRE_DIV(ctrl));
		do_div(freq, PLL_POST_DIV(ctrl));
	}
	freq >>= 25;

	if (freq > 0xFFFFFFFFULL)
		return 0;

	do_div(freq, pll_div);
	return freq;
}

static void __init cx2450x_init_machine(void)
{
	u32 mux;

	cx2450x_setup_pinmux();
	cx2450x_clk_init();
	cx2450x_setup_hsx_pit();
	cx2450x_register_devices();

	mux = __raw_readl(IOMEM(PLL_DIV_MUX_CTRL1_REG));
	arm11_pll = cx2450x_get_pll_rate(UPPER_PLL_SELECT(mux), UPPER_PLL_DIV(mux));
}

static void cx2450x_restart(char mode, const char *cmd)
{
	__raw_writel(0x0, IOMEM(SYS_SOFTRESET_REG));
}

/*
 * The boot loader places the ATAG list at 0x100, below the kernel at 0x48000.
 * The machine name is shown in /proc/cpuinfo, keep it.
 */
MACHINE_START(NEVIS, "CST HDx IRD")
	.atag_offset	= 0x100,
	.fixup		= cx2450x_fixup,
	.map_io		= cx2450x_map_io,
	.reserve	= cx2450x_reserve,
	.init_early	= cx2450x_init_early,
	.init_irq	= cx2450x_init_irq,
	.handle_irq	= cx2450x_handle_irq,
	.init_time	= cx2450x_init_time,
	.init_machine	= cx2450x_init_machine,
	.restart	= cx2450x_restart,
MACHINE_END
