/* linux/arch/arm/mach-trinity/devices.c
 *
 * Platform device definitions and helper functions for systems based
 * on the Conexant CX2450x (Nevis) SoC
 *
 * Copyright (C) 2008 CoolStream International Limited.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/usb/ehci_pdriver.h>

#include <mach/cx2450x.h>
#include <mach/irqs.h>

#include "common.h"

static u64 cx2450x_dma_mask = DMA_BIT_MASK(32);

/* USB: two EHCI controllers with integrated transaction translator */

static int cx2450x_usb_power_on(struct platform_device *pdev)
{
	void __iomem *usb_enable = IOMEM(SREG_USB_ENABLE_REG);

	/*
	 * The datasheet is wrong: for "active low" power control bits 6 and 7
	 * must be left at 0.
	 */
	__raw_writel(__raw_readl(usb_enable) | 0x00000703, usb_enable);
	msleep(200);

	return 0;
}

static struct usb_ehci_pdata cx2450x_ehci_pdata = {
	.has_tt		= 1,
	.power_on	= cx2450x_usb_power_on,
};

static struct resource cx2450x_usb0_resources[] = {
	DEFINE_RES_MEM(0xE8000100, 0xFC),
	DEFINE_RES_IRQ(IRQ_USB0),
};

static struct resource cx2450x_usb1_resources[] = {
	DEFINE_RES_MEM(0xE8001100, 0xFC),
	DEFINE_RES_IRQ(IRQ_USB1),
};

static struct platform_device cx2450x_device_usb0 = {
	.name		= "ehci-platform",
	.id		= 0,
	.resource	= cx2450x_usb0_resources,
	.num_resources	= ARRAY_SIZE(cx2450x_usb0_resources),
	.dev		= {
		.dma_mask		= &cx2450x_dma_mask,
		.coherent_dma_mask	= DMA_BIT_MASK(32),
		.platform_data		= &cx2450x_ehci_pdata,
	},
};

/* needs chip revision C or later, pins routed by the boot loader */
static struct platform_device cx2450x_device_usb1 = {
	.name		= "ehci-platform",
	.id		= 1,
	.resource	= cx2450x_usb1_resources,
	.num_resources	= ARRAY_SIZE(cx2450x_usb1_resources),
	.dev		= {
		.dma_mask		= &cx2450x_dma_mask,
		.coherent_dma_mask	= DMA_BIT_MASK(32),
		.platform_data		= &cx2450x_ehci_pdata,
	},
};

/* Ethernet */

static struct resource cx2450x_vmac_resources[] = {
	DEFINE_RES_MEM(EMAC0_BASE, 0x44),
	DEFINE_RES_IRQ(IRQ_EMAC0),
};

static struct platform_device cx2450x_device_vmac = {
	.name		= "arcvmac",
	.id		= -1,
	.resource	= cx2450x_vmac_resources,
	.num_resources	= ARRAY_SIZE(cx2450x_vmac_resources),
	.dev		= {
		.dma_mask		= &cx2450x_dma_mask,
		.coherent_dma_mask	= DMA_BIT_MASK(32),
	},
};

static struct platform_device *cx2450x_devices[] __initdata = {
	&cx2450x_device_usb0,
	&cx2450x_device_usb1,
	&cx2450x_device_vmac,
};

void __init cx2450x_register_devices(void)
{
	platform_add_devices(cx2450x_devices, ARRAY_SIZE(cx2450x_devices));
}
