/*
 *  arch/arm/mach-nevis/irq.c
 *
 *  Copyright (C) 2007 Conexant Systems Inc, USA.
 *  Copyright (C) 2008 Coolstream International
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License Version 2 as published by
 * the Free Software Foundation.
 */

#include <linux/init.h>
#include <linux/irq.h>
#include <linux/io.h>

#include <asm/exception.h>
#include <asm/hw_irq.h>

#include <mach/cx2450x.h>
#include <mach/irqs.h>

#include "common.h"

#define ITC_BANKS	4	/* 128 interrupts of the interrupt controller */
#define GPIO_BANKS	7	/* 224 GPIO interrupts behind IRQ_GPIOC */

static inline void reg_clear_bits(u32 reg, u32 bits)
{
	__raw_writel(__raw_readl(IOMEM(reg)) & ~bits, IOMEM(reg));
}

static inline void reg_set_bits(u32 reg, u32 bits)
{
	__raw_writel(__raw_readl(IOMEM(reg)) | bits, IOMEM(reg));
}

/* main interrupt controller */

static void cx2450x_itc_mask(struct irq_data *d)
{
	reg_clear_bits(ITC_ENABLE_REG_BASE(d->irq / 32), 1 << (d->irq % 32));
}

static void cx2450x_itc_unmask(struct irq_data *d)
{
	u32 bit = 1 << (d->irq % 32);

	__raw_writel(bit, IOMEM(ITC_STATCLR_REG_BASE(d->irq / 32)));
	reg_set_bits(ITC_ENABLE_REG_BASE(d->irq / 32), bit);
}

static struct irq_chip cx2450x_itc = {
	.name		= "cx2450x_itc",
	.irq_ack	= cx2450x_itc_mask,
	.irq_mask	= cx2450x_itc_mask,
	.irq_unmask	= cx2450x_itc_unmask,
	.irq_disable	= cx2450x_itc_mask,
};

/* GPIO pins used as interrupt inputs */

static void cx2450x_gpio_irq_ack(struct irq_data *d)
{
	u32 irq = d->irq - IRQ_GPIO(0);
	u32 bit = 1 << (irq % 32);

	reg_clear_bits(GPIO_INTENA_REG_BASE(irq / 32), bit);
	reg_set_bits(GPIO_INTSTAT_REG_BASE(irq / 32), bit);
}

static void cx2450x_gpio_irq_mask(struct irq_data *d)
{
	u32 irq = d->irq - IRQ_GPIO(0);

	reg_clear_bits(GPIO_INTENA_REG_BASE(irq / 32), 1 << (irq % 32));
}

static void cx2450x_gpio_irq_unmask(struct irq_data *d)
{
	u32 irq = d->irq - IRQ_GPIO(0);

	reg_set_bits(GPIO_INTENA_REG_BASE(irq / 32), 1 << (irq % 32));
}

static int cx2450x_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	u32 irq = d->irq - IRQ_GPIO(0);
	u32 bank = irq / 32;
	u32 bit = 1 << (irq % 32);

	switch (type) {
	case IRQ_TYPE_LEVEL_HIGH:
		reg_clear_bits(GPIO_POS_EDGE_REG_BASE(bank), bit);
		reg_clear_bits(GPIO_NEG_EDGE_REG_BASE(bank), bit);
		reg_set_bits(GPIO_LEVEL_REG_BASE(bank), bit);
		break;
	case IRQ_TYPE_LEVEL_LOW:
		reg_clear_bits(GPIO_POS_EDGE_REG_BASE(bank), bit);
		reg_clear_bits(GPIO_NEG_EDGE_REG_BASE(bank), bit);
		reg_clear_bits(GPIO_LEVEL_REG_BASE(bank), bit);
		break;
	case IRQ_TYPE_EDGE_RISING:
		reg_clear_bits(GPIO_NEG_EDGE_REG_BASE(bank), bit);
		reg_set_bits(GPIO_POS_EDGE_REG_BASE(bank), bit);
		break;
	case IRQ_TYPE_EDGE_FALLING:
		reg_clear_bits(GPIO_POS_EDGE_REG_BASE(bank), bit);
		reg_set_bits(GPIO_NEG_EDGE_REG_BASE(bank), bit);
		break;
	case IRQ_TYPE_EDGE_BOTH:
		reg_set_bits(GPIO_POS_EDGE_REG_BASE(bank), bit);
		reg_set_bits(GPIO_NEG_EDGE_REG_BASE(bank), bit);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static struct irq_chip cx2450x_gpio_irq_chip = {
	.name		= "cx2450x_gpio",
	.irq_ack	= cx2450x_gpio_irq_ack,
	.irq_mask	= cx2450x_gpio_irq_mask,
	.irq_unmask	= cx2450x_gpio_irq_unmask,
	.irq_disable	= cx2450x_gpio_irq_mask,
	.irq_set_type	= cx2450x_gpio_irq_set_type,
};

static void cx2450x_gpio_irq_handler(unsigned int irq, struct irq_desc *desc)
{
	unsigned int bank, bit;
	u32 active;

	for (bank = 0; bank < GPIO_BANKS; bank++) {
		active = __raw_readl(IOMEM(GPIO_INTENA_REG_BASE(bank))) &
			 __raw_readl(IOMEM(GPIO_INTSTAT_REG_BASE(bank)));

		for (bit = 0; active; bit++, active >>= 1)
			if (active & 1)
				generic_handle_irq(IRQ_GPIO(bank * 32 + bit));
	}
}

/* the lowest bit of the lowest bank has the highest priority */
asmlinkage void __exception_irq_entry cx2450x_handle_irq(struct pt_regs *regs)
{
	unsigned int bank;
	u32 active;

	for (;;) {
		for (bank = 0; bank < ITC_BANKS; bank++) {
			active = __raw_readl(IOMEM(ITC_STATSET_REG_BASE(bank))) &
				 __raw_readl(IOMEM(ITC_ENABLE_REG_BASE(bank)));
			if (active)
				break;
		}
		if (bank == ITC_BANKS)
			return;

		handle_IRQ(bank * 32 + __ffs(active), regs);
	}
}

void __init cx2450x_init_irq(void)
{
	unsigned int irq, bank;
	struct irq_chip *chip;

	for (bank = 0; bank < ITC_BANKS; bank++)
		__raw_writel(0x0, IOMEM(ITC_ENABLE_REG_BASE(bank)));

	for (irq = 0; irq < NR_IRQS; irq++) {
		chip = irq < IRQ_GPIO(0) ? &cx2450x_itc : &cx2450x_gpio_irq_chip;
		irq_set_chip_and_handler(irq, chip, handle_level_irq);
		set_irq_flags(irq, IRQF_VALID);
	}

	irq_set_chained_handler(IRQ_GPIOC, cx2450x_gpio_irq_handler);

	/* deliver all interrupts as IRQ (not FIQ) */
	for (bank = 0; bank < ITC_BANKS; bank++)
		__raw_writel(0xFFFFFFFF, IOMEM(ITC_DEST_REG_BASE(bank)));
}
