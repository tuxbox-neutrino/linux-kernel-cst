/*
 * (C) Copyright 2008
 * Coolstream Internation Limited
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation; either version 2 of
 * the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston,
 * MA 02111-1307 USA
 */

/*
 *  GPIO controller of the CX2450x, 7 banks with 32 pins
 */

#include <linux/export.h>
#include <linux/gpio.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/spinlock.h>

#include <mach/cx2450x.h>
#include <mach/gpio.h>
#include <mach/irqs.h>

#define PIO_BANKS		7
#define PIO_BANK_SIZE		0x40
#define PIO_READ_OFFSET		0x00
#define PIO_HIGH_OFFSET		0x04
#define PIO_LOW_OFFSET		0x08
#define PIO_OFF_OFFSET		0x0C

static DEFINE_SPINLOCK(gpio_lock);

/*
 * Pins left alone at boot (the CONFIG_PIO_EXCL_MASK_* values of the 2.6.34
 * nevis kernel), all others are switched to high impedance.
 */
static const u32 pio_excl_mask[PIO_BANKS] __initconst = {
	0x00000300, 0x00000000, 0x00000010, 0x00000000,
	0x00000000, 0x20000000, 0x00000000,
};

/* drive pin to state: PIO_HIGH, PIO_LOW or PIO_OFF */
void gpio_drive(u32 pio, u32 state)
{
	u32 bank = pio / 32;
	unsigned long flags;

	if (bank >= PIO_BANKS)
		return;

	spin_lock_irqsave(&gpio_lock, flags);
	__raw_writel(1 << (pio % 32), IOMEM(state + bank * PIO_BANK_SIZE));
	spin_unlock_irqrestore(&gpio_lock, flags);
}
EXPORT_SYMBOL(gpio_drive);

/* level of an input pin */
u32 gpio_read(u32 pio)
{
	u32 bank = pio / 32;

	if (bank >= PIO_BANKS)
		return 0;

	return !!(__raw_readl(IOMEM(PIO_READ_REG + bank * PIO_BANK_SIZE)) &
		  (1 << (pio % 32)));
}
EXPORT_SYMBOL(gpio_read);

struct cx2450x_gpio_chip {
	struct gpio_chip chip;
	u32 regbase;
};

static inline void __iomem *cx2450x_gpio_reg(struct gpio_chip *chip, u32 offset)
{
	struct cx2450x_gpio_chip *cx;

	cx = container_of(chip, struct cx2450x_gpio_chip, chip);
	return IOMEM(cx->regbase + offset);
}

static int cx2450x_gpio_direction_input(struct gpio_chip *chip, unsigned offset)
{
	void __iomem *reg = cx2450x_gpio_reg(chip, PIO_OFF_OFFSET);
	unsigned long flags;

	spin_lock_irqsave(&gpio_lock, flags);
	__raw_writel(__raw_readl(reg) | (1 << offset), reg);
	spin_unlock_irqrestore(&gpio_lock, flags);

	return 0;
}

static void cx2450x_gpio_set(struct gpio_chip *chip, unsigned offset, int value)
{
	u32 reg = value ? PIO_HIGH_OFFSET : PIO_LOW_OFFSET;

	__raw_writel(1 << offset, cx2450x_gpio_reg(chip, reg));
}

static int cx2450x_gpio_direction_output(struct gpio_chip *chip,
					 unsigned offset, int value)
{
	cx2450x_gpio_set(chip, offset, value);
	return 0;
}

static int cx2450x_gpio_get(struct gpio_chip *chip, unsigned offset)
{
	return !!(__raw_readl(cx2450x_gpio_reg(chip, PIO_READ_OFFSET)) &
		  (1 << offset));
}

static int cx2450x_gpio_to_irq(struct gpio_chip *chip, unsigned offset)
{
	return IRQ_GPIO(chip->base + offset);
}

#define GPIO_CHIP(_n)							\
	{								\
		.regbase = PIO_READ_REG + (_n) * PIO_BANK_SIZE,		\
		.chip = {						\
			.label			= "gpio-" #_n,		\
			.owner			= THIS_MODULE,		\
			.direction_input	= cx2450x_gpio_direction_input,	\
			.direction_output	= cx2450x_gpio_direction_output, \
			.get			= cx2450x_gpio_get,	\
			.set			= cx2450x_gpio_set,	\
			.to_irq			= cx2450x_gpio_to_irq,	\
			.base			= (_n) * 32,		\
			.ngpio			= 32,			\
		},							\
	}

static struct cx2450x_gpio_chip cx2450x_gpio_chips[PIO_BANKS] = {
	GPIO_CHIP(0), GPIO_CHIP(1), GPIO_CHIP(2), GPIO_CHIP(3),
	GPIO_CHIP(4), GPIO_CHIP(5), GPIO_CHIP(6),
};

static int __init cx2450x_init_gpio(void)
{
	int i;

	for (i = 0; i < PIO_BANKS; i++) {
		/* no interrupt sources, all pins high impedance */
		__raw_writel(0, IOMEM(GPIO_POS_EDGE_REG_BASE(i)));
		__raw_writel(0, IOMEM(GPIO_NEG_EDGE_REG_BASE(i)));
		__raw_writel(~pio_excl_mask[i],
			     IOMEM(GPIO_DRIVE_OFF_REG_BASE(i)));
	}

	for (i = 0; i < PIO_BANKS; i++)
		gpiochip_add(&cx2450x_gpio_chips[i].chip);

	return 0;
}
/* after init_machine, which sets up the pin multiplexer */
arch_initcall(cx2450x_init_gpio);
