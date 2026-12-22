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
 * GPIO access of the CX2450x for drivers. Besides these two functions the
 * pins are available through gpiolib, gpio n is interrupt IRQ_GPIO(n).
 */
#ifndef __ASM_ARCH_NEVIS_GPIO_H__
#define __ASM_ARCH_NEVIS_GPIO_H__

#include <linux/types.h>

#define PIO_READ_REG		0xE0470000
#define PIO_DRIVE_HIGH_REG	0xE0470004
#define PIO_DRIVE_LOW_REG	0xE0470008
#define PIO_DRIVE_OFF_REG	0xE047000C

/* states for gpio_drive() */
#define PIO_HIGH		PIO_DRIVE_HIGH_REG	/* drive PIO high */
#define PIO_LOW			PIO_DRIVE_LOW_REG	/* drive PIO low */
#define PIO_OFF			PIO_DRIVE_OFF_REG	/* switch to input */

void gpio_drive(u32 pio, u32 state);
u32 gpio_read(u32 pio);

#endif /* __ASM_ARCH_NEVIS_GPIO_H__ */
