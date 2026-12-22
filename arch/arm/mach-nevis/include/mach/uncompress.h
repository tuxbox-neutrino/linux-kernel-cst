/* linux/include/asm-arm/arch-nevis/uncompress.h
 *
 *  Copyright (C) Conexant Systems, Inc.
 *  Copyright (C) 2008 Coolstream International Limited
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 *(at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 */

/*
 * Messages of the decompressor on all UARTs routed by the boot loader
 */
#ifndef __ARCH_UNCOMPRESS_H
#define __ARCH_UNCOMPRESS_H

#include <mach/uart.h>

#define BAUDRATE	115200

#ifdef CONFIG_SERIAL_CX2450X_BOOTMSG
/* not static: the decompressor must not have local .bss symbols */
int cx2450x_decomp_uarts[CX2450X_UARTS];
#endif

static inline void putc(int c)
{
#ifdef CONFIG_SERIAL_CX2450X_BOOTMSG
	int i;

	for (i = 0; i < CX2450X_UARTS; i++) {
		volatile u8 *fifo = (volatile u8 *)UART_FIFO_BRDL_REG(i);
		volatile u8 *txsta = (volatile u8 *)UART_TXSTA_REG(i);

		if (!cx2450x_decomp_uarts[i])
			continue;
		while (*txsta & 0x1F)
			;
		*fifo = c;
	}
#endif
}

static inline void flush(void)
{
}

static inline void arch_decomp_setup(void)
{
#ifdef CONFIG_SERIAL_CX2450X_BOOTMSG
	u32 brdiv = (54000000 / (16 * BAUDRATE)) - 1;
	int i;

	for (i = 0; i < CX2450X_UARTS; i++) {
		volatile u8 *fifo = (volatile u8 *)UART_FIFO_BRDL_REG(i);
		volatile u8 *irqe = (volatile u8 *)UART_IRQE_BRDU_REG(i);
		volatile u8 *fifc = (volatile u8 *)UART_FIFC_REG(i);
		volatile u8 *frmc = (volatile u8 *)UART_FRMC_REG(i);

		cx2450x_decomp_uarts[i] = cx2450x_uart_routed(i);
		if (!cx2450x_decomp_uarts[i])
			continue;

		*frmc |= 0x80;		/* BDS: access the baud rate divisor */
		*fifo = brdiv & 0xFF;
		*irqe = (brdiv >> 8) & 0xFF;
		*frmc &= 0x7F;
		*irqe = 0x00;
		*frmc = 0x01;		/* 8 data bits, 1 stop bit, no parity */
		*fifc = 0x03;		/* clear the FIFOs */
	}
#endif
}

#endif /* __ARCH_UNCOMPRESS_H */
