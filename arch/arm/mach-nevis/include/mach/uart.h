/*
 * arch/arm/mach-nevis/include/mach/uart.h
 *
 * Which of the three UARTs of the CX2450x the boot loader routed to pins.
 * The decompressor and the serial driver must agree: the first routed UART
 * is ttyRI0. The decompressor has no I/O accessors, hence plain pointers;
 * the registers are mapped 1:1 in the kernel.
 */
#ifndef __MACH_NEVIS_UART_H
#define __MACH_NEVIS_UART_H

#include <linux/types.h>

#include <mach/cx2450x.h>

#define CX2450X_UARTS		3

/* the primary mux selects the UART, the secondary mux must not */
static inline int cx2450x_pins_are_uart(int bank, u32 pins)
{
	volatile u32 *pri = (volatile u32 *)SREG_PRI_MUX_REG_BASE(bank);
	volatile u32 *sec = (volatile u32 *)SREG_SEC_MUX_REG_BASE(bank);

	return !(*sec & pins) && (*pri & pins) == pins;
}

static inline int cx2450x_uart_routed(int uart)
{
	volatile u32 *alt = (volatile u32 *)SREG_ALT_PIN_FUNC_REG;

	switch (uart) {
	case 0:		/* PIO 1 (TX), 2 (RX) */
		return cx2450x_pins_are_uart(0, 0x00000006);
	case 1:		/* pins chosen by the alternate function register */
		switch ((*alt >> 4) & 0x03) {
		case 0:	/* PIO 3 (TX), 4 (RX) */
			return cx2450x_pins_are_uart(0, 0x00000018);
		case 1:	/* PIO 71 (RX), 72 (TX) */
			return cx2450x_pins_are_uart(2, 0x00000018);
		case 2:	/* PIO 11 (RX), 73 (TX) */
			return cx2450x_pins_are_uart(2, 0x00000020) &&
			       cx2450x_pins_are_uart(0, 0x00000800);
		}
		return 0;
	case 2:		/* PIO 14 (TX), 15 (RX), the console of the HD1 */
		return cx2450x_pins_are_uart(0, 0x0000C000);
	}

	return 0;
}

#endif /* __MACH_NEVIS_UART_H */
