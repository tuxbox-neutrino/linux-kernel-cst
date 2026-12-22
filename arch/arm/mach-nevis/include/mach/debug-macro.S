/****************************************************************************
 *
 *  include/asm-arm/arch-pecos/debug-macro.S
 *
 *  Copyright (C) 2007 Conexant Systems Inc, USA.
 *  Copyright (C) 2008 CoolStream International Limited.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License Version 2 as published by
 *  the Free Software Foundation.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02111-1307  USA
 *
 ****************************************************************************/

/*
 * Low level debugging (DEBUG_LL) on UART 3, which is ttyRI0 on the HD1.
 * The boot loader has set it up, it is mapped 1:1.
 */

		.macro	addruart, rp, rv, tmp
		ldr	\rp, =0xE0412000
		ldr	\rv, =0xE0412000
		.endm

		.macro	senduart, rd, rx
		strb	\rd, [\rx]
		.endm

		.macro	waituart, rd, rx
1001:		ldrb	\rd, [\rx, #0x14]	@ status
		tst	\rd, #(1 << 6)		@ transmitter idle
		beq	1001b
		.endm

		.macro	busyuart, rd, rx
1002:		ldrb	\rd, [\rx, #0x14]
		tst	\rd, #(1 << 6)
		beq	1002b
		.endm
