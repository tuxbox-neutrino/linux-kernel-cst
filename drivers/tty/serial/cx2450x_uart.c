/*
 *  linux/drivers/tty/serial/cx2450x_uart.c
 *
 *  Driver for Conexant CX2450x SoC serial ports
 *
 *  Based on drivers/serial/cnxt.c, by Deep Blue Solutions which was
 *    based on drivers/char/serial.c, by Linus Torvalds, Theodore Ts'o.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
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

#if defined(CONFIG_SERIAL_CX2450X_CONSOLE) && defined(CONFIG_MAGIC_SYSRQ)
#define SUPPORT_SYSRQ
#endif

#include <linux/console.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/serial.h>
#include <linux/serial_core.h>
#include <linux/tty.h>
#include <linux/tty_flip.h>

#include <mach/cx2450x.h>
#include <mach/irqs.h>
#include <mach/uart.h>

/* registers */
#define CNXT_FIFO		0x00
#define CNXT_BRDL		0x00
#define CNXT_IRQE		0x04
#define CNXT_BRDH		0x04
#define CNXT_FIFC		0x08
#define CNXT_FRMC		0x0c
#define CNXT_STAT		0x14
#define CNXT_RXSTA		0x2c
#define CNXT_EXP		0x30	/* fractional baud rate divisor */

#define CNXT_IRQE_TIDE		0x40
#define CNXT_IRQE_TSRE		0x20
#define CNXT_IRQE_RSRE		0x01

#define CNXT_FIFC_RFT_EIGHT	0x80
#define CNXT_FIFC_TFT_SXTN	0x30
#define CNXT_FIFC_TFC		0x04
#define CNXT_FIFC_RFC		0x02

#define CNXT_FRMC_BDS		0x80
#define CNXT_FRMC_EOP		0x10
#define CNXT_FRMC_PEN		0x08
#define CNXT_FRMC_SBS		0x04
#define CNXT_FRMC_FRS		0x01

#define CNXT_STAT_TID		0x40
#define CNXT_STAT_TSR		0x20
#define CNXT_STAT_RBK		0x10
#define CNXT_STAT_FRE		0x08
#define CNXT_STAT_PAE		0x04
#define CNXT_STAT_RFO		0x02
#define CNXT_STAT_RSR		0x01
#define CNXT_STAT_ANY		(CNXT_STAT_RBK | CNXT_STAT_FRE | \
				 CNXT_STAT_PAE | CNXT_STAT_RFO)

#define CNXT_ISR_PASS_LIMIT	256
#define CNXT_DUMMY_RSR_RX	256
#define CNXT_UART_PORT_SIZE	0x34
#define CNXT_UARTCLK		(54000000 << 2)	/* 2 fractional divisor bits */
#define CNXT_NAME		"CX2450x UART"

/* routed UARTs, in the order of the lines ttyRI0... */
static struct uart_port cnxt_ports[CX2450X_UARTS];
static int cnxt_nr_ports;

static inline unsigned int cnxt_read(struct uart_port *port, unsigned int reg)
{
	return readl(port->membase + reg);
}

static inline void cnxt_write(struct uart_port *port, unsigned int reg,
			      unsigned int val)
{
	writel(val, port->membase + reg);
}

static void cnxtuart_putchar(struct uart_port *port, int ch)
{
	while (!(cnxt_read(port, CNXT_STAT) & CNXT_STAT_TID))
		cpu_relax();
	cnxt_write(port, CNXT_FIFO, ch);
}

static void cnxtuart_stop_tx(struct uart_port *port)
{
	cnxt_write(port, CNXT_IRQE, cnxt_read(port, CNXT_IRQE) &
		   ~(CNXT_IRQE_TIDE | CNXT_IRQE_TSRE));
}

static void cnxtuart_start_tx(struct uart_port *port)
{
	cnxt_write(port, CNXT_IRQE,
		   cnxt_read(port, CNXT_IRQE) | CNXT_IRQE_TIDE);
}

static void cnxtuart_stop_rx(struct uart_port *port)
{
	cnxt_write(port, CNXT_IRQE,
		   cnxt_read(port, CNXT_IRQE) & ~CNXT_IRQE_RSRE);
}

/* no modem status lines */
static void cnxtuart_enable_ms(struct uart_port *port)
{
}

/* called with port->lock held */
static void cnxtuart_rx_chars(struct uart_port *port)
{
	unsigned int ch, rsr, max_count = 256;
	char flag;

	while (cnxt_read(port, CNXT_RXSTA) && max_count--) {
		/*
		 * The status refers to the character at the bottom of the
		 * FIFO, so read it before the character.
		 */
		rsr = cnxt_read(port, CNXT_STAT) | CNXT_DUMMY_RSR_RX;
		ch = cnxt_read(port, CNXT_FIFO);

		flag = TTY_NORMAL;
		port->icount.rx++;

		if (rsr & CNXT_STAT_ANY) {
			if (rsr & CNXT_STAT_RBK) {
				rsr &= ~(CNXT_STAT_FRE | CNXT_STAT_PAE);
				port->icount.brk++;
				if (uart_handle_break(port))
					continue;
			} else if (rsr & CNXT_STAT_PAE) {
				port->icount.parity++;
			} else if (rsr & CNXT_STAT_FRE) {
				port->icount.frame++;
			}
			if (rsr & CNXT_STAT_RFO)
				port->icount.overrun++;

			rsr &= port->read_status_mask;

			if (rsr & CNXT_STAT_RBK)
				flag = TTY_BREAK;
			else if (rsr & CNXT_STAT_PAE)
				flag = TTY_PARITY;
			else if (rsr & CNXT_STAT_FRE)
				flag = TTY_FRAME;
		}

		if (uart_handle_sysrq_char(port, ch))
			continue;

		uart_insert_char(port, rsr, CNXT_STAT_RFO, ch, flag);
	}

	spin_unlock(&port->lock);
	tty_flip_buffer_push(&port->state->port);
	spin_lock(&port->lock);
}

/* called with port->lock held */
static void cnxtuart_tx_chars(struct uart_port *port)
{
	struct circ_buf *xmit = &port->state->xmit;
	int count;

	if (port->x_char) {
		cnxtuart_putchar(port, port->x_char);
		port->icount.tx++;
		port->x_char = 0;
		return;
	}
	if (uart_circ_empty(xmit) || uart_tx_stopped(port)) {
		cnxtuart_stop_tx(port);
		return;
	}

	count = port->fifosize >> 1;
	do {
		cnxtuart_putchar(port, xmit->buf[xmit->tail]);
		xmit->tail = (xmit->tail + 1) & (UART_XMIT_SIZE - 1);
		port->icount.tx++;
		if (uart_circ_empty(xmit))
			break;
	} while (--count > 0);

	if (uart_circ_chars_pending(xmit) < WAKEUP_CHARS)
		uart_write_wakeup(port);

	if (uart_circ_empty(xmit))
		cnxtuart_stop_tx(port);
}

static irqreturn_t cnxtuart_int(int irq, void *dev_id)
{
	struct uart_port *port = dev_id;
	unsigned int status, pass_counter = CNXT_ISR_PASS_LIMIT;

	spin_lock(&port->lock);

	status = cnxt_read(port, CNXT_STAT);
	do {
		if (status & CNXT_STAT_RSR)
			cnxtuart_rx_chars(port);
		if (status & CNXT_STAT_TSR)
			cnxtuart_tx_chars(port);

		if (pass_counter-- == 0)
			break;

		status = cnxt_read(port, CNXT_STAT);
	} while (status & (CNXT_STAT_RSR | CNXT_STAT_TSR));

	spin_unlock(&port->lock);

	return IRQ_HANDLED;
}

static unsigned int cnxtuart_tx_empty(struct uart_port *port)
{
	return (cnxt_read(port, CNXT_STAT) & CNXT_STAT_TID) ? TIOCSER_TEMT : 0;
}

/* no hardware flow control, report the lines as ready */
static unsigned int cnxtuart_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_DSR | TIOCM_CTS;
}

static void cnxtuart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
}

static void cnxtuart_break_ctl(struct uart_port *port, int break_state)
{
}

static int cnxtuart_startup(struct uart_port *port)
{
	int retval;

	retval = request_irq(port->irq, cnxtuart_int, 0, CNXT_NAME, port);
	if (retval)
		return retval;

	cnxt_write(port, CNXT_FIFC, CNXT_FIFC_RFT_EIGHT | CNXT_FIFC_TFT_SXTN |
		   CNXT_FIFC_TFC | CNXT_FIFC_RFC);
	cnxt_write(port, CNXT_IRQE,
		   CNXT_IRQE_TIDE | CNXT_IRQE_TSRE | CNXT_IRQE_RSRE);

	return 0;
}

static void cnxtuart_shutdown(struct uart_port *port)
{
	cnxt_write(port, CNXT_IRQE, 0);
	cnxt_write(port, CNXT_FIFC, CNXT_FIFC_TFC | CNXT_FIFC_RFC);
	free_irq(port->irq, port);
}

static void cnxtuart_set_termios(struct uart_port *port, struct ktermios *termios,
				 struct ktermios *old)
{
	unsigned int cflag = termios->c_cflag;
	unsigned int baud, quot, fcr;
	unsigned long flags;

	baud = uart_get_baud_rate(port, termios, old, 9600, 115200);
	quot = port->uartclk / (16 * baud);

	fcr = (cflag & CSIZE) == CS7 ? 0 : CNXT_FRMC_FRS;
	if (cflag & CSTOPB)
		fcr |= CNXT_FRMC_SBS;
	if (cflag & PARENB) {
		fcr |= CNXT_FRMC_PEN;
		if (!(cflag & PARODD))
			fcr |= CNXT_FRMC_EOP;
	}

	spin_lock_irqsave(&port->lock, flags);

	uart_update_timeout(port, cflag, baud);

	/* ignore all characters if CREAD is not set */
	port->ignore_status_mask = 0;
	if (!(cflag & CREAD))
		port->ignore_status_mask |= CNXT_DUMMY_RSR_RX;

	/* the two lowest divisor bits are the fraction */
	cnxt_write(port, CNXT_FRMC, CNXT_FRMC_BDS);
	cnxt_write(port, CNXT_EXP, quot & 0x3);
	quot = (quot >> 2) - 1;
	cnxt_write(port, CNXT_BRDH, (quot >> 8) & 0xff);
	cnxt_write(port, CNXT_BRDL, quot & 0xff);
	cnxt_write(port, CNXT_FRMC, fcr);

	spin_unlock_irqrestore(&port->lock, flags);
}

static const char *cnxtuart_type(struct uart_port *port)
{
	return port->type == PORT_CNXT ? CNXT_NAME : NULL;
}

static void cnxtuart_release_port(struct uart_port *port)
{
	release_mem_region(port->mapbase, CNXT_UART_PORT_SIZE);
}

static int cnxtuart_request_port(struct uart_port *port)
{
	return request_mem_region(port->mapbase, CNXT_UART_PORT_SIZE,
				  CNXT_NAME) ? 0 : -EBUSY;
}

static void cnxtuart_config_port(struct uart_port *port, int flags)
{
	if (flags & UART_CONFIG_TYPE) {
		port->type = PORT_CNXT;
		cnxtuart_request_port(port);
	}
}

static int cnxtuart_verify_port(struct uart_port *port,
				struct serial_struct *ser)
{
	return 0;
}

static struct uart_ops cnxt_pops = {
	.tx_empty	= cnxtuart_tx_empty,
	.set_mctrl	= cnxtuart_set_mctrl,
	.get_mctrl	= cnxtuart_get_mctrl,
	.stop_tx	= cnxtuart_stop_tx,
	.start_tx	= cnxtuart_start_tx,
	.stop_rx	= cnxtuart_stop_rx,
	.enable_ms	= cnxtuart_enable_ms,
	.break_ctl	= cnxtuart_break_ctl,
	.startup	= cnxtuart_startup,
	.shutdown	= cnxtuart_shutdown,
	.set_termios	= cnxtuart_set_termios,
	.type		= cnxtuart_type,
	.release_port	= cnxtuart_release_port,
	.request_port	= cnxtuart_request_port,
	.config_port	= cnxtuart_config_port,
	.verify_port	= cnxtuart_verify_port,
};

/* number the UARTs routed by the boot loader, the first one is ttyRI0 */
static void __init cnxtuart_detect_ports(void)
{
	static const unsigned int irqs[CX2450X_UARTS] __initconst = {
		IRQ_UART1, IRQ_UART2, IRQ_UART3
	};
	static bool detected __initdata;
	struct uart_port *port;
	int i;

	if (detected)
		return;
	detected = true;

	for (i = 0; i < CX2450X_UARTS; i++) {
		if (!cx2450x_uart_routed(i))
			continue;

		port = &cnxt_ports[cnxt_nr_ports];
		port->line = cnxt_nr_ports++;
		port->mapbase = UART_FIFO_BRDL_REG(i);
		port->membase = IOMEM(UART_FIFO_BRDL_REG(i));
		port->irq = irqs[i];
		port->iotype = UPIO_MEM;
		port->uartclk = CNXT_UARTCLK;
		port->fifosize = 16;
		port->ops = &cnxt_pops;
		port->flags = UPF_BOOT_AUTOCONF;
		spin_lock_init(&port->lock);
	}
}

static struct uart_driver cnxt_reg;

#ifdef CONFIG_SERIAL_CX2450X_CONSOLE
static void cnxtuart_console_write(struct console *co, const char *s,
				   unsigned int count)
{
	struct uart_port *port = &cnxt_ports[co->index];
	unsigned long flags;
	unsigned int irqe;
	int locked = 1;

	local_irq_save(flags);
	if (port->sysrq)
		locked = 0;
	else if (oops_in_progress)
		locked = spin_trylock(&port->lock);
	else
		spin_lock(&port->lock);

	irqe = cnxt_read(port, CNXT_IRQE);
	cnxt_write(port, CNXT_IRQE, 0);

	uart_console_write(port, s, count, cnxtuart_putchar);

	/* wait until everything is sent */
	while (!(cnxt_read(port, CNXT_STAT) & CNXT_STAT_TID))
		cpu_relax();
	cnxt_write(port, CNXT_IRQE, irqe);

	if (locked)
		spin_unlock(&port->lock);
	local_irq_restore(flags);
}

static int __init cnxtuart_console_setup(struct console *co, char *options)
{
	int baud = 115200;
	int bits = 8;
	int parity = 'n';
	int flow = 'n';

	if (!cnxt_nr_ports)
		return -ENODEV;
	if (co->index < 0 || co->index >= cnxt_nr_ports)
		co->index = 0;

	if (options)
		uart_parse_options(options, &baud, &parity, &bits, &flow);

	return uart_set_options(&cnxt_ports[co->index], co, baud, parity,
				bits, flow);
}

static struct console cnxt_console = {
	.name	= "ttyRI",
	.write	= cnxtuart_console_write,
	.device	= uart_console_device,
	.setup	= cnxtuart_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
	.data	= &cnxt_reg,
};

static int __init cnxtuart_console_init(void)
{
	cnxtuart_detect_ports();
	register_console(&cnxt_console);
	return 0;
}
console_initcall(cnxtuart_console_init);

#define CNXT_CONSOLE	(&cnxt_console)
#else
#define CNXT_CONSOLE	NULL
#endif /* CONFIG_SERIAL_CX2450X_CONSOLE */

static struct uart_driver cnxt_reg = {
	.owner		= THIS_MODULE,
	.driver_name	= "CX2450X UART",
	.dev_name	= "ttyRI",
	.major		= 204,
	.minor		= 16,
	.nr		= CX2450X_UARTS,
	.cons		= CNXT_CONSOLE,
};

static int __init cnxtuart_init(void)
{
	int i, ret;

	cnxtuart_detect_ports();

	ret = uart_register_driver(&cnxt_reg);
	if (ret)
		return ret;

	for (i = 0; i < cnxt_nr_ports; i++)
		uart_add_one_port(&cnxt_reg, &cnxt_ports[i]);

	return 0;
}
module_init(cnxtuart_init);

MODULE_AUTHOR("Conexant Systems, Inc. & Coolstream International Ltd.");
MODULE_DESCRIPTION("Conexant CX2450x UART driver");
MODULE_LICENSE("GPL");
