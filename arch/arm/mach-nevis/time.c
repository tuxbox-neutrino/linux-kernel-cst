/* linux/arch/arm/mach-cx2450x_sys/time.c
 *
 * system (tick) timer functions for systems based
 * on the Conexant CX2450x (cx2450x) SoC
 *
 * Copyright (C) 2007 Conexant Systems Inc, USA.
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

#include <linux/clockchips.h>
#include <linux/clocksource.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>

#include <asm/sched_clock.h>

#include <mach/cx2450x.h>
#include <mach/irqs.h>
#include <mach/time.h>

#include "common.h"

#define LOCKCMD_REG		0xE0440120
#define LOCKSTAT_REG		0xE0440124

#define TIMERS			16
#define SYSTEM_TIMER		0	/* clock event */
#define FREERUN_TIMER		7	/* clocksource and /proc/mipidle */

#define TIMER_PRESCALE		54	/* 54 MHz timer clock ... */
#define TIMER_RATE		1000000	/* ... counts microseconds */

#define TIMER_MODE_STOP		0x00
#define TIMER_MODE_RUN		0x01
#define TIMER_MODE_IRQ		0x08
#define TIMER_MODE_PERIODIC	0x0B

static u32 softlock_state;

static void cx2450x_timer_lock_cmd(int enable)
{
	if (enable) {
		__raw_writel(0x00, IOMEM(LOCKCMD_REG));
		__raw_writel(0xF8, IOMEM(LOCKCMD_REG));
		__raw_writel(0x2B, IOMEM(LOCKCMD_REG));
	} else {
		__raw_writel(0x00, IOMEM(LOCKCMD_REG));
	}
}

void cx2450x_unlock_timer(u32 timer_number)
{
	u32 val;

	cx2450x_timer_lock_cmd(1);
	val = __raw_readl(IOMEM(LOCKSTAT_REG));
	val &= ~(1 << (16 + timer_number));
	__raw_writel(val, IOMEM(LOCKSTAT_REG));
	cx2450x_timer_lock_cmd(0);
}
EXPORT_SYMBOL(cx2450x_unlock_timer);

s32 cx2450x_lock_timer(u32 timer_number)
{
	s32 ret = 0;
	u32 val;

	cx2450x_timer_lock_cmd(1);
	if (softlock_state & (1 << timer_number)) {
		ret = -1;
	} else {
		val = __raw_readl(IOMEM(LOCKSTAT_REG));
		val |= 1 << (16 + timer_number);
		__raw_writel(val, IOMEM(LOCKSTAT_REG));
	}
	cx2450x_timer_lock_cmd(0);

	return ret;
}
EXPORT_SYMBOL(cx2450x_lock_timer);

s32 cx2450x_softlock_timer(u32 timer_number)
{
	/* locked in hardware */
	if (__raw_readl(IOMEM(LOCKSTAT_REG)) & (1 << (16 + timer_number)))
		return -1;

	softlock_state |= 1 << timer_number;
	return 0;
}
EXPORT_SYMBOL(cx2450x_softlock_timer);

static irqreturn_t cx2450x_timer_interrupt(int irq, void *dev_id)
{
	struct clock_event_device *evt = dev_id;
	void __iomem *mode = IOMEM(TIMER_MODE_REG_BASE(SYSTEM_TIMER));
	void __iomem *value = IOMEM(TIMER_VALUE_REG_BASE(SYSTEM_TIMER));
	u32 limit = __raw_readl(IOMEM(TIMER_LIMIT_REG_BASE(SYSTEM_TIMER)));

	__raw_writel(__raw_readl(mode) & ~TIMER_MODE_IRQ, mode);

	/* the counter runs on, handle all ticks that are due */
	do {
		__raw_writel(__raw_readl(value) - limit, value);
		evt->event_handler(evt);
	} while (__raw_readl(value) >= limit);

	__raw_writel(__raw_readl(mode) | TIMER_MODE_IRQ, mode);

	cx2450x_idle_add_count();

	return IRQ_HANDLED;
}

static void cx2450x_timer_set_mode(enum clock_event_mode mode,
				   struct clock_event_device *evt)
{
	switch (mode) {
	case CLOCK_EVT_MODE_PERIODIC:
		__raw_writel(0, IOMEM(TIMER_VALUE_REG_BASE(SYSTEM_TIMER)));
		__raw_writel(TIMER_RATE / HZ,
			     IOMEM(TIMER_LIMIT_REG_BASE(SYSTEM_TIMER)));
		__raw_writel(TIMER_MODE_PERIODIC,
			     IOMEM(TIMER_MODE_REG_BASE(SYSTEM_TIMER)));
		break;
	default:
		__raw_writel(TIMER_MODE_STOP,
			     IOMEM(TIMER_MODE_REG_BASE(SYSTEM_TIMER)));
		break;
	}
}

static struct clock_event_device cx2450x_clockevent = {
	.name		= "cx2450x_timer0",
	.features	= CLOCK_EVT_FEAT_PERIODIC,
	.set_mode	= cx2450x_timer_set_mode,
	.rating		= 200,
};

static struct irqaction cx2450x_timer_irq = {
	.name		= "cx2450x timer",
	.flags		= IRQF_TIMER | IRQF_IRQPOLL,
	.handler	= cx2450x_timer_interrupt,
	.dev_id		= &cx2450x_clockevent,
};

static u32 notrace cx2450x_sched_clock(void)
{
	return __raw_readl(IOMEM(TIMER_VALUE_REG_BASE(FREERUN_TIMER)));
}

void __init cx2450x_init_time(void)
{
	void __iomem *freerun = IOMEM(TIMER_VALUE_REG_BASE(FREERUN_TIMER));
	unsigned int i;

	/* stop all timers the boot loader may have left running */
	for (i = 0; i < TIMERS; i++) {
		cx2450x_unlock_timer(i);
		__raw_writel(TIMER_MODE_STOP, IOMEM(TIMER_MODE_REG_BASE(i)));
	}

	__raw_writel(TIMER_PRESCALE, IOMEM(TIMER_BASE_REG_BASE(SYSTEM_TIMER)));

	/* free running, without interrupt */
	__raw_writel(TIMER_PRESCALE, IOMEM(TIMER_BASE_REG_BASE(FREERUN_TIMER)));
	__raw_writel(0xFFFFFFFF, IOMEM(TIMER_LIMIT_REG_BASE(FREERUN_TIMER)));
	__raw_writel(0, freerun);
	__raw_writel(TIMER_MODE_RUN, IOMEM(TIMER_MODE_REG_BASE(FREERUN_TIMER)));

	cx2450x_softlock_timer(SYSTEM_TIMER);
	cx2450x_softlock_timer(FREERUN_TIMER);

	clocksource_mmio_init(freerun, "cx2450x_timer7", TIMER_RATE, 200, 32,
			      clocksource_mmio_readl_up);
	setup_sched_clock(cx2450x_sched_clock, 32, TIMER_RATE);

	setup_irq(IRQ_TIMER(SYSTEM_TIMER), &cx2450x_timer_irq);
	cx2450x_clockevent.cpumask = cpumask_of(0);
	clockevents_register_device(&cx2450x_clockevent);
}
