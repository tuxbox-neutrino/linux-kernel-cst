/****************************************************************************
 *
 *  arch/arm/mach-pecos/mipidle.c
 *
 *  Copyright (C) 2007 Conexant Systems Inc, USA.
 *  Copyright (C) 2008 Coolstream International Limited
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
 *  Foundation, Inc., Franklin St, Fifth Floor, Boston, MA  02111-1307  USA
 *
 ****************************************************************************/

/*
 *  Count the idle time of the ARM11, reported in /proc/mipidle
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/param.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

#include <asm/proc-fns.h>

#include <mach/cx2450x.h>

#include "common.h"

#define TICKS_PER_MIN	(HZ * 60)
#define IDLE_TIMER	7	/* free running, counts microseconds */

static unsigned long idle_count;
static unsigned long idle_samples[TICKS_PER_MIN];
static unsigned int idle_index;

/* called from the timer interrupt */
void cx2450x_idle_add_count(void)
{
	idle_samples[idle_index++] = idle_count;
	if (idle_index == TICKS_PER_MIN)
		idle_index = 0;
	idle_count = 0;
}

/* idle loop: wait for an interrupt and count the cycles spent waiting */
void cx2450x_mip_idle(void)
{
	void __iomem *timer = IOMEM(TIMER_VALUE_REG_BASE(IDLE_TIMER));
	u32 pll_mhz = arm11_pll ? arm11_pll / 1000000 : 595;
	u32 start;

	start = __raw_readl(timer);
	cpu_do_idle();

	/* Nevis C runs at 594 MHz */
	idle_count += ((__raw_readl(timer) - start) * pll_mhz) / 54;
}

/* same format as the CST kernel, userspace parses it */
static int mipidle_proc_show(struct seq_file *m, void *v)
{
	unsigned int min_mips = arm11_pll ? arm11_pll : 595000000;
	unsigned int i, j, k, sum, sum2 = 0, max_mips = 0;

	seq_printf(m, "Idle MIPS for last minute:\n\n");

	i = (idle_index + 1 == TICKS_PER_MIN) ? 0 : idle_index;

	for (k = 60; k-- > 0;) {
		sum = 0;
		for (j = 0; j < HZ; j++) {
			sum += idle_samples[i++];
			if (i == TICKS_PER_MIN)
				i = 0;
		}
		seq_printf(m, "%2d: %10d\n", k, sum);
		sum2 += sum / 10000;
		if (sum < min_mips)
			min_mips = sum;
		if (sum > max_mips)
			max_mips = sum;
	}

	seq_printf(m, "Avg Idle MIPS = %5d  x 10^4\n", sum2 / 60);
	seq_printf(m, "Min Idle MIPS = %10d\n", min_mips);
	seq_printf(m, "Max Idle MIPS = %10d\n", max_mips);
	seq_printf(m, "\n");

	return 0;
}

static int mipidle_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, mipidle_proc_show, NULL);
}

static const struct file_operations mipidle_proc_fops = {
	.open		= mipidle_proc_open,
	.read		= seq_read,
	.llseek		= seq_lseek,
	.release	= single_release,
};

static int __init mipidle_proc_init(void)
{
	proc_create("mipidle", 0, NULL, &mipidle_proc_fops);
	return 0;
}
device_initcall(mipidle_proc_init);
