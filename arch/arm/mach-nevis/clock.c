/*
 * arch/arm/mach-nevis/clock.c
 * CX2450x Clock Management
 *
 * Copyright (C) 2009 CoolStream International Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 */

#include <linux/clk.h>
#include <linux/clkdev.h>
#include <linux/export.h>
#include <linux/init.h>
#include <linux/kernel.h>

#include "common.h"

/* only the Ethernet MAC asks for its clock rate */
struct clk {
	unsigned long rate;
};

int clk_enable(struct clk *clk)
{
	return 0;
}
EXPORT_SYMBOL(clk_enable);

void clk_disable(struct clk *clk)
{
}
EXPORT_SYMBOL(clk_disable);

unsigned long clk_get_rate(struct clk *clk)
{
	return clk->rate;
}
EXPORT_SYMBOL(clk_get_rate);

static struct clk clk_25M = {
	.rate = 25 * 1000 * 1000,
};

static struct clk_lookup lookups[] = {
	CLKDEV_INIT("arcvmac", NULL, &clk_25M),
};

void __init cx2450x_clk_init(void)
{
	clkdev_add_table(lookups, ARRAY_SIZE(lookups));
}
