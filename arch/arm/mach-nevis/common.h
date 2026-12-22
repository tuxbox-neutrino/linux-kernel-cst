/*
 * arch/arm/mach-nevis/common.h
 *
 * Interfaces between the files of the nevis platform
 */
#ifndef __MACH_NEVIS_COMMON_H
#define __MACH_NEVIS_COMMON_H

struct pt_regs;

/* ARM11 clock in Hz, 0 if unknown; used by /proc/mipidle */
extern unsigned int arm11_pll;

void cx2450x_init_irq(void);
void cx2450x_handle_irq(struct pt_regs *regs);
void cx2450x_init_time(void);
void cx2450x_clk_init(void);
void cx2450x_register_devices(void);
void cx2450x_mip_idle(void);
void cx2450x_idle_add_count(void);

#endif /* __MACH_NEVIS_COMMON_H */
