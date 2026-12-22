/*
 * arch/arm/mach-nevis/include/mach/kal.h
 *
 * Memory of cnxt_kal: buffers of the decoders, the display and user space.
 *
 * Reserved at boot by the kernel. The 2.6 module took nearly all memory from
 * the page allocator to find contiguous pieces of this size and then
 * ioremapped a part of it, which ARM refuses for RAM since 2.6.36 (two
 * mappings with different cache attributes). The addresses are the ones it
 * always ended up with, the last two regions are in the second DRAM bank.
 */
#ifndef __MACH_NEVIS_KAL_H
#define __MACH_NEVIS_KAL_H

#include <linux/types.h>

/* not used by the kernel, but part of its cached mapping */
#define KAL_CACHED0_PHYS	0x00c00000
#define KAL_CACHED0_SIZE	0x00200000	/*  2 MB */
#define KAL_CONTENT0_PHYS	0x01000000
#define KAL_CONTENT0_SIZE	0x05400000	/* 84 MB */
#define KAL_CONTENT1_PHYS	0x10000000
#define KAL_CONTENT1_SIZE	0x02700000	/* 39 MB */

/* not mapped by the kernel at all, for ioremap() */
#define KAL_UNCACHED0_PHYS	0x06400000
#define KAL_UNCACHED0_SIZE	0x05f00000	/* 95 MB */
#define KAL_UNCACHED1_PHYS	0x12700000
#define KAL_UNCACHED1_SIZE	0x01400000	/* 20 MB */

/* false if the box has less memory than the regions need */
extern bool nevis_kal_mem_reserved;

#endif /* __MACH_NEVIS_KAL_H */
