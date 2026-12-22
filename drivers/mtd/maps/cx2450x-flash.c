/*======================================================================

    drivers/mtd/maps/cx2450x-flash.c
    map driver for CFI compliant NOR-flashes connected to an
    Conexant CX2450x SoC

    copyright (C) 2008 Coolstream International Limited

   This program is free software; you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation; either version 2 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program; if not, write to the Free Software
   Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

======================================================================*/

#include <linux/init.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mtd/map.h>
#include <linux/mtd/mtd.h>
#include <linux/mtd/partitions.h>

#include <mach/cx2450x.h>
#include <mach/memmap.h>

#define DRIVER_NAME		"cx2450xflash"
#define ROM_DESC_PRESENT_N	0x80000000	/* 0: ROM is present */
#define ROM_DESC_BUS_WIDTH(x)	(((x) & 0x00000030) >> 4)	/* bytes */
#define ROM_DESC_PROGRAM	0x00800000	/* write mode */
#define ROM_BANKS		4

static struct map_info cx2450x_map = {
	.name		= DRIVER_NAME,	/* mtdparts= refers to this name */
};
static struct mtd_info *cx2450x_mtd;
static unsigned int num_banks;

/* used if the command line has no mtdparts= */
static const struct mtd_partition default_partitions[] = {
	{
		.name	= "Bootloader",
		.offset	= 0,
		.size	= 0x00060000,	/* 384K */
	}, {
		.name	= "Bootloader Splash Image",
		.offset	= 0x00060000,
		.size	= 0x00020000,	/* 128K */
	}, {
		.name	= "Compressed Kernel",
		.offset	= 0x00080000,
		.size	= 0x00400000,
	}, {
		.name	= "systemFS",
		.offset	= 0x00480000,
		.size	= 0x01B80000,
	}
};

static inline void rom_desc_update(u32 reg, u32 set, u32 clear)
{
	writel((readl(IOMEM(reg)) | set) & ~clear, IOMEM(reg));
}

static map_word cx2450x_map_read(struct map_info *map, unsigned long ofs)
{
	map_word r;

	r.x[0] = readw(map->virt + ofs);
	return r;
}

static void cx2450x_map_write(struct map_info *map, const map_word datum,
			      unsigned long ofs)
{
	rom_desc_update(PCI_ROM_DESC0_REG, ROM_DESC_PROGRAM, 0);
	rom_desc_update(PCI_ISAROM_DESC1_REG, ROM_DESC_PROGRAM, 0);
	writew(datum.x[0], map->virt + ofs);
	rom_desc_update(PCI_ROM_DESC0_REG, 0, ROM_DESC_PROGRAM);
	rom_desc_update(PCI_ISAROM_DESC1_REG, 0, ROM_DESC_PROGRAM);
	mb();
}

/* 16 bit accesses only: wider reads return garbage in write mode */
static void cx2450x_map_copy_from(struct map_info *map, void *to,
				  unsigned long from, ssize_t len)
{
	u8 *buf = to;
	u16 val;

	while (len-- > 0) {
		val = readw(map->virt + (from & ~1UL));
		*buf++ = (from & 1) ? val >> 8 : val & 0xff;
		from++;
	}
}

static void cx2450x_map_copy_to(struct map_info *map, unsigned long to,
				const void *from, ssize_t len)
{
	const u8 *buf = from;
	map_word w;

	while (len-- > 0) {
		w = cx2450x_map_read(map, to & ~1UL);
		if (to & 1)
			w.x[0] = (w.x[0] & 0x00ff) | (*buf++ << 8);
		else
			w.x[0] = (w.x[0] & 0xff00) | *buf++;
		cx2450x_map_write(map, w, to & ~1UL);
		to++;
	}
}

/* no use count for nested calls: cx2450x_map_write() sets the mode itself */
static void cx2450x_set_vpp(struct map_info *map, int on)
{
	u32 bank;

	for (bank = 0; bank < num_banks; bank++)
		rom_desc_update(ROM_DESC_REG_BASE(bank),
				on ? ROM_DESC_PROGRAM : 0,
				on ? 0 : ROM_DESC_PROGRAM);
}

/*
 * The boot loader describes up to four flash banks, which must follow each
 * other from FLASH_PHYS_BASE. Returns the size and sets the bus width.
 */
static u32 __init cx2450x_probe_banks(u32 *bankwidth)
{
	u32 size = 0, start = FLASH_PHYS_BASE;
	u32 desc, map, width, b_start, b_size;
	int bank;

	for (bank = 0; bank < ROM_BANKS; bank++) {
		desc = readl(IOMEM(ROM_DESC_REG_BASE(bank)));
		width = ROM_DESC_BUS_WIDTH(desc);
		if ((desc & ROM_DESC_PRESENT_N) || (width != 1 && width != 2))
			break;

		map = readl(IOMEM(ROM_MAP_REG_BASE(bank)));
		b_start = (map & 0x0FFF0000) + FLASH_PHYS_BASE;
		b_size = (0x1000 - (map & 0x00000FFF)) * 0x00010000;
		if (b_start != start || b_size < 0x00010000) {
			pr_err(DRIVER_NAME ": bank %d starts at 0x%08x, expected 0x%08x\n",
			       bank, b_start, start);
			break;
		}

		if (bank == 0)
			*bankwidth = width;
		size += b_size;
		start += b_size;
		num_banks++;
	}

	return size;
}

static int __init cx2450x_flash_init(void)
{
	static const char * const probes[] = { "cmdlinepart", NULL };
	u32 bankwidth = 0, size;
	int err;

	size = cx2450x_probe_banks(&bankwidth);
	if (!size) {
		pr_err(DRIVER_NAME ": no flash described by the boot loader\n");
		return -ENODEV;
	}

	if (!request_mem_region(FLASH_PHYS_BASE, size, DRIVER_NAME))
		return -EBUSY;

	cx2450x_map.virt = ioremap(FLASH_PHYS_BASE, size);
	if (!cx2450x_map.virt) {
		err = -ENOMEM;
		goto err_release;
	}

	cx2450x_map.phys = FLASH_PHYS_BASE;
	cx2450x_map.size = size;
	cx2450x_map.bankwidth = bankwidth;
	cx2450x_map.read = cx2450x_map_read;
	cx2450x_map.write = cx2450x_map_write;
	cx2450x_map.copy_from = cx2450x_map_copy_from;
	cx2450x_map.copy_to = cx2450x_map_copy_to;
	cx2450x_map.set_vpp = cx2450x_set_vpp;

	/* ROM extension descriptor of bank 0 */
	writel(0x1000, IOMEM(PCI_ROM_DESC0_REG2));

	/* CFI does not enable VPP for the probe */
	cx2450x_set_vpp(&cx2450x_map, 1);
	cx2450x_mtd = do_map_probe("cfi_probe", &cx2450x_map);
	cx2450x_set_vpp(&cx2450x_map, 0);
	if (!cx2450x_mtd) {
		err = -ENXIO;
		goto err_unmap;
	}
	cx2450x_mtd->owner = THIS_MODULE;

	err = mtd_device_parse_register(cx2450x_mtd, probes, NULL,
					default_partitions,
					ARRAY_SIZE(default_partitions));
	if (err)
		goto err_destroy;

	return 0;

err_destroy:
	map_destroy(cx2450x_mtd);
err_unmap:
	iounmap(cx2450x_map.virt);
err_release:
	release_mem_region(FLASH_PHYS_BASE, size);
	return err;
}

static void __exit cx2450x_flash_exit(void)
{
	mtd_device_unregister(cx2450x_mtd);
	map_destroy(cx2450x_mtd);
	iounmap(cx2450x_map.virt);
	release_mem_region(FLASH_PHYS_BASE, cx2450x_map.size);
}

module_init(cx2450x_flash_init);
module_exit(cx2450x_flash_exit);

MODULE_AUTHOR("Coolstream International Limited");
MODULE_DESCRIPTION("Conexant CX2450x CFI MTD map driver");
MODULE_LICENSE("GPL");
