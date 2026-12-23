// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bridge MediaTek LK /chosen/atag,videolfb-* properties to Linux's standard
 * simple-framebuffer platform device so simpledrm works without hardcoding
 * DRAM addresses that would conflict with LK's mblock reserved-memory check.
 */

#define pr_fmt(fmt) "mtk-videolfb: " fmt

#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_data/simplefb.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/types.h>

/*
 * Optional kernel command line overrides:
 *   mtk_videolfb_simplefb.fb_base=0x...
 *   mtk_videolfb_simplefb.width=720
 *   mtk_videolfb_simplefb.height=1158
 *   mtk_videolfb_simplefb.stride=2944
 *   mtk_videolfb_simplefb.format=a8r8g8b8
 */
static unsigned long long fb_base_override;
module_param_named(fb_base, fb_base_override, ullong, 0444);

static unsigned int width_override;
module_param_named(width, width_override, uint, 0444);

static unsigned int height_override;
module_param_named(height, height_override, uint, 0444);

static unsigned int stride_override;
module_param_named(stride, stride_override, uint, 0444);

static char *format_override;
module_param_named(format, format_override, charp, 0444);

static int __init mtk_videolfb_simplefb_init(void)
{
	struct device_node *chosen, *fb_node, *existing;
	struct simplefb_platform_data mode = {};
	struct platform_device *pd;
	struct resource res = {};
	u32 fb_base_l = 0, fb_base_h = 0, vram_size = 0;
	u64 fb_base;
	resource_size_t length;
	const char *fmt = "a8r8g8b8";
	int ret;

	/* Respect any static simple-framebuffer DT node (e.g. U-Boot / EFI) */
	existing = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (existing) {
		of_node_put(existing);
		return 0;
	}

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return 0;

	fb_node = of_get_compatible_child(chosen, "mediatek,videolfb-simplefb");
	if (!fb_node) {
		of_node_put(chosen);
		return 0;
	}

	of_property_read_u32(fb_node, "width", &mode.width);
	of_property_read_u32(fb_node, "height", &mode.height);
	of_property_read_u32(fb_node, "stride", &mode.stride);
	of_property_read_string(fb_node, "format", &fmt);
	mode.format = fmt;

	if (width_override)
		mode.width = width_override;
	if (height_override)
		mode.height = height_override;
	if (stride_override)
		mode.stride = stride_override;
	if (format_override && format_override[0])
		mode.format = format_override;

	if (fb_base_override) {
		fb_base = fb_base_override;
	} else {
		ret = of_property_read_u32(chosen, "atag,videolfb-fb_base_l", &fb_base_l);
		if (ret) {
			pr_info("no atag,videolfb-fb_base_l in /chosen, skipping\n");
			goto out_put;
		}
		of_property_read_u32(chosen, "atag,videolfb-fb_base_h", &fb_base_h);
		fb_base = ((u64)fb_base_h << 32) | fb_base_l;
	}

	of_property_read_u32(chosen, "atag,videolfb-vramSize", &vram_size);

	if (!fb_base || !mode.width || !mode.height || !mode.stride) {
		pr_warn("incomplete framebuffer info (base=%#llx %ux%u stride=%u)\n",
			fb_base, mode.width, mode.height, mode.stride);
		goto out_put;
	}

	length = PAGE_ALIGN((resource_size_t)mode.height * mode.stride);
	if (vram_size && length > vram_size)
		pr_warn("framebuffer size %pa exceeds atag vramSize %#x\n",
			&length, vram_size);

	res.flags = IORESOURCE_MEM;
	res.name = "mtk-videolfb";
	res.start = (resource_size_t)fb_base;
	res.end = res.start + length - 1;
	if (res.end <= res.start)
		goto out_put;

	pd = platform_device_alloc("simple-framebuffer", 0);
	if (!pd)
		goto out_put;

	ret = platform_device_add_resources(pd, &res, 1);
	if (ret)
		goto err_put_pd;

	ret = platform_device_add_data(pd, &mode, sizeof(mode));
	if (ret)
		goto err_put_pd;

	ret = platform_device_add(pd);
	if (ret)
		goto err_put_pd;

	pr_info("registered simple-framebuffer at %pa (%ux%u, stride=%u, fmt=%s)\n",
		&res.start, mode.width, mode.height, mode.stride, mode.format);

	of_node_put(fb_node);
	of_node_put(chosen);
	return 0;

err_put_pd:
	platform_device_put(pd);
	pr_err("failed to register simple-framebuffer: %d\n", ret);
out_put:
	of_node_put(fb_node);
	of_node_put(chosen);
	return 0;
}
subsys_initcall(mtk_videolfb_simplefb_init);
