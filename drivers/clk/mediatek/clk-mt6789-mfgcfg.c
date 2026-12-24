// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Copyright (c) 2026 sysretq0
 *
 * MediaTek MT6789 MFGCFG (GPU top config) clock gate driver.
 */

#include <linux/cleanup.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/mediatek,mt6789-clk.h>

#define MT6789_MFGCFG_NR_CLK		1

#define MFG_CG_CON			0x00
#define MFG_CG_SET			0x04
#define MFG_CG_CLR			0x08
#define MFG_CG_BG3D_BIT			BIT(0)

#define MFG_ASYNC_CON			0x20
#define MFG_ASYNC_CON_CG_MASK		(BIT(22) | BIT(23) | BIT(24) | BIT(25))
#define MFG_ASYNC_CON_1			0x24
#define MFG_ASYNC_CON_1_FAXI_EN		BIT(0)
#define MFG_GLOBAL_CON			0xb0
#define MFG_GLOBAL_CON_FREE_RUN_CLR	(BIT(8) | BIT(9) | BIT(10))
#define MFG_GLOBAL_CON_PWR_CG_FREE_RUN	BIT(19)
#define MFG_QCHANNEL_CON		0xb4
#define MFG_QCHANNEL_ENABLE		BIT(4)
#define MFG_TIMESTAMP			0x130
#define MFG_TIMESTAMP_EN		(BIT(0) | BIT(1))
#define MFG_I2M_PROTECTOR_CFG_00	0xf60
#define MFG_I2M_GPM_ENABLE		BIT(0)

/*
 * Note: this driver intentionally does not use mtk_clk_simple_probe() or
 * clk-core runtime PM (power-domains on mfgcfg):
 *  1) MFG1 power-off resets MFG_TOP_CONFIG, so enable() must re-apply the
 *     five external CG / AXI bridge registers in addition to clearing CG_CON.
 *  2) Panfrost calls clk_prepare() once at probe and keeps the clock prepared
 *     across runtime suspend; enabling clk-core RPM would pin MFG1 ON forever.
 *  3) is_enabled() reads hardware MFG_CG_CON only while enabled (MFG1 active),
 *     avoiding unclocked AXI hangs during clk_summary / clk_disable_unused.
 */
struct mt6789_mfgcfg_clk {
	struct clk_hw hw;
	void __iomem *base;
	spinlock_t lock; /* protects enabled state and CG registers */
	bool enabled;
};

static inline struct mt6789_mfgcfg_clk *to_mt6789_mfgcfg(struct clk_hw *hw)
{
	return container_of(hw, struct mt6789_mfgcfg_clk, hw);
}

static void mt6789_mfgcfg_external_cg_init(void __iomem *base)
{
	u32 val;

	val = readl(base + MFG_ASYNC_CON);
	val |= MFG_ASYNC_CON_CG_MASK;
	writel(val, base + MFG_ASYNC_CON);

	val = readl(base + MFG_GLOBAL_CON);
	val &= ~MFG_GLOBAL_CON_FREE_RUN_CLR;
	val |= MFG_GLOBAL_CON_PWR_CG_FREE_RUN;
	writel(val, base + MFG_GLOBAL_CON);

	val = readl(base + MFG_QCHANNEL_CON);
	val |= MFG_QCHANNEL_ENABLE;
	writel(val, base + MFG_QCHANNEL_CON);

	val = readl(base + MFG_ASYNC_CON_1);
	val |= MFG_ASYNC_CON_1_FAXI_EN;
	writel(val, base + MFG_ASYNC_CON_1);

	val = readl(base + MFG_I2M_PROTECTOR_CFG_00);
	val |= MFG_I2M_GPM_ENABLE;
	writel(val, base + MFG_I2M_PROTECTOR_CFG_00);

	/*
	 * Route the SoC arch-timer TSVALUEB bus into Mali GPU_TIMESTAMP so
	 * Panfrost SYSTEM_TIMESTAMP queries, VK_KHR_calibrated_timestamps,
	 * VK_KHR_shader_clock (device scope), and VK_QUERY_TYPE_TIMESTAMP work.
	 */
	writel(MFG_TIMESTAMP_EN, base + MFG_TIMESTAMP);
}

static int mt6789_mfgcfg_enable(struct clk_hw *hw)
{
	struct mt6789_mfgcfg_clk *mfg = to_mt6789_mfgcfg(hw);

	guard(spinlock_irqsave)(&mfg->lock);
	writel(MFG_CG_BG3D_BIT, mfg->base + MFG_CG_CLR);
	mt6789_mfgcfg_external_cg_init(mfg->base);
	mfg->enabled = true;

	return 0;
}

static void mt6789_mfgcfg_disable(struct clk_hw *hw)
{
	struct mt6789_mfgcfg_clk *mfg = to_mt6789_mfgcfg(hw);

	guard(spinlock_irqsave)(&mfg->lock);
	mfg->enabled = false;
	writel(MFG_CG_BG3D_BIT, mfg->base + MFG_CG_SET);
}

static int mt6789_mfgcfg_is_enabled(struct clk_hw *hw)
{
	struct mt6789_mfgcfg_clk *mfg = to_mt6789_mfgcfg(hw);

	guard(spinlock_irqsave)(&mfg->lock);
	if (mfg->enabled)
		return !(readl(mfg->base + MFG_CG_CON) & MFG_CG_BG3D_BIT);

	return 0;
}

static const struct clk_ops mt6789_mfgcfg_ops = {
	.enable = mt6789_mfgcfg_enable,
	.disable = mt6789_mfgcfg_disable,
	.is_enabled = mt6789_mfgcfg_is_enabled,
};

static const struct clk_parent_data mt6789_mfgcfg_parent = {
	.name = "mfg_pll_sel",
};

static int clk_mt6789_mfgcfg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct mt6789_mfgcfg_clk *mfg;
	struct clk_init_data init = {
		.name = "mfgcfg_bg3d",
		.ops = &mt6789_mfgcfg_ops,
		.parent_data = &mt6789_mfgcfg_parent,
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	};
	int ret;

	mfg = devm_kzalloc_obj(dev, *mfg);
	if (!mfg)
		return -ENOMEM;

	spin_lock_init(&mfg->lock);

	mfg->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mfg->base))
		return PTR_ERR(mfg->base);

	mfg->hw.init = &init;
	ret = devm_clk_hw_register(dev, &mfg->hw);
	if (ret)
		return ret;

	clk_data = devm_kzalloc_flex(dev, *clk_data, hws, MT6789_MFGCFG_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	clk_data->num = MT6789_MFGCFG_NR_CLK;
	clk_data->hws[CLK_MFGCFG_BG3D] = &mfg->hw;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_data);
}

static const struct of_device_id of_match_clk_mt6789_mfgcfg[] = {
	{ .compatible = "mediatek,mt6789-mfgcfg" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6789_mfgcfg);

static struct platform_driver clk_mt6789_mfgcfg_drv = {
	.probe = clk_mt6789_mfgcfg_probe,
	.driver = {
		.name = "clk-mt6789-mfgcfg",
		.of_match_table = of_match_clk_mt6789_mfgcfg,
	},
};
module_platform_driver(clk_mt6789_mfgcfg_drv);

MODULE_DESCRIPTION("MediaTek MT6789 GPU MFGCFG clock driver");
MODULE_LICENSE("GPL");
