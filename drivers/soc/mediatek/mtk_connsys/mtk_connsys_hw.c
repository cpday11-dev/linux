// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CONNSYS Hardware Power, EMI, PMIC, A-Die, and Sleep Control
 *
 * Implements the exact MT6789 (SOC2_2 + MT6631/MT6635) power-on, power-off,
 * A-die RF SPI identification, direct EMI ROM patch loading, MT6358/MT6366
 * PMIC HW0 low-power rail programming, dedicated FW log IRQ, and s2idle
 * deep-standby telemetry.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <linux/soc/mediatek/mtk_ccci.h>

#include "mtk_connsys_internal.h"

static inline void consys_rmw(void __iomem *base, u32 off, u32 mask, u32 val)
{
	u32 tmp = readl(base + off);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, base + off);
}

static irqreturn_t mtk_connsys_bgf_irq(int irq, void *data)
{
	struct mtk_connsys_dev *connsys = data;

	mtk_connsys_hw_ack_bgf_irq(connsys);
	disable_irq_nosync(irq);
	connsys->stp.bgf_irq_enabled = false;
	mtk_stp_psm_bgf_irq(connsys);

	return IRQ_HANDLED;
}

static irqreturn_t mtk_connsys_log_irq(int irq, void *data)
{
	struct mtk_connsys_dev *connsys = data;
	unsigned long flags;

	if (connsys->emi_log_virt) {
		u32 cnt = readl(connsys->emi_log_virt + CONNLOG_IRQ_CNT_OFF);

		writel(cnt + 1, connsys->emi_log_virt + CONNLOG_IRQ_CNT_OFF);
	}

	if (spin_trylock_irqsave(&connsys->pwr_off_lock, flags)) {
		if (atomic_read(&connsys->powered)) {
			void __iomem *mcu = connsys->regs[CONSYS_REG_MCU];

			consys_rmw(mcu, MCU_CONN2AP_SW_IRQ_CLR,
				   0x0F000000U, 0x0F000000U);
			(void)readl(mcu + MCU_CONN2AP_SW_IRQ_STA);
		}
		spin_unlock_irqrestore(&connsys->pwr_off_lock, flags);
	}

	return IRQ_HANDLED;
}

void mtk_connsys_hw_ack_bgf_irq(struct mtk_connsys_dev *connsys)
{
	if (connsys->conn_btif0_base)
		writel(0x1, connsys->conn_btif0_base + CONN_MCU_BTIF_WAK);
}

void mtk_connsys_hw_bgf_irq_ctrl(struct mtk_connsys_dev *connsys, bool en)
{
	if (connsys->bgf_irq < 0)
		return;

	if (en && !connsys->stp.bgf_irq_enabled) {
		connsys->stp.bgf_irq_enabled = true;
		enable_irq(connsys->bgf_irq);
	} else if (!en && connsys->stp.bgf_irq_enabled) {
		connsys->stp.bgf_irq_enabled = false;
		disable_irq_nosync(connsys->bgf_irq);
	}
}

void mtk_connsys_hw_set_log_ap_state(struct mtk_connsys_dev *connsys, u32 st)
{
	if (connsys->emi_log_virt)
		writel(st, connsys->emi_log_virt + CONNLOG_AP_STATE_OFF);
}

static void mtk_connsys_init_log_emi(struct mtk_connsys_dev *connsys)
{
	void __iomem *log = connsys->emi_log_virt;

	if (!log)
		return;

	memset_io(log, 0, CONSYS_EMI_LOG_SIZE);
	/* Standard 64-byte dedicated FW log ring layout */
	writel(0x00040, log + 0x00);	/* MCU base */
	writel(0x04000, log + 0x04);	/* MCU size (16 KiB) */
	writel(0x04080, log + 0x08);	/* WIFI base */
	writel(0x10000, log + 0x0C);	/* WIFI size (64 KiB) */
	writel(0x140C0, log + 0x10);	/* BT base */
	writel(0x10000, log + 0x14);	/* BT size (64 KiB) */
	writel(0x24100, log + 0x18);	/* GPS base */
	writel(0x08000, log + 0x1C);	/* GPS size (32 KiB) */
	writel(1, log + CONNLOG_AP_STATE_OFF);
	memcpy_toio(log + CONNLOG_READY_PAT_OFF, "EMIFWLOG", 8);
}

static void mtk_connsys_set_emi_remap(struct mtk_connsys_dev *connsys)
{
	void __iomem *infra = connsys->regs[CONSYS_REG_INFRACFG_AO];

	consys_rmw(infra, INFRA_EMI_MAPPING, INFRA_EMI_REMAP_MASK,
		   (u32)(connsys->emi_phys >> 16));
	consys_rmw(infra, INFRA_EMI_PERI_MAPPING, INFRA_EMI_REMAP_MASK,
		   MT6789_PERICFG_PHYS >> 16);
	mtk_connsys_hw_set_md_consys_emi(connsys);
}

void mtk_connsys_hw_set_md_consys_emi(struct mtk_connsys_dev *connsys)
{
	void __iomem *infra = connsys->regs[CONSYS_REG_INFRACFG_AO];
	phys_addr_t md_phys = 0;
	size_t md_size = 0;

	if (!mtk_ccci_get_consys_smem(&md_phys, &md_size) && md_size > 0) {
		consys_rmw(infra, INFRA_EMI_AP_MD_MAPPING, INFRA_EMI_REMAP_MASK,
			   (u32)(md_phys >> 16));
		dev_dbg(connsys->dev, "Mapped CONSYS-MD SMEM %pa (size %zu)\n",
			&md_phys, md_size);
	}
}

void mtk_connsys_hw_clear_con_sta(struct mtk_connsys_dev *connsys)
{
	void __iomem *infra = connsys->regs[CONSYS_REG_INFRACFG_AO];

	if (infra)
		writel(0, infra + INFRA_CON_STA_REG);
}

/* =========================================================================
 * PMIC & Regulator Controls (MT6358/MT6366 + MT6631/MT6635)
 * ========================================================================= */
static void mtk_connsys_vcn28_hw_mode(struct mtk_connsys_dev *connsys, bool hw)
{
	if (!connsys->pmic_regmap || connsys->adie_id == MTK_CONNSYS_ADIE_MT6635)
		return;

	if (hw)
		regmap_write(connsys->pmic_regmap, PMIC_VCN28_OP_EN_SET_ADDR, 1);
	else
		regmap_write(connsys->pmic_regmap, PMIC_VCN28_OP_EN_CLR_ADDR, 1);
	regmap_write(connsys->pmic_regmap, PMIC_VCN28_HW0_OP_CFG_ADDR, 0);
}

void mtk_connsys_hw_vcn28_ctrl(struct mtk_connsys_dev *connsys, bool on)
{
	if (!connsys->vcn28 || connsys->adie_id == MTK_CONNSYS_ADIE_MT6635)
		return;

	if (on) {
		if (connsys->pmic_regmap) {
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN28_OP_EN_ADDR, 0x3);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN28_HW0_OP_CFG_ADDR, 0x0);
		}
		regulator_set_voltage(connsys->vcn28, 2800000, 2800000);
		if (regulator_enable(connsys->vcn28))
			dev_warn(connsys->dev, "failed to enable vcn28\n");
	} else {
		if (connsys->pmic_regmap) {
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN28_OP_EN_ADDR, 0x0);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN28_HW0_OP_CFG_ADDR, 0x0);
		}
		regulator_disable(connsys->vcn28);
	}
}

static void mtk_connsys_vcn13_ctrl(struct mtk_connsys_dev *connsys, bool on)
{
	if (!connsys->gpio_base || !connsys->pmic_regmap)
		return;

	/* GPIO68 external VCN13 LDO enable */
	consys_rmw(connsys->gpio_base, GPIO_MODE8, 0x000F0000U, 0);
	consys_rmw(connsys->gpio_base, GPIO_DIR2, BIT(4), BIT(4));

	if (on) {
		if (!connsys->vs2_saved) {
			regmap_read(connsys->pmic_regmap,
				    PMIC_VS2_VOTER_VOSEL_ADDR,
				    &connsys->vs2_voter_vosel_orig);
			regmap_read(connsys->pmic_regmap, PMIC_VS2_VOSEL_ADDR,
				    &connsys->vs2_vosel_orig);
			regmap_read(connsys->pmic_regmap,
				    PMIC_VS2_VOSEL_SLEEP_ADDR,
				    &connsys->vs2_vosel_sleep_orig);
			connsys->vs2_saved = true;
		}
		regmap_write(connsys->pmic_regmap, PMIC_VS2_VOTER_VOSEL_ADDR, 0x46);
		regmap_write(connsys->pmic_regmap, PMIC_VS2_VOSEL_ADDR, 0x4D);
		regmap_write(connsys->pmic_regmap, PMIC_VS2_VOTER_EN_SET_ADDR, 0x10);
		regmap_write(connsys->pmic_regmap, PMIC_VS2_VOSEL_SLEEP_ADDR, 0x46);
		consys_rmw(connsys->gpio_base, GPIO_DOUT2, BIT(4), BIT(4));
	} else {
		consys_rmw(connsys->gpio_base, GPIO_DOUT2, BIT(4), 0);
		if (connsys->vs2_saved) {
			regmap_write(connsys->pmic_regmap,
				     PMIC_VS2_VOTER_EN_CLR_ADDR, 0x10);
			regmap_write(connsys->pmic_regmap, PMIC_VS2_VOSEL_ADDR,
				     connsys->vs2_vosel_orig);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VS2_VOSEL_SLEEP_ADDR,
				     connsys->vs2_vosel_sleep_orig);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VS2_VOTER_VOSEL_ADDR,
				     connsys->vs2_voter_vosel_orig);
		}
	}
}

static void mtk_connsys_vcn33_mt6631_ctrl(struct mtk_connsys_dev *connsys,
					  bool on)
{
	u32 uv = connsys->cfg.vcn33_uv ?: 3300000;

	if (!connsys->vcn33_bt)
		return;

	if (on) {
		regulator_set_voltage(connsys->vcn33_bt, uv, uv);
		if (regulator_enable(connsys->vcn33_bt))
			dev_warn(connsys->dev, "failed to enable vcn33\n");
		if (connsys->pmic_regmap) {
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN33_EN_0_ADDR, 0x1);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN33_OP_EN_ADDR, 0x3);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN33_HW0_OP_CFG_ADDR, 0x2);
		}
	} else {
		regulator_disable(connsys->vcn33_bt);
	}
}

void mtk_connsys_hw_paldo_ctrl(struct mtk_connsys_dev *connsys,
			       enum mtk_connsys_func func, bool on)
{
	struct regulator *reg;
	u32 uv = connsys->cfg.vcn33_uv ?: 3300000;

	/* On MT6631, VCN33 is kept on alongside VCN18 in HW0 LP mode */
	if (connsys->adie_id != MTK_CONNSYS_ADIE_MT6635)
		return;

	reg = (func == MTK_CONNSYS_FUNC_WIFI) ?
		connsys->vcn33_wifi : connsys->vcn33_bt;
	if (!reg)
		return;

	if (connsys->pmic_regmap)
		regmap_write(connsys->pmic_regmap,
			     PMIC_VCN33_HW0_OP_CFG_ADDR, 0x0);

	if (on) {
		regulator_set_voltage(reg, uv, uv);
		if (regulator_enable(reg))
			dev_warn(connsys->dev, "failed to enable paldo %d\n", func);
	} else {
		regulator_disable(reg);
	}
}

static void mtk_connsys_vcn18_ctrl(struct mtk_connsys_dev *connsys,
				   u32 adie_hint, bool on)
{
	if (on) {
		if (connsys->pmic_regmap) {
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN18_EN_ADDR, 0x1);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN18_OP_EN_ADDR, 0x3);
			regmap_write(connsys->pmic_regmap,
				     PMIC_VCN18_HW0_OP_CFG_ADDR, 0x2);
		}
		if (connsys->vcn18) {
			regulator_set_voltage(connsys->vcn18, 1800000, 1800000);
			if (regulator_enable(connsys->vcn18))
				dev_warn(connsys->dev, "failed to enable vcn18\n");
		}
		if (adie_hint == MTK_CONNSYS_ADIE_MT6631)
			mtk_connsys_vcn33_mt6631_ctrl(connsys, true);
		else if (adie_hint == MTK_CONNSYS_ADIE_MT6635)
			mtk_connsys_vcn13_ctrl(connsys, true);
	} else {
		if (adie_hint == MTK_CONNSYS_ADIE_MT6631)
			mtk_connsys_vcn33_mt6631_ctrl(connsys, false);
		else if (adie_hint == MTK_CONNSYS_ADIE_MT6635)
			mtk_connsys_vcn13_ctrl(connsys, false);
		udelay(300);
		if (connsys->vcn18)
			regulator_disable(connsys->vcn18);
	}
}

static void mtk_connsys_set_if_pinmux(struct mtk_connsys_dev *connsys, bool on)
{
	if (!connsys->gpio_base || !connsys->iocfg_rt_base)
		return;

	if (on) {
		consys_rmw(connsys->gpio_base, GPIO_MODE22,
			   0x77777770U, 0x11111110U);
		consys_rmw(connsys->gpio_base, GPIO_MODE23,
			   0x00000077U, 0x00000011U);
		consys_rmw(connsys->iocfg_rt_base, IOCFG_RT_DRV_CFG1,
			   0x3FFFFFF8U, 0x00009048U);
	} else {
		consys_rmw(connsys->gpio_base, GPIO_MODE22, 0x77777770U, 0);
		consys_rmw(connsys->gpio_base, GPIO_MODE23, 0x00000077U, 0);
	}
}

static void mtk_connsys_set_xo_osc_ctrl(struct mtk_connsys_dev *connsys)
{
	void __iomem *misc_on = connsys->regs[CONSYS_REG_TOP_MISC_ON];

	/* Legacy XO mode (RC mode disabled on MT6789) */
	consys_rmw(misc_on, TOP_MISC_ON_RC_OSC_CTL_0, BIT(7), 0);
	if (connsys->cfg.co_clock_flag) {
		consys_rmw(misc_on, TOP_MISC_ON_OSC_CTL_2, 0x0000FF00U, 0x0600U);
		consys_rmw(misc_on, TOP_MISC_ON_OSC_CTL, 0x0000FFFFU, 0x0708U);
		consys_rmw(misc_on, TOP_MISC_ON_OSC_CTL_2, BIT(0), 0);
	}
}

static int mtk_connsys_mtcmos_ctrl(struct mtk_connsys_dev *connsys, bool on)
{
	int ret;

	if (on) {
		mtk_connsys_set_emi_remap(connsys);

		ret = clk_prepare_enable(connsys->ccif_clk);
		if (ret) {
			dev_err(connsys->dev, "enable ccif clock failed: %d\n", ret);
			return ret;
		}

		ret = pm_runtime_resume_and_get(connsys->dev);
		if (ret) {
			dev_err(connsys->dev, "CONN power-domain ON failed: %d\n",
				ret);
			clk_disable_unprepare(connsys->ccif_clk);
			return ret;
		}

		/*
		 * Keep CON_STA_REG (0x10001C14) at 0 to stay safe against MD1
		 * MCIF races; ACTIVE_WAKEUP genpd keeps CONN domain ON in s2idle.
		 */
		device_init_wakeup(connsys->dev, true);
		writel(0, connsys->regs[CONSYS_REG_INFRACFG_AO] + INFRA_CON_STA_REG);
		atomic_set(&connsys->powered, 1);
		mdelay(5);
		return 0;
	}

	scoped_guard(spinlock_irqsave, &connsys->pwr_off_lock)
		atomic_set(&connsys->powered, 0);

	writel(0, connsys->regs[CONSYS_REG_INFRACFG_AO] + INFRA_CON_STA_REG);
	device_init_wakeup(connsys->dev, false);
	pm_runtime_put_sync(connsys->dev);
	udelay(100);
	writel(0xFF, connsys->regs[CONSYS_REG_AP_PCCIF4] + AP_PCCIF4_ACK);
	clk_disable_unprepare(connsys->ccif_clk);

	return 0;
}

static int mtk_connsys_poll_chipid(struct mtk_connsys_dev *connsys)
{
	void __iomem *misc_off = connsys->regs[CONSYS_REG_TOP_MISC_OFF];
	void __iomem *mcu = connsys->regs[CONSYS_REG_MCU];
	u32 ver = 0;
	int i;

	for (i = 0; i < 11; i++) {
		ver = readl(misc_off + TOP_MISC_OFF_CONNSYS_VER);
		if (ver == MT6789_CONN_HW_VER)
			break;
		msleep(20);
	}
	if (ver != MT6789_CONN_HW_VER) {
		dev_err(connsys->dev, "CONNSYS HW ver poll failed (got 0x%08x)\n",
			ver);
		return -EIO;
	}

	connsys->hw_ver = readl(mcu + MCU_HW_VER) & 0xFFFF;
	connsys->fw_ver = readl(mcu + MCU_FW_VER) & 0xFFFF;
	dev_dbg(connsys->dev, "CONNSYS chipid OK: ver=0x%08x hw=0x%04x fw=0x%04x cfg=0x%x\n",
		ver, connsys->hw_ver, connsys->fw_ver,
		readl(misc_off + TOP_MISC_OFF_CONNSYS_CFG));
	return 0;
}

/* =========================================================================
 * A-Die RF SPI Detection (MT6631 vs MT6635)
 * ========================================================================= */
static u32 mtk_connsys_probe_adie_once(struct mtk_connsys_dev *connsys,
				       u32 candidate)
{
	void __iomem *rf_spi;
	void __iomem *misc_on = connsys->regs[CONSYS_REG_TOP_MISC_ON];
	u32 val, chipid = 0;
	int ret;

	rf_spi = ioremap(MT6789_CONN_RF_SPI_BASE, MT6789_CONN_RF_SPI_SIZE);
	if (!rf_spi)
		return 0;

	if (connsys->vcn18) {
		regulator_set_voltage(connsys->vcn18, 1800000, 1800000);
		if (regulator_enable(connsys->vcn18))
			dev_warn(connsys->dev, "adie probe: vcn18 enable failed\n");
	}
	udelay(300);

	if (candidate == MTK_CONNSYS_ADIE_MT6635)
		mtk_connsys_vcn13_ctrl(connsys, true);
	if (!connsys->cfg.co_clock_flag)
		mtk_connsys_hw_vcn28_ctrl(connsys, true);

	mtk_connsys_set_if_pinmux(connsys, true);
	udelay(150);

	consys_rmw(connsys->regs[CONSYS_REG_TOPRGU], TOPRGU_WDT_SWSYSRST,
		   TOPRGU_SWSYSRST_MASK,
		   TOPRGU_SWSYSRST_KEY | TOPRGU_SWSYSRST_CONN_BIT);
	consys_rmw(connsys->regs[CONSYS_REG_SPM], SPM_POWERON_CONFIG_EN,
		   SPM_POWERON_CONFIG_MASK, SPM_POWERON_CONFIG_KEY);

	ret = mtk_connsys_mtcmos_ctrl(connsys, true);
	if (ret)
		goto out_power;
	udelay(10);

	if (mtk_connsys_poll_chipid(connsys))
		goto out_mtcmos;

	consys_rmw(misc_on, TOP_MISC_ON_EMI_SLPPROT_EN, BIT(0), BIT(0));
	mtk_connsys_set_xo_osc_ctrl(connsys);

	/* Read A-die ID over CONNSYS RF SPI */
	consys_rmw(misc_on, TOP_MISC_ON_ADIE_CTL, BIT(0), BIT(0));
	if (readl_poll_timeout(rf_spi + RF_SPI_STA, val, !(val & BIT(0)),
			       500, 5000)) {
		dev_warn(connsys->dev, "RF SPI busy before A-die read\n");
		goto out_spi;
	}

	writel(candidate == MTK_CONNSYS_ADIE_MT6635 ?
	       RF_SPI_ADIE_6635_ADDR : RF_SPI_ADIE_6631_ADDR,
	       rf_spi + RF_SPI_TOP_ADDR);
	writel(0, rf_spi + RF_SPI_TOP_WDAT);

	if (readl_poll_timeout(rf_spi + RF_SPI_STA, val, !(val & BIT(5)),
			       500, 5000)) {
		dev_warn(connsys->dev, "RF SPI read timeout for 0x%x\n",
			 candidate);
		goto out_spi;
	}

	chipid = readl(rf_spi + RF_SPI_TOP_RDAT) >> 16;

out_spi:
	consys_rmw(misc_on, TOP_MISC_ON_ADIE_CTL, BIT(0), 0);
out_mtcmos:
	mtk_connsys_mtcmos_ctrl(connsys, false);
out_power:
	mtk_connsys_set_if_pinmux(connsys, false);
	if (!connsys->cfg.co_clock_flag)
		mtk_connsys_hw_vcn28_ctrl(connsys, false);
	if (candidate == MTK_CONNSYS_ADIE_MT6635)
		mtk_connsys_vcn13_ctrl(connsys, false);
	udelay(300);
	if (connsys->vcn18)
		regulator_disable(connsys->vcn18);
	iounmap(rf_spi);

	return chipid;
}

int mtk_connsys_hw_detect_adie(struct mtk_connsys_dev *connsys)
{
	static const u32 candidates[] = {
		MTK_CONNSYS_ADIE_MT6631,
		MTK_CONNSYS_ADIE_MT6635,
	};
	int attempt, i;

	if (connsys->adie_id)
		return 0;

	for (attempt = 0; attempt < 3; attempt++) {
		for (i = 0; i < ARRAY_SIZE(candidates); i++) {
			u32 id = mtk_connsys_probe_adie_once(connsys,
							     candidates[i]);

			if (id == candidates[i]) {
				connsys->adie_id = id;
				dev_info(connsys->dev,
					 "Detected CONNSYS A-die MT%04x (flavor '%c')\n",
					 id, mtk_connsys_get_fw_flavor(connsys));
				return 0;
			}
		}
	}

	dev_err(connsys->dev, "Failed to detect CONNSYS A-die (MT6631/MT6635)\n");
	return -ENODEV;
}

/* =========================================================================
 * Direct EMI ROM Patch Loader (48-byte header stripped)
 * ========================================================================= */
static int mtk_connsys_load_one_patch(struct mtk_connsys_dev *connsys,
				      const char *subsys, u32 emi_off,
				      u32 buildtime_off)
{
	char name[64];
	const struct firmware *fw;
	const struct mtk_connsys_rom_patch_hdr *hdr;
	size_t body_len;
	int ret;

	snprintf(name, sizeof(name), "soc2_2_ram_%s_1%c_1_hdr.bin",
		 subsys, mtk_connsys_get_fw_flavor(connsys));

	ret = request_firmware(&fw, name, connsys->dev);
	if (ret) {
		char alt[80];

		snprintf(alt, sizeof(alt), "mediatek/mt6789/%s", name);
		ret = request_firmware(&fw, alt, connsys->dev);
		if (ret) {
			dev_err(connsys->dev, "Failed to load ROM patch %s: %d\n",
				name, ret);
			return ret;
		}
	}

	if (fw->size <= sizeof(*hdr)) {
		dev_err(connsys->dev, "ROM patch %s too small (%zuB)\n",
			name, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	body_len = fw->size - sizeof(*hdr);
	if (emi_off + body_len > connsys->emi_size) {
		dev_err(connsys->dev, "ROM patch %s overflows EMI (0x%x + %zu > %zu)\n",
			name, emi_off, body_len, connsys->emi_size);
		release_firmware(fw);
		return -ENOSPC;
	}

	hdr = (const struct mtk_connsys_rom_patch_hdr *)fw->data;
	memcpy_toio(connsys->emi_virt + emi_off, fw->data + sizeof(*hdr),
		    body_len);
	if (connsys->emi_coredump_virt)
		memcpy_toio(connsys->emi_coredump_virt + buildtime_off,
			    hdr->date_time, sizeof(hdr->date_time));

	dev_info(connsys->dev,
		 "Loaded %s (%zuB) -> EMI +0x%06x (build %.16s)\n",
		 name, body_len, emi_off, hdr->date_time);

	release_firmware(fw);
	return 0;
}

static int mtk_connsys_load_rom_patches(struct mtk_connsys_dev *connsys)
{
	int ret;

	ret = mtk_connsys_load_one_patch(connsys, "bt",
					 CONSYS_EMI_BT_PATCH_OFF,
					 CONSYS_EMI_BT_BUILDTIME_OFF);
	if (ret)
		return ret;

	ret = mtk_connsys_load_one_patch(connsys, "wifi",
					 CONSYS_EMI_WIFI_PATCH_OFF,
					 CONSYS_EMI_WIFI_BUILDTIME_OFF);
	if (ret)
		return ret;

	return mtk_connsys_load_one_patch(connsys, "mcu",
					  CONSYS_EMI_MCU_PATCH_OFF,
					  CONSYS_EMI_MCU_BUILDTIME_OFF);
}

/* =========================================================================
 * Full CONNSYS Hardware Power-On / Power-Off
 * ========================================================================= */
int mtk_connsys_hw_power_on(struct mtk_connsys_dev *connsys)
{
	void __iomem *mcu = connsys->regs[CONSYS_REG_MCU];
	void __iomem *misc_on = connsys->regs[CONSYS_REG_TOP_MISC_ON];
	void __iomem *hif_on = connsys->regs[CONSYS_REG_HIF_ON];
	u32 val;
	int ret;

	if (!connsys->emi_virt || !connsys->adie_id)
		return -EINVAL;

	/* 1. Clear coredump EMI */
	if (connsys->emi_coredump_virt)
		memset_io(connsys->emi_coredump_virt, 0,
			  CONSYS_EMI_COREDUMP_SIZE);

	/* 2. Enable VCN18 + VCN33 (MT6631) or VCN13/VS2 (MT6635) */
	mtk_connsys_vcn18_ctrl(connsys, connsys->adie_id, true);

	/* 3. Enable D-die <-> A-die interface pinmux */
	mtk_connsys_set_if_pinmux(connsys, true);
	udelay(150);

	/* 4. VCN28: transient efuse enable in co-clock mode; HW mode otherwise */
	if (connsys->cfg.co_clock_flag) {
		mtk_connsys_vcn28_hw_mode(connsys, false);
		mtk_connsys_hw_vcn28_ctrl(connsys, true);
		connsys->vcn28_efuse_on = true;
	} else {
		mtk_connsys_vcn28_hw_mode(connsys, true);
		mtk_connsys_hw_vcn28_ctrl(connsys, true);
		connsys->vcn28_efuse_on = false;
	}

	/* 5. Assert CONNSYS CPU SW reset & enable SPM config key */
	consys_rmw(connsys->regs[CONSYS_REG_TOPRGU], TOPRGU_WDT_SWSYSRST,
		   TOPRGU_SWSYSRST_MASK,
		   TOPRGU_SWSYSRST_KEY | TOPRGU_SWSYSRST_CONN_BIT);
	consys_rmw(connsys->regs[CONSYS_REG_SPM], SPM_POWERON_CONFIG_EN,
		   SPM_POWERON_CONFIG_MASK, SPM_POWERON_CONFIG_KEY);

	/* 6. Power on CONN MTCMOS & CCIF4 clock, configure EMI remap */
	ret = mtk_connsys_mtcmos_ctrl(connsys, true);
	if (ret)
		goto err_rails;
	udelay(10);

	/* 7. Poll CONNSYS HW version */
	ret = mtk_connsys_poll_chipid(connsys);
	if (ret)
		goto err_mtcmos;

	/* 8. Copy BT / Wi-Fi / MCU ROM patches directly to EMI */
	ret = mtk_connsys_load_rom_patches(connsys);
	if (ret)
		goto err_mtcmos;

	/* 9. Enable EMI HW sleep protect & write BT/WF EMI entry addresses */
	consys_rmw(misc_on, TOP_MISC_ON_EMI_SLPPROT_EN, BIT(0), BIT(0));
	writel(CONSYS_EMI_FW_BASE + CONSYS_EMI_BT_PATCH_OFF,
	       mcu + MCU_BT_EMI_ENTRY_ADDR);
	writel(CONSYS_EMI_FW_BASE + CONSYS_EMI_WIFI_PATCH_OFF,
	       mcu + MCU_WF_EMI_ENTRY_ADDR);

	/* 10. XO/OSC timing & A-die identification bit for MCU firmware */
	mtk_connsys_set_xo_osc_ctrl(connsys);
	consys_rmw(misc_on, TOP_MISC_ON_RSV, TOP_MISC_ON_RSV_ADIE_6631,
		   connsys->adie_id == MTK_CONNSYS_ADIE_MT6635 ?
		   0 : TOP_MISC_ON_RSV_ADIE_6631);

	/* 11. MT6635 Wi-Fi CTRL2 GPIO pre-boot */
	if (connsys->adie_id == MTK_CONNSYS_ADIE_MT6635 && connsys->gpio_base) {
		consys_rmw(connsys->gpio_base, GPIO_DIR5_SET, BIT(25), BIT(25));
		consys_rmw(connsys->gpio_base, GPIO_DOUT5_SET, BIT(25), BIT(25));
		consys_rmw(connsys->gpio_base, GPIO_MODE23, 0x70U, 0);
	}

	/* 12. Bus timeout & MCU memory PDN delay chain */
	writel(0x90000002U, mcu + MCU_BUSHANGCR);
	if (connsys->conn_rgu_on_base)
		consys_rmw(connsys->conn_rgu_on_base, CONN_RGU_ON_MCUSYS_DLY_CTL,
			   0x000F0000U, 0x00040000U);

	/* 13. Release CONNSYS CPU reset */
	consys_rmw(connsys->regs[CONSYS_REG_TOPRGU], TOPRGU_WDT_SWSYSRST,
		   TOPRGU_SWSYSRST_MASK, TOPRGU_SWSYSRST_KEY);
	consys_rmw(hif_on, HIF_ON_CFG_RSV, HIF_ON_CFG_RSV_CPU_RST_B,
		   HIF_ON_CFG_RSV_CPU_RST_B);

	/* 14. Poll CONNSYS MCU idle loop magic (0x1D1E) */
	ret = readl_poll_timeout(mcu + MCU_COM_REG0, val,
				 val == MCU_COM_REG0_IDLE_MAGIC, 5500, 260000);
	if (ret) {
		dev_err(connsys->dev,
			"CONNSYS MCU idle timeout: com_reg0=0x%08x dbg=0x%08x pc=0x%08x\n",
			val, readl(mcu + MCU_SW_DBG_CTL),
			readl(hif_on + HIF_ON_CPUPCR));
		goto err_mtcmos;
	}

	/* 15. MT6635 Wi-Fi CTRL2 switch to CONN mode */
	if (connsys->adie_id == MTK_CONNSYS_ADIE_MT6635 && connsys->gpio_base)
		consys_rmw(connsys->gpio_base, GPIO_MODE23, 0x70U, 0x10U);

	msleep(20);
	mtk_connsys_hw_sleep_info_enable(connsys);
	dev_info(connsys->dev, "CONNSYS MCU powered on and idle (0x%08x)\n", val);
	return 0;

err_mtcmos:
	mtk_connsys_mtcmos_ctrl(connsys, false);
err_rails:
	if (connsys->vcn28_efuse_on || connsys->vcn28_gps_on ||
	    !connsys->cfg.co_clock_flag) {
		mtk_connsys_vcn28_hw_mode(connsys, false);
		mtk_connsys_hw_vcn28_ctrl(connsys, false);
		connsys->vcn28_efuse_on = false;
		connsys->vcn28_gps_on = false;
	}
	mtk_connsys_set_if_pinmux(connsys, false);
	mtk_connsys_vcn18_ctrl(connsys, connsys->adie_id, false);
	return ret;
}

void mtk_connsys_hw_power_off(struct mtk_connsys_dev *connsys)
{
	mtk_connsys_hw_bgf_irq_ctrl(connsys, false);

	if (atomic_read(&connsys->powered))
		mtk_connsys_mtcmos_ctrl(connsys, false);

	if (connsys->vcn28_efuse_on || connsys->vcn28_gps_on ||
	    !connsys->cfg.co_clock_flag) {
		mtk_connsys_vcn28_hw_mode(connsys, false);
		mtk_connsys_hw_vcn28_ctrl(connsys, false);
		connsys->vcn28_efuse_on = false;
		connsys->vcn28_gps_on = false;
	}
	mtk_connsys_set_if_pinmux(connsys, false);
	mtk_connsys_vcn18_ctrl(connsys, connsys->adie_id, false);
}

void mtk_connsys_hw_force_pdma_rready(struct mtk_connsys_dev *connsys, bool en)
{
	void __iomem *pdma = connsys->regs[CONSYS_REG_HIF_PDMA];

	if (!pdma || !atomic_read(&connsys->powered))
		return;

	consys_rmw(pdma, HIF_PDMA_AXI_RREADY, HIF_PDMA_AXI_RREADY_FORCE_HIGH,
		   en ? HIF_PDMA_AXI_RREADY_FORCE_HIGH : 0);
}

bool mtk_connsys_hw_check_reg_readable(struct mtk_connsys_dev *connsys)
{
	void __iomem *hif_on = connsys->regs[CONSYS_REG_HIF_ON];
	u32 val;

	if (!atomic_read(&connsys->powered) || !hif_on)
		return false;

	writel(HIF_ON_CLOCK_CHECK_VAL, hif_on + HIF_ON_CLOCK_CHECK);
	udelay(200);
	val = readl(hif_on + HIF_ON_CLOCK_CHECK);

	return (val & HIF_ON_HCLK_BIT) && (val & HIF_ON_OSCCLK_BIT);
}

void mtk_connsys_hw_sleep_info_enable(struct mtk_connsys_dev *connsys)
{
	void __iomem *hif_on = connsys->regs[CONSYS_REG_HIF_ON];

	if (!atomic_read(&connsys->powered) || !hif_on)
		return;

	consys_rmw(hif_on, HIF_ON_SLEEP_CNT_CTRL, BIT(0), BIT(0));
	udelay(100);
	consys_rmw(hif_on, HIF_ON_SLEEP_CNT_CTRL, BIT(5), BIT(5));
	consys_rmw(hif_on, HIF_ON_SLEEP_INFO_CTRL, 0x1F << 5, 0x1F << 5);
	consys_rmw(hif_on, HIF_ON_SLEEP_INFO_CTRL, 0x1F, 0);
	udelay(100);
	consys_rmw(hif_on, HIF_ON_SLEEP_INFO_CTRL, 0x1F << 5, 0);
}

void mtk_connsys_hw_sleep_info_clear(struct mtk_connsys_dev *connsys)
{
	void __iomem *hif_on = connsys->regs[CONSYS_REG_HIF_ON];

	if (!atomic_read(&connsys->powered) || !hif_on)
		return;

	consys_rmw(hif_on, HIF_ON_SLEEP_INFO_CTRL, 0x1F << 5, 0x1F << 5);
	udelay(100);
	consys_rmw(hif_on, HIF_ON_SLEEP_INFO_CTRL, 0x1F << 5, 0);
}

int mtk_connsys_hw_sleep_info_read(struct mtk_connsys_dev *connsys, u32 type,
				   u64 *cnt, u64 *timer)
{
	void __iomem *hif_on = connsys->regs[CONSYS_REG_HIF_ON];
	u32 raw_cnt, info;

	if (!atomic_read(&connsys->powered) || !hif_on || type > 4)
		return -ENODEV;

	consys_rmw(hif_on, HIF_ON_SLEEP_CNT_CTRL, 0xE, type << 1);
	consys_rmw(hif_on, HIF_ON_SLEEP_CNT_CTRL, BIT(4), BIT(4));
	udelay(40);
	consys_rmw(hif_on, HIF_ON_SLEEP_CNT_CTRL, BIT(4), 0);
	udelay(100);

	raw_cnt = readl(hif_on + HIF_ON_SLEEP_COUNTER);
	info = readl(hif_on + HIF_ON_SLEEP_INFO_CTRL);
	*timer = readl(hif_on + HIF_ON_SLEEP_TIMER);

	if ((type == 2 || type == 3) && raw_cnt && (info & BIT(14 - type)))
		raw_cnt++;
	if (raw_cnt > 0)
		raw_cnt--;
	*cnt = raw_cnt;

	return 0;
}

void mtk_connsys_hw_force_assert_pin(struct mtk_connsys_dev *connsys)
{
	void __iomem *infra = connsys->regs[CONSYS_REG_INFRACFG_AO];

	if (connsys->emi_coredump_virt)
		writel(CONSYS_EMI_OUTBAND_ASSERT_MAGIC,
		       connsys->emi_coredump_virt + CONSYS_EMI_OUTBAND_ASSERT_OFF);

	if (infra) {
		consys_rmw(infra, INFRA_CON_STA_REG,
			   INFRA_CON_PWR_ON_BIT | INFRA_CON_SW_READY_BIT, 0);
		consys_rmw(infra, INFRA_AP2CONN_OSC_EN,
			   INFRA_AP2CONN_WAKEUP_BIT, 0);
		usleep_range(64, 96);
		consys_rmw(infra, INFRA_AP2CONN_OSC_EN,
			   INFRA_AP2CONN_WAKEUP_BIT, INFRA_AP2CONN_WAKEUP_BIT);
	}
}

/* =========================================================================
 * DT Resource Acquisition & Teardown
 * ========================================================================= */
static int mtk_connsys_init_emi(struct mtk_connsys_dev *connsys)
{
	struct device_node *np = connsys->dev->of_node;
	struct device_node *rmem_np;
	struct reserved_mem *rmem = NULL;
	u32 addr = 0, size = 0;

	rmem_np = of_parse_phandle(np, "memory-region", 0);
	if (rmem_np) {
		rmem = of_reserved_mem_lookup(rmem_np);
		of_node_put(rmem_np);
	}

	if (rmem && rmem->base && rmem->size) {
		connsys->emi_phys = rmem->base;
		connsys->emi_size = rmem->size;
	} else {
		if (of_property_read_u32(np, "emi-addr", &addr) ||
		    of_property_read_u32(np, "emi-size", &size) ||
		    !addr || !size) {
			dev_err(connsys->dev,
				"CONNSYS EMI not configured by bootloader (addr=0x%x size=0x%x)\n",
				addr, size);
			return -ENODEV;
		}
		connsys->emi_phys = addr;
		connsys->emi_size = size;
	}

	if (connsys->emi_size < CONSYS_EMI_WIFI_PATCH_OFF + 0x100000) {
		dev_err(connsys->dev, "CONNSYS EMI too small (%zu bytes)\n",
			connsys->emi_size);
		return -EINVAL;
	}

	connsys->emi_virt = devm_ioremap_wc(connsys->dev, connsys->emi_phys,
					    connsys->emi_size);
	if (!connsys->emi_virt)
		return -ENOMEM;

	memset_io(connsys->emi_virt, 0, connsys->emi_size);
	connsys->emi_log_virt = connsys->emi_virt + CONSYS_EMI_LOG_OFF;
	connsys->emi_coredump_virt = connsys->emi_virt + CONSYS_EMI_COREDUMP_OFF;

	mtk_connsys_set_emi_remap(connsys);
	mtk_connsys_init_log_emi(connsys);

	dev_info(connsys->dev, "Mapped CONNSYS EMI %pa (size %zu KiB)\n",
		 &connsys->emi_phys, connsys->emi_size / 1024);
	return 0;
}

int mtk_connsys_hw_init_resources(struct mtk_connsys_dev *connsys)
{
	struct platform_device *pdev = connsys->pdev;
	struct device *dev = connsys->dev;
	struct device_node *pmic_np;
	int i, ret;

	for (i = 0; i < CONSYS_REG_MAX; i++) {
		connsys->regs[i] = of_iomap(dev->of_node, i);
		if (!connsys->regs[i]) {
			dev_err(dev, "Failed to map DT reg[%d]\n", i);
			ret = -ENOMEM;
			goto err_unmap;
		}
	}

	connsys->gpio_base = devm_ioremap(dev, MT6789_GPIO_BASE,
					  MT6789_GPIO_SIZE);
	connsys->iocfg_rt_base = devm_ioremap(dev, MT6789_IOCFG_RT_BASE,
					      MT6789_IOCFG_RT_SIZE);
	connsys->conn_rgu_on_base = devm_ioremap(dev, MT6789_CONN_RGU_ON_BASE,
						 MT6789_CONN_RGU_ON_SIZE);
	connsys->conn_btif0_base = devm_ioremap(dev, MT6789_CONN_MCU_BTIF0_BASE,
						MT6789_CONN_MCU_BTIF0_SIZE);
	if (!connsys->gpio_base || !connsys->iocfg_rt_base ||
	    !connsys->conn_rgu_on_base || !connsys->conn_btif0_base) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	connsys->ccif_clk = devm_clk_get(dev, "ccif");
	if (IS_ERR(connsys->ccif_clk)) {
		ret = PTR_ERR(connsys->ccif_clk);
		goto err_unmap;
	}

	pmic_np = of_parse_phandle(dev->of_node, "pmic", 0);
	if (pmic_np) {
		struct platform_device *pmic_pdev =
			of_find_device_by_node(pmic_np);
		of_node_put(pmic_np);
		if (!pmic_pdev) {
			ret = -EPROBE_DEFER;
			goto err_unmap;
		}
		if (platform_get_drvdata(pmic_pdev)) {
			struct mt6397_chip *chip =
				platform_get_drvdata(pmic_pdev);
			connsys->pmic_regmap = chip->regmap;
		}
		put_device(&pmic_pdev->dev);
		if (!connsys->pmic_regmap) {
			ret = -EPROBE_DEFER;
			goto err_unmap;
		}
	}

	connsys->vcn18 = devm_regulator_get_optional(dev, "vcn18");
	if (IS_ERR(connsys->vcn18)) {
		ret = PTR_ERR(connsys->vcn18);
		if (ret == -EPROBE_DEFER)
			goto err_unmap;
		connsys->vcn18 = NULL;
	}
	connsys->vcn28 = devm_regulator_get_optional(dev, "vcn28");
	if (IS_ERR(connsys->vcn28)) {
		ret = PTR_ERR(connsys->vcn28);
		if (ret == -EPROBE_DEFER)
			goto err_unmap;
		connsys->vcn28 = NULL;
	}
	connsys->vcn33_bt = devm_regulator_get_optional(dev, "vcn33_bt");
	if (IS_ERR(connsys->vcn33_bt)) {
		ret = PTR_ERR(connsys->vcn33_bt);
		if (ret == -EPROBE_DEFER)
			goto err_unmap;
		connsys->vcn33_bt = NULL;
	}
	connsys->vcn33_wifi = devm_regulator_get_optional(dev, "vcn33_wifi");
	if (IS_ERR(connsys->vcn33_wifi)) {
		ret = PTR_ERR(connsys->vcn33_wifi);
		if (ret == -EPROBE_DEFER)
			goto err_unmap;
		connsys->vcn33_wifi = NULL;
	}

	ret = mtk_connsys_init_emi(connsys);
	if (ret)
		goto err_unmap;

	/* IRQ 0: BTIF_WAKEUP_IRQ (waking); IRQ 2: CONN_LOG_IRQ (strictly non-waking!) */
	connsys->bgf_irq = platform_get_irq(pdev, 0);
	if (connsys->bgf_irq < 0) {
		ret = connsys->bgf_irq;
		goto err_unmap;
	}
	ret = devm_request_irq(dev, connsys->bgf_irq, mtk_connsys_bgf_irq,
			       IRQF_NO_AUTOEN, "mtk-connsys-bgf", connsys);
	if (ret)
		goto err_unmap;
	enable_irq_wake(connsys->bgf_irq);

	connsys->log_irq = platform_get_irq_optional(pdev, 2);
	if (connsys->log_irq > 0) {
		/*
		 * Deliberately do NOT call enable_irq_wake() on CONN_LOG_IRQ:
		 * asynchronous FW log interrupts must never wake AP from s2idle.
		 */
		ret = devm_request_irq(dev, connsys->log_irq,
				       mtk_connsys_log_irq, 0,
				       "mtk-connsys-log", connsys);
		if (ret)
			dev_warn(dev, "Failed to request CONN_LOG_IRQ: %d\n",
				 ret);
	}

	/*
	 * Enable runtime PM and mark syscore so Linux PM core does not cut
	 * MT6789_POWER_DOMAIN_CONN during s2idle deep standby (CONNSYS enters
	 * autonomous hardware sleep while MTCMOS stays active-wakeup).
	 */
	pm_runtime_enable(dev);
	dev_pm_syscore_device(dev, true);

	return 0;

err_unmap:
	mtk_connsys_hw_deinit_resources(connsys);
	return ret;
}

void mtk_connsys_hw_deinit_resources(struct mtk_connsys_dev *connsys)
{
	int i;

	if (connsys->bgf_irq > 0)
		disable_irq_wake(connsys->bgf_irq);

	if (pm_runtime_enabled(connsys->dev)) {
		dev_pm_syscore_device(connsys->dev, false);
		pm_runtime_disable(connsys->dev);
	}

	for (i = 0; i < CONSYS_REG_MAX; i++) {
		if (connsys->regs[i]) {
			iounmap(connsys->regs[i]);
			connsys->regs[i] = NULL;
		}
	}
}
