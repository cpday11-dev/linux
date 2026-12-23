// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6789 with MT6366 (MT6358) PMIC ASoC machine driver
 *
 * Copyright (C) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/mtk-afe-platform-driver.h"
#include "../common/mtk-soc-card.h"
#include "../common/mtk-soundcard-driver.h"
#include "mt8186-afe-common.h"
#include "mt8186-afe-gpio.h"
#include "mt8186-mt6366-common.h"

/* Front End */
SND_SOC_DAILINK_DEFS(playback1,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback2,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback3,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL3")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture1,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture2,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(hostless_speech,
		     DAILINK_COMP_ARRAY(COMP_CPU("Hostless Speech DAI")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* Back End */
SND_SOC_DAILINK_DEFS(adda,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
		     DAILINK_COMP_ARRAY(COMP_CODEC("mt6358-sound",
						   "mt6358-snd-codec-aif1")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s0,
		     DAILINK_COMP_ARRAY(COMP_CPU("I2S0")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s3,
		     DAILINK_COMP_ARRAY(COMP_CPU("I2S3")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(pcm2,
		     DAILINK_COMP_ARRAY(COMP_CPU("PCM 2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

static int mt6789_i2s_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				      struct snd_pcm_hw_params *params)
{
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);

	return 0;
}

static int mt6789_i2s_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int rate = params_rate(params);

	return snd_soc_dai_set_sysclk(cpu_dai, 0, rate * 128,
				      SND_SOC_CLOCK_OUT);
}

static const struct snd_soc_ops mt6789_i2s_ops = {
	.hw_params = mt6789_i2s_hw_params,
};

static struct snd_soc_dai_link mt6789_mt6366_dai_links[] = {
	/* Front End DAI links */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		.dpcm_merged_format = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_rate = 1,
		.ops = &mtk_soundcard_common_playback_ops,
		SND_SOC_DAILINK_REG(playback1),
	},
	{
		.name = "Playback_2",
		.stream_name = "Playback_2",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		.dpcm_merged_format = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_rate = 1,
		.ops = &mtk_soundcard_common_playback_ops,
		SND_SOC_DAILINK_REG(playback2),
	},
	{
		.name = "Playback_3",
		.stream_name = "Playback_3",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		.dpcm_merged_format = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_rate = 1,
		.ops = &mtk_soundcard_common_playback_ops,
		SND_SOC_DAILINK_REG(playback3),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		.dpcm_merged_format = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_rate = 1,
		.ops = &mtk_soundcard_common_capture_ops,
		SND_SOC_DAILINK_REG(capture1),
	},
	{
		.name = "Capture_2",
		.stream_name = "Capture_2",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		.dpcm_merged_format = 1,
		.dpcm_merged_chan = 1,
		.dpcm_merged_rate = 1,
		.ops = &mtk_soundcard_common_capture_ops,
		SND_SOC_DAILINK_REG(capture2),
	},
	{
		.name = "Hostless_Speech",
		.stream_name = "Hostless_Speech",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE,
			     SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(hostless_speech),
	},
	/* Back End DAI links */
	{
		.name = "Primary Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		.init = mt8186_mt6366_init,
		SND_SOC_DAILINK_REG(adda),
	},
	{
		.name = "I2S0",
		.no_pcm = 1,
		.capture_only = 1,
		.ignore_suspend = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = mt6789_i2s_hw_params_fixup,
		.ops = &mt6789_i2s_ops,
		SND_SOC_DAILINK_REG(i2s0),
	},
	{
		.name = "I2S3",
		.no_pcm = 1,
		.playback_only = 1,
		.ignore_suspend = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = mt6789_i2s_hw_params_fixup,
		.ops = &mt6789_i2s_ops,
		SND_SOC_DAILINK_REG(i2s3),
	},
	{
		.name = "PCM 2",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(pcm2),
	},
};

static const struct snd_soc_dapm_widget mt6789_mt6366_widgets[] = {
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
};

static struct snd_soc_card mt6789_mt6366_soc_card = {
	.name = "mt6789-mt6366",
	.owner = THIS_MODULE,
	.dai_link = mt6789_mt6366_dai_links,
	.num_links = ARRAY_SIZE(mt6789_mt6366_dai_links),
	.dapm_widgets = mt6789_mt6366_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6789_mt6366_widgets),
};

static int mt6789_mt6366_soc_probe(struct mtk_soc_card_data *soc_card_data,
				   bool legacy)
{
	struct snd_soc_card *card = soc_card_data->card_data->card;
	int ret;

	ret = mt8186_afe_gpio_init(card->dev);
	if (ret)
		return dev_err_probe(card->dev, ret, "init AFE gpio error\n");

	return 0;
}

static const unsigned int mt6789_pcm_playback_channels[] = { 2 };
static const unsigned int mt6789_pcm_capture_channels[] = { 1, 2 };
static const unsigned int mt6789_pcm_rates[] = {
	8000, 16000, 32000, 44100, 48000, 96000, 192000
};

static const struct snd_pcm_hw_constraint_list mt6789_rate_constraint = {
	.list = mt6789_pcm_rates,
	.count = ARRAY_SIZE(mt6789_pcm_rates),
};

static const struct mtk_pcm_constraints_data mt6789_pcm_constraints[MTK_CONSTRAINT_CAPTURE + 1] = {
	[MTK_CONSTRAINT_PLAYBACK] = {
		.channels = &(const struct snd_pcm_hw_constraint_list) {
			.list = mt6789_pcm_playback_channels,
			.count = ARRAY_SIZE(mt6789_pcm_playback_channels),
		},
		.rates = &mt6789_rate_constraint,
	},
	[MTK_CONSTRAINT_CAPTURE] = {
		.channels = &(const struct snd_pcm_hw_constraint_list) {
			.list = mt6789_pcm_capture_channels,
			.count = ARRAY_SIZE(mt6789_pcm_capture_channels),
		},
		.rates = &mt6789_rate_constraint,
	},
};

static const struct mtk_soundcard_pdata mt6789_mt6366_pdata = {
	.card_data = &(struct mtk_platform_card_data) {
		.card = &mt6789_mt6366_soc_card,
		.pcm_constraints = mt6789_pcm_constraints,
		.num_pcm_constraints = ARRAY_SIZE(mt6789_pcm_constraints),
	},
	.soc_probe = mt6789_mt6366_soc_probe,
};

static int mt6789_mt6366_platform_probe(struct platform_device *pdev)
{
	struct platform_device *afe_pdev;
	struct device_node *platform_node;
	int ret;

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node)
		return -EINVAL;

	afe_pdev = of_find_device_by_node(platform_node);
	of_node_put(platform_node);
	if (!afe_pdev)
		return -EPROBE_DEFER;

	if (!pm_runtime_enabled(&afe_pdev->dev)) {
		put_device(&afe_pdev->dev);
		return -EPROBE_DEFER;
	}

	ret = pm_runtime_resume_and_get(&afe_pdev->dev);
	if (ret < 0) {
		put_device(&afe_pdev->dev);
		return ret;
	}

	ret = mtk_soundcard_common_probe(pdev);

	pm_runtime_put(&afe_pdev->dev);
	put_device(&afe_pdev->dev);
	return ret;
}

static const struct of_device_id mt6789_mt6366_dt_match[] = {
	{
		.compatible = "mediatek,mt6789-mt6366-sound",
		.data = &mt6789_mt6366_pdata,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, mt6789_mt6366_dt_match);

static struct platform_driver mt6789_mt6366_driver = {
	.driver = {
		.name = "mt6789_mt6366",
		.of_match_table = mt6789_mt6366_dt_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = mt6789_mt6366_platform_probe,
};
module_platform_driver(mt6789_mt6366_driver);

MODULE_AUTHOR("sysretq0 <sysretq0@proton.me>");
MODULE_DESCRIPTION("MediaTek MT6789-MT6366 ALSA SoC machine driver");
MODULE_LICENSE("GPL");
