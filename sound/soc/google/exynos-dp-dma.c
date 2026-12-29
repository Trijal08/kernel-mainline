// SPDX-License-Identifier: GPL-2.0
/*
 * DMA front end for the Exynos DisplayPort audio FIFO.
 *
 * The DP link block has no bus master of its own: a PL330 channel writes
 * SST1_AUDIO_DATA_WRITE_FIFO one 32-bit word per beat, paced by the DP's
 * request line. Clocking, channel status and the infoframe are the DP
 * bridge's, reached through the hdmi-codec it registers.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define DP_AUDIO_RATES (SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 | \
			SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 | \
			SNDRV_PCM_RATE_192000)

/* offsets into SST1's audio registers */
#define DP_AUDIO_CONTROL		0x00
#define  DMA_REQ_GEN_EN			BIT(30)
#define DP_AUDIO_DMA_LATENCY		0x0c
#define  DMA_REQ_STATUS			BIT(18)
#define DP_AUDIO_DATA_FIFO		0x18
#define DP_AUDIO_SIZE			0x1c

struct dp_dma {
	struct snd_dmaengine_dai_dma_data tx;
	void __iomem *base;
};

/*
 * The DP may only ask for data while the DMA channel is running. A request
 * raised before the channel waits for it, or left behind when the channel is
 * stopped, is never answered and blocks every one after it. The trigger comes
 * after the DMA's on a start and before it on a stop, as this needs.
 */
static int dp_dma_trigger(struct snd_pcm_substream *substream, int cmd,
			  struct snd_soc_dai *dai)
{
	struct dp_dma *dp = snd_soc_dai_get_drvdata(dai);
	u32 val = readl(dp->base + DP_AUDIO_CONTROL);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		/* time for the DMAC to get from its GO to the wait */
		udelay(5);
		writel(val | DMA_REQ_GEN_EN, dp->base + DP_AUDIO_CONTROL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		writel(val & ~DMA_REQ_GEN_EN, dp->base + DP_AUDIO_CONTROL);
		/* the last one is served within a few bus cycles */
		readl_poll_timeout_atomic(dp->base + DP_AUDIO_DMA_LATENCY, val,
					  !(val & DMA_REQ_STATUS), 1, 100);
		return 0;
	default:
		return -EINVAL;
	}
}

static int dp_dma_startup(struct snd_pcm_substream *substream,
			  struct snd_soc_dai *dai)
{
	/* a frame has to be whole words, and 16-bit samples go two to a word */
	return snd_pcm_hw_constraint_step(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_CHANNELS, 2);
}

static int dp_dma_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{
	struct snd_dmaengine_dai_dma_data *dma =
		snd_soc_dai_get_dma_data(dai, substream);

	/* words per frame; the DP's DMA_BURST_SEL is set to the same minus one */
	dma->maxburst = params_physical_width(params) * params_channels(params) / 32;
	return 0;
}

static int dp_dma_dai_probe(struct snd_soc_dai *dai)
{
	struct dp_dma *dp = snd_soc_dai_get_drvdata(dai);

	snd_soc_dai_init_dma_data(dai, &dp->tx, NULL);
	return 0;
}

static const struct snd_soc_dai_ops dp_dma_dai_ops = {
	.probe = dp_dma_dai_probe,
	.startup = dp_dma_startup,
	.hw_params = dp_dma_hw_params,
	.trigger = dp_dma_trigger,
};

static struct snd_soc_dai_driver dp_dma_dai = {
	.name = "dp-audio",
	.ops = &dp_dma_dai_ops,
	.playback = {
		.stream_name = "DP Playback",
		.channels_min = 2,
		.channels_max = 8,
		.rates = DP_AUDIO_RATES,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE,
	},
};

static const struct snd_soc_component_driver dp_dma_component = {
	.name = "exynos-dp-dma",
	.legacy_dai_naming = 1,
};

static int dp_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dp_dma *dp;
	struct resource *res;
	resource_size_t start;
	int ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	dp = devm_kzalloc(dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;

	/* Older device trees only have the FIFO, which is the last register. */
	start = res->start;
	if (resource_size(res) == 4)
		start -= DP_AUDIO_DATA_FIFO;
	else if (resource_size(res) < DP_AUDIO_SIZE)
		return -EINVAL;

	/* Not requested: it lies inside the registers of the DP driver. */
	dp->base = devm_ioremap(dev, start, DP_AUDIO_SIZE);
	if (!dp->base)
		return -ENOMEM;
	dp->tx.addr = start + DP_AUDIO_DATA_FIFO;
	dp->tx.addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	dp->tx.maxburst = 1;
	dev_set_drvdata(dev, dp);

	ret = devm_snd_soc_register_component(dev, &dp_dma_component,
					      &dp_dma_dai, 1);
	if (ret)
		return ret;

	return devm_snd_dmaengine_pcm_register(dev, NULL, 0);
}

static const struct of_device_id dp_dma_of_match[] = {
	{ .compatible = "samsung,exynos910-dp-audio-dma" },
	{ }
};
MODULE_DEVICE_TABLE(of, dp_dma_of_match);

static struct platform_driver dp_dma_driver = {
	.driver = {
		.name = "exynos-dp-dma",
		.of_match_table = dp_dma_of_match,
	},
	.probe = dp_dma_probe,
};
module_platform_driver(dp_dma_driver);

MODULE_DESCRIPTION("Exynos DisplayPort audio DMA front end");
MODULE_LICENSE("GPL");
