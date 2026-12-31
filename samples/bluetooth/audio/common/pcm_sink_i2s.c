/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * I2S + external-codec PCM sink.
 *
 * We use both the I2S and the audio_codec APIs on purpose. The
 * audio_codec_write/start/stop/register_done_callback path integrates data
 * transport into the codec driver, but it is only implemented by codec
 * drivers that embed the DMA/serializer engine themselves (see
 * samples/bluetooth/audio/bap_broadcast_sink/src/hw_codec.c). Codecs that
 * only program registers over I2C/SPI (WM8962, TLV320, etc.) rely on the
 * SoC's SAI/I2S peripheral to move samples, so the sample must drive I2S
 * directly for data transport and use audio_codec_configure() /
 * audio_codec_set_property() for codec-side setup and volume/mute.
 */

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/audio/codec.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/i2s.h>
#include <zephyr/kernel.h>
#include <zephyr/linker/section_tags.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/__assert.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <pcm_sink.h>

#if defined(CONFIG_BT_SHELL) && DT_NODE_HAS_COMPAT(DT_NODELABEL(audio_codec), wolfson_wm8962)
#define WM8962_SHELL_DIAG
#include <zephyr/drivers/i2c.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/byteorder.h>
#endif

LOG_MODULE_DECLARE(sample_bt_audio_playback, CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_LOG_LEVEL);

#define I2S_CODEC_TX_NODE DT_ALIAS(i2s_codec_tx)
#define I2S_TIMEOUT_MS    2000U
#define SAMPLE_BIT_WIDTH  16U

/* k_mem_slab_init() rejects a slab buffer or block size not aligned to sizeof(void *)
 * (8 bytes on 64-bit targets), so align the slab buffer to pointer width.
 */
#define PCM_BLOCK_ALIGN sizeof(void *)

/* Depth of the I2S DMA queue managed by i2s_configure(). */
#define I2S_MEM_SLAB_BLOCKS ((uint32_t)CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_I2S_DMA_BLOCK_COUNT)

/* Blocks queued before START. The I2S API only requires a single queued block before the
 * transmitter is enabled, and a driver's own TX queue may be shallow; queueing more blocks
 * than that depth while TX is stopped blocks in i2s_buf_write() until timeout and fails
 * startup. Prime exactly one block - the minimum the contract needs - and let the running
 * worker fill the remaining capacity.
 */
#define I2S_PREFILL_BLOCKS 1U

/* The I2S drivers do no D-cache maintenance on TX blocks, so on cores with a data cache
 * the DMA could read stale PCM from a cacheable buffer. __nocache places the slab in the
 * non-cacheable region (CONFIG_NOCACHE_MEMORY) and is a no-op otherwise.
 */
static __nocache __aligned(PCM_BLOCK_ALIGN) uint8_t
	i2s_slab_buffer[I2S_MEM_SLAB_BLOCKS * SAMPLE_BT_AUDIO_PCM_SINK_MAX_BLOCK_BYTES];
static struct k_mem_slab i2s_mem_slab;

static const struct device *const codec_tx = DEVICE_DT_GET(I2S_CODEC_TX_NODE);
static const struct device *const codec_dev = DEVICE_DT_GET(DT_NODELABEL(audio_codec));

static struct sample_bt_audio_pcm_sink_cfg sink_cfg;
static atomic_t configured; /* set after first successful sample_bt_audio_pcm_sink_configure() */

/* Cached VCS state re-applied after every codec (re)configure. VCS defines volume as
 * 0..255; codec drivers expect a codec-specific range (WM8962 uses a 7-bit 0..127
 * output-volume register, TLV320 uses a negative dB range). The VCS scale is mapped
 * linearly onto the CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_VOL_MIN..VOL_MAX window, so
 * boards select the range in Kconfig rather than patching apply_volume().
 */
static uint8_t cached_vcs_volume = 100U;
static bool cached_mute;

/* Serialises codec control-bus access and the cached VCS state above.
 * sample_bt_audio_pcm_sink_set_volume()/set_mute() run in the Bluetooth RX context while
 * configure()/start()/stop() run on the system workqueue, so without this lock a VCS
 * update could interleave a codec register sequence on the shared control bus.
 */
static K_MUTEX_DEFINE(codec_lock);

/* k_mutex clears the owner on the final unlock, so the owner check alone is exact. */
#define CODEC_LOCK_ASSERT()                                                                        \
	__ASSERT(codec_lock.owner == k_current_get(), "codec_lock not held by %p",               \
		 k_current_get())

static void codec_lock_take(void)
{
	__maybe_unused int err = k_mutex_lock(&codec_lock, K_FOREVER);

	__ASSERT(err == 0, "k_mutex_lock failed with %d", err);
}

static void codec_lock_give(void)
{
	__maybe_unused int err = k_mutex_unlock(&codec_lock);

	__ASSERT(err == 0, "k_mutex_unlock failed with %d", err);
}

static void stop_codec_output(void)
{
	CODEC_LOCK_ASSERT();
	if (!IS_ENABLED(CONFIG_SAMPLE_BT_AUDIO_BIDIRECTIONAL)) {
		audio_codec_stop_output(codec_dev);
	}
}

static void apply_volume(void)
{
	audio_property_value_t val;
	int ret;

	CODEC_LOCK_ASSERT();

	/* Map the 0..255 VCS scale onto the codec's output-volume range. The range is
	 * board/codec-specific and may be negative (e.g. a dB scale), so it is signed
	 * and comes from Kconfig.
	 */
	val.vol = CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_VOL_MIN +
		  (int)cached_vcs_volume *
			  (CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_VOL_MAX -
			   CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_VOL_MIN) /
			  255;
	ret = audio_codec_set_property(codec_dev, AUDIO_PROPERTY_OUTPUT_VOLUME,
				       AUDIO_CHANNEL_ALL, val);
	if (ret != 0) {
		LOG_ERR("codec volume set failed: %d", ret);
	}

	val.mute = cached_mute;
	ret = audio_codec_set_property(codec_dev, AUDIO_PROPERTY_OUTPUT_MUTE,
				       AUDIO_CHANNEL_ALL, val);
	if (ret != 0) {
		LOG_ERR("codec mute set failed: %d", ret);
	}

	ret = audio_codec_apply_properties(codec_dev);
	if (ret != 0) {
		LOG_ERR("codec apply_properties failed: %d", ret);
	}
}

/* I2S_TRIGGER_DRAIN is asynchronous: the transmitter keeps sending the blocks that are
 * already queued and only returns to READY once the TX queue empties. The driver frees
 * each TX block back to the slab once sent, so the slab being fully free means the DMA
 * no longer owns any block and a subsequent bring-up may reinitialise it.
 */
static void wait_for_tx_drain(void)
{
	const uint32_t frame_us = sink_cfg.frame_duration_us;
	k_timepoint_t deadline;

	if (frame_us == 0U) {
		return;
	}

	/* Worst case: every block queued, plus one frame of margin. */
	deadline = sys_timepoint_calc(K_USEC((uint64_t)(I2S_MEM_SLAB_BLOCKS + 1U) * frame_us));

	while (k_mem_slab_num_free_get(&i2s_mem_slab) < I2S_MEM_SLAB_BLOCKS) {
		if (sys_timepoint_expired(deadline)) {
			LOG_WRN("I2S TX drain timed out");
			return;
		}

		k_sleep(K_USEC(frame_us));
	}
}

static int configure_i2s_and_codec(void)
{
	/* const designated-init so every field is assigned and none is left
	 * indeterminate.
	 */
	const struct i2s_config i2s_cfg = {
		.word_size = SAMPLE_BIT_WIDTH,
		.channels = sink_cfg.channels,
		.format = I2S_FMT_DATA_FORMAT_I2S,
		.options = IS_ENABLED(CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_CLOCK_CONTROLLER) ?
			   I2S_OPT_BIT_CLK_TARGET | I2S_OPT_FRAME_CLK_TARGET :
			   I2S_OPT_BIT_CLK_CONTROLLER | I2S_OPT_FRAME_CLK_CONTROLLER,
		.frame_clk_freq = sink_cfg.sample_rate_hz,
		.mem_slab = &i2s_mem_slab,
		.block_size = sink_cfg.block_bytes,
		.timeout = I2S_TIMEOUT_MS,
	};
	/* Zero-initialized: several codec drivers (e.g. WM8962, TLV320) read mclk_freq
	 * to compute PLL/clock dividers, so it must not be left indeterminate.
	 */
	struct audio_codec_cfg codec_cfg = {0};
	int ret;

	CODEC_LOCK_ASSERT();

	codec_cfg.mclk_freq = (uint32_t)CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_MCLK_FREQUENCY;
	codec_cfg.dai_route = IS_ENABLED(CONFIG_SAMPLE_BT_AUDIO_BIDIRECTIONAL) ?
			      AUDIO_ROUTE_PLAYBACK_CAPTURE : AUDIO_ROUTE_PLAYBACK;
	codec_cfg.dai_type = AUDIO_DAI_TYPE_I2S;
	codec_cfg.dai_cfg.i2s.word_size = SAMPLE_BIT_WIDTH;
	codec_cfg.dai_cfg.i2s.channels = sink_cfg.channels;
	codec_cfg.dai_cfg.i2s.format = I2S_FMT_DATA_FORMAT_I2S;
	codec_cfg.dai_cfg.i2s.options =
		IS_ENABLED(CONFIG_SAMPLE_BT_AUDIO_PLAYBACK_CODEC_CLOCK_CONTROLLER) ?
		I2S_OPT_FRAME_CLK_CONTROLLER | I2S_OPT_BIT_CLK_CONTROLLER :
		I2S_OPT_FRAME_CLK_TARGET | I2S_OPT_BIT_CLK_TARGET;
	codec_cfg.dai_cfg.i2s.frame_clk_freq = sink_cfg.sample_rate_hz;
	codec_cfg.dai_cfg.i2s.mem_slab = &i2s_mem_slab;
	codec_cfg.dai_cfg.i2s.block_size = sink_cfg.block_bytes;

	ret = k_mem_slab_init(&i2s_mem_slab, i2s_slab_buffer, sink_cfg.block_bytes,
			      I2S_MEM_SLAB_BLOCKS);
	if (ret < 0) {
		LOG_DBG("k_mem_slab_init failed: %d", ret);
		return ret;
	}

	/* Configure the I2S controller (MCLK/BCLK source) before the codec so the codec
	 * sees a stable MCLK when it locks its internal PLL/FLL.
	 */
	ret = i2s_configure(codec_tx, I2S_DIR_TX, &i2s_cfg);
	if (ret != 0) {
		LOG_DBG("i2s_configure failed: %d", ret);
		return ret;
	}

	ret = audio_codec_configure(codec_dev, &codec_cfg);
	if (ret != 0) {
		LOG_DBG("audio_codec_configure failed: %d", ret);
		return ret;
	}

	return 0;
}

int sample_bt_audio_pcm_sink_init(void)
{
	if (!device_is_ready(codec_tx)) {
		LOG_DBG("%s not ready", codec_tx->name);
		return -EIO;
	}
	if (!device_is_ready(codec_dev)) {
		LOG_DBG("%s not ready", codec_dev->name);
		return -EIO;
	}

	return 0;
}

int sample_bt_audio_pcm_sink_configure(const struct sample_bt_audio_pcm_sink_cfg *cfg)
{
	bool changed;
	int ret;

	codec_lock_take();
	changed = atomic_get(&configured) == 0 ||
		  cfg->sample_rate_hz != sink_cfg.sample_rate_hz ||
		  cfg->frame_duration_us != sink_cfg.frame_duration_us ||
		  cfg->channels != sink_cfg.channels || cfg->bits != sink_cfg.bits ||
		  cfg->block_bytes != sink_cfg.block_bytes;

	if (IS_ENABLED(CONFIG_SAMPLE_BT_AUDIO_BIDIRECTIONAL) &&
	    atomic_get(&configured) != 0 && changed) {
		codec_lock_give();
		return -EBUSY;
	}

	if (!changed) {
		codec_lock_give();
		return 0;
	}

	/* configure_i2s_and_codec() programs the hardware from sink_cfg. A partial failure
	 * (e.g. slab reinit and i2s_configure() succeed but audio_codec_configure() fails)
	 * can leave the hardware half-reprogrammed, so clear configured on any failure to
	 * force the next call to reprogram all components regardless of the requested format.
	 */
	sink_cfg = *cfg;

	ret = configure_i2s_and_codec();
	if (ret != 0) {
		(void)atomic_set(&configured, 0);
		codec_lock_give();
		return ret;
	}

	(void)atomic_set(&configured, 1);
	codec_lock_give();

	return 0;
}

int sample_bt_audio_pcm_sink_start(void)
{
	/* Static: sized to the worst-case block, off the caller stack. */
	static uint8_t silence[SAMPLE_BT_AUDIO_PCM_SINK_MAX_BLOCK_BYTES];
	int ret;

	codec_lock_take();

	apply_volume();

	/* Power up / unmute the codec's output path. Configuring the DAI alone is not
	 * enough - several audio_codec drivers gate the DAC on start_output().
	 */
	audio_codec_start_output(codec_dev);

	/* Recover from I2S_STATE_ERROR left over by a prior underrun/overrun before priming.
	 * PREPARE is only valid in ERROR state, and in ERROR state i2s_buf_write() itself
	 * fails with -EIO, so this must run before the pre-fill or recovery never happens. On
	 * the normal (non-recovery) path the driver is already READY and returns -EIO, which
	 * is the expected benign case; any other error is a genuine failure worth flagging.
	 */
	ret = i2s_trigger(codec_tx, I2S_DIR_TX, I2S_TRIGGER_PREPARE);
	if (ret == -EIO) {
		LOG_DBG("i2s_trigger PREPARE: already READY");
	} else if (ret != 0) {
		LOG_DBG("i2s_trigger PREPARE failed: %d", ret);
		stop_codec_output();
		codec_lock_give();
		return ret;
	}

	/* Prime the DMA queue with silence so START has valid frames to transmit
	 * from the moment the transmitter is enabled. The running worker fills the rest.
	 */
	(void)memset(silence, 0, sink_cfg.block_bytes);
	for (uint32_t i = 0; i < I2S_PREFILL_BLOCKS; i++) {
		int wret = i2s_buf_write(codec_tx, silence, sink_cfg.block_bytes);

		if (wret < 0) {
			LOG_DBG("silence pre-fill %u failed: %d", i, wret);
			stop_codec_output();
			codec_lock_give();
			return wret;
		}
	}

	ret = i2s_trigger(codec_tx, I2S_DIR_TX, I2S_TRIGGER_START);
	if (ret != 0) {
		LOG_DBG("i2s_trigger START failed: %d", ret);
		stop_codec_output();
		codec_lock_give();
		return ret;
	}

	codec_lock_give();
	return 0;
}

void sample_bt_audio_pcm_sink_stop(void)
{
	int ret;

	/* Documented graceful shutdown: DRAIN flushes what is already queued and
	 * transitions RUNNING -> STOPPING -> READY. Never use I2S_TRIGGER_DROP - some
	 * driver implementations busy-wait on FIFO empty and hang once the transmitter
	 * has already been disabled.
	 */
	ret = i2s_trigger(codec_tx, I2S_DIR_TX, I2S_TRIGGER_DRAIN);
	if (ret != 0) {
		LOG_ERR("i2s_trigger DRAIN failed: %d", ret);
	} else {
		wait_for_tx_drain();
	}

	/* Stop the codec only after the queued blocks have drained: codecs whose
	 * stop_output() gates the DAC would otherwise mute the tail still being clocked out.
	 */
	codec_lock_take();
	stop_codec_output();
	codec_lock_give();
}

#ifdef WM8962_SHELL_DIAG
enum pcm_mode {
	PCM_STEREO,
	PCM_MONO,
	PCM_LEFT,
	PCM_RIGHT,
	PCM_TONE_LEFT,
	PCM_TONE_RIGHT,
	PCM_TONE_BOTH,
};

static atomic_t pcm_mode;
static const struct i2c_dt_spec wm_bus = I2C_DT_SPEC_GET(DT_NODELABEL(audio_codec));

static int wm_read(uint8_t reg, uint16_t *value)
{
	uint8_t addr[] = {0U, reg};
	uint8_t data[2];
	int err = i2c_write_read_dt(&wm_bus, addr, sizeof(addr), data, sizeof(data));

	if (err == 0) {
		*value = sys_get_be16(data);
	}
	return err;
}

static int wm_route(bool direct)
{
	static uint16_t saved[2];
	static bool saved_valid;
	int err;

	CODEC_LOCK_ASSERT();
	if (!saved_valid) {
		if (!direct) {
			return -ENOENT;
		}
		for (size_t i = 0U; i < ARRAY_SIZE(saved); i++) {
			err = wm_read(0x64U + i, &saved[i]);
			if (err != 0) {
				return err;
			}
		}
		saved_valid = true;
	}

	/* Match the SDK's direct DAC routing for the two headphone mixers. */
	for (size_t i = 0U; i < ARRAY_SIZE(saved); i++) {
		uint8_t data[4] = {0U, 0x64U + i};
		uint16_t value = direct ? 0U : saved[i];
		uint16_t actual;

		sys_put_be16(value, &data[2]);
		err = i2c_write_dt(&wm_bus, data, sizeof(data));
		if (err != 0) {
			return err;
		}
		err = wm_read(data[1], &actual);
		if (err != 0 || actual != value) {
			return err != 0 ? err : -EIO;
		}
	}
	saved_valid = direct;
	return 0;
}

static int cmd_stereo(const struct shell *sh, size_t argc, char **argv)
{
	static const char *const modes[] = {
		"original", "mono", "left", "right", "tone-left", "tone-right", "tone-both",
	};
	static const uint8_t regs[] = {
		0x02U, 0x03U, 0x04U, 0x05U, 0x06U, 0x07U, 0x08U, 0x09U, 0x0AU, 0x0BU,
		0x0EU, 0x19U, 0x1AU, 0x1BU, 0x38U, 0x39U, 0x3AU, 0x64U, 0x65U,
	};
	int err = 0;

	ARG_UNUSED(argc);
	for (size_t i = 0U; i < ARRAY_SIZE(modes); i++) {
		if (strcmp(argv[1], modes[i]) == 0) {
			atomic_set(&pcm_mode, i);
			shell_print(sh, "PCM: %s", modes[i]);
			return 0;
		}
	}

	codec_lock_take();
	if (atomic_get(&configured) == 0) {
		err = -EAGAIN;
	} else if (strcmp(argv[1], "dump") == 0) {
		uint16_t values[ARRAY_SIZE(regs)];

		for (size_t i = 0U; i < ARRAY_SIZE(regs); i++) {
			err = wm_read(regs[i], &values[i]);
			if (err != 0) {
				break;
			}
		}
		codec_lock_give();
		if (err == 0) {
			shell_print(sh, "PCM: %s", modes[atomic_get(&pcm_mode)]);
			for (size_t i = 0U; i < ARRAY_SIZE(regs); i++) {
				shell_print(sh, "R%02x = 0x%04x", regs[i], values[i]);
			}
			return 0;
		}
		shell_error(sh, "WM8962 read failed: %d", err);
		return err;
	} else if (strcmp(argv[1], "direct") == 0 || strcmp(argv[1], "restore") == 0) {
		err = wm_route(strcmp(argv[1], "direct") == 0);
	} else {
		err = -EINVAL;
	}
	codec_lock_give();
	if (err != 0) {
		shell_error(sh, "stereo %s failed: %d", argv[1], err);
	} else {
		shell_print(sh, "Headphone routing: %s", argv[1]);
	}
	return err;
}

SHELL_CMD_ARG_REGISTER(stereo, NULL,
		       "dump | direct | restore | original | mono | left | right | "
		       "tone-left | tone-right | tone-both", cmd_stereo, 2, 0);

static void pcm_test(int16_t *pcm, size_t frames, enum pcm_mode mode)
{
	/* 1 kHz at 48 kHz, -24 dBFS. Each 10 ms block contains ten cycles. */
	static const int16_t sine[] = {
		0, 267, 530, 784, 1024, 1247, 1448, 1625, 1774, 1892, 1978, 2031,
		2048, 2031, 1978, 1892, 1774, 1625, 1448, 1247, 1024, 784, 530, 267,
		0, -267, -530, -784, -1024, -1247, -1448, -1625, -1774, -1892, -1978, -2031,
		-2048, -2031, -1978, -1892, -1774, -1625, -1448, -1247, -1024, -784, -530, -267,
	};

	for (size_t i = 0U; i < frames; i++, pcm += 2) {
		if (mode == PCM_MONO) {
			pcm[0] = (int16_t)(((int32_t)pcm[0] + pcm[1]) / 2);
			pcm[1] = pcm[0];
		} else if (mode == PCM_LEFT) {
			pcm[1] = 0;
		} else if (mode == PCM_RIGHT) {
			pcm[0] = 0;
		} else {
			int16_t tone = sine[i % ARRAY_SIZE(sine)];

			pcm[0] = mode == PCM_TONE_RIGHT ? 0 : tone;
			pcm[1] = mode == PCM_TONE_LEFT ? 0 : tone;
		}
	}
}
#endif /* WM8962_SHELL_DIAG */

int sample_bt_audio_pcm_sink_write(void *block, size_t bytes)
{
#ifdef WM8962_SHELL_DIAG
	enum pcm_mode mode = atomic_get(&pcm_mode);

	if (mode != PCM_STEREO && bytes == SAMPLE_BT_AUDIO_PCM_SINK_MAX_BLOCK_BYTES &&
	    sink_cfg.block_bytes == bytes && sink_cfg.sample_rate_hz == 48000U) {
		void *test_block;
		int err;

		err = k_mem_slab_alloc(&i2s_mem_slab, &test_block, K_MSEC(I2S_TIMEOUT_MS));
		if (err != 0) {
			return err;
		}
		memcpy(test_block, block, bytes);
		pcm_test(test_block, SAMPLE_BT_AUDIO_PCM_SINK_MAX_SAMPLES, mode);
		err = i2s_write(codec_tx, test_block, bytes);
		if (err != 0) {
			k_mem_slab_free(&i2s_mem_slab, test_block);
		}
		return err;
	}
#endif
	return i2s_buf_write(codec_tx, block, bytes);
}

void sample_bt_audio_pcm_sink_set_volume(uint8_t vcs_volume)
{
	codec_lock_take();
	cached_vcs_volume = vcs_volume;
	if (atomic_get(&configured) != 0) {
		apply_volume();
	}
	codec_lock_give();
}

void sample_bt_audio_pcm_sink_set_mute(bool mute)
{
	codec_lock_take();
	cached_mute = mute;
	if (atomic_get(&configured) != 0) {
		apply_volume();
	}
	codec_lock_give();
}
