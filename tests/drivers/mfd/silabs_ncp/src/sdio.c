/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sd/sd.h>
#include <zephyr/sd/sdio.h>
#include <zephyr/ztest.h>

static atomic_t polls;
static sdhc_interrupt_cb_t card_callback;
static void *card_callback_data;

int __wrap_sd_init(const struct device *dev, struct sd_card *card);
int __wrap_sdio_init_func(struct sd_card *card, struct sdio_func *func,
			 enum sdio_func_num num);
int __wrap_sdio_enable_func(struct sdio_func *func);
int __wrap_sdio_set_block_size(struct sdio_func *func, uint16_t size);
int __wrap_sdio_read_byte(struct sdio_func *func, uint32_t reg, uint8_t *val);
int __wrap_sdio_write_byte(struct sdio_func *func, uint32_t reg, uint8_t val);
int __wrap_sdio_write_blocks_fifo(struct sdio_func *func, uint32_t addr,
				uint8_t *data, uint32_t blocks);

/* Enumeration succeeds; the real transport discovers the host's IRQ capability. */
int __wrap_sd_init(const struct device *dev, struct sd_card *card)
{
	if (DT_PROP_OR(DT_PATH(zephyr_user), fail_enumeration, 0)) {
		return -EIO;
	}
	card->sdhc = dev;
	card->func0.card = card;
	return 0;
}

int __wrap_sdio_init_func(struct sd_card *card, struct sdio_func *func,
			 enum sdio_func_num num)
{
	func->card = card;
	func->num = num;
	return 0;
}

int __wrap_sdio_enable_func(struct sdio_func *func)
{
	ARG_UNUSED(func);
	return 0;
}

int __wrap_sdio_set_block_size(struct sdio_func *func, uint16_t size)
{
	func->block_size = size;
	return 0;
}

int __wrap_sdio_read_byte(struct sdio_func *func, uint32_t reg, uint8_t *val)
{
	if (func->num == SDIO_FUNC_NUM_1 && reg == 0x08U) {
		atomic_inc(&polls);
	}
	*val = 0U;
	return 0;
}

int __wrap_sdio_write_byte(struct sdio_func *func, uint32_t reg, uint8_t val)
{
	ARG_UNUSED(func);
	ARG_UNUSED(reg);
	ARG_UNUSED(val);
	return 0;
}

int __wrap_sdio_write_blocks_fifo(struct sdio_func *func, uint32_t addr,
				  uint8_t *data, uint32_t blocks)
{
	ARG_UNUSED(func);
	ARG_UNUSED(addr);
	ARG_UNUSED(data);
	ARG_UNUSED(blocks);
	return 0;
}

static int host_pm_action(const struct device *dev, enum pm_device_action action)
{
	ARG_UNUSED(dev);

	return action == PM_DEVICE_ACTION_SUSPEND || action == PM_DEVICE_ACTION_RESUME
		       ? 0 : -ENOTSUP;
}

static int host_init(const struct device *dev)
{
	return pm_device_runtime_enable(dev);
}

static int host_enable_interrupt(const struct device *dev, sdhc_interrupt_cb_t callback,
				 int sources, void *user_data)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(sources);

	if (!DT_PROP(DT_NODELABEL(sdhc_test), card_irq)) {
		return -ENOSYS;
	}
	card_callback = callback;
	card_callback_data = user_data;
	return 0;
}

static int host_disable_interrupt(const struct device *dev, int sources)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(sources);

	card_callback = NULL;
	return 0;
}

static DEVICE_API(sdhc, host_api) = {
	.enable_interrupt = host_enable_interrupt,
	.disable_interrupt = host_disable_interrupt,
};
PM_DEVICE_DT_DEFINE(DT_NODELABEL(sdhc_test), host_pm_action);
DEVICE_DT_DEFINE(DT_NODELABEL(sdhc_test), host_init, PM_DEVICE_DT_GET(DT_NODELABEL(sdhc_test)),
		 NULL, NULL, POST_KERNEL, 75, &host_api);

static void raise_card_interrupt(const void *arg)
{
	const struct device *host = arg;

	zassert_not_null(card_callback, "card interrupt not enabled on resume");
	card_callback(host, SDHC_INT_SDIO, card_callback_data);
}

static void test_irq_readiness(const struct device *host)
{
	const struct gpio_dt_spec wake =
		GPIO_DT_SPEC_GET_OR(DT_NODELABEL(ncp_sdio), host_wake_gpios, {0});

	zassert_equal(atomic_get(&polls), 0, "read before startup readiness interrupt");
	zassert_ok(gpio_emul_input_set(wake.port, wake.pin, 0));
	k_sleep(K_MSEC(10));
	zassert_equal(atomic_get(&polls), 0, "read before resume readiness interrupt");
	irq_offload(raise_card_interrupt, host);
	k_sleep(K_MSEC(10));
	zassert_equal(atomic_get(&polls), 1, "readiness interrupt was not serviced once");
	zassert_ok(gpio_emul_input_set(wake.port, wake.pin, 1));
	k_sleep(K_MSEC(10));
	zassert_equal(pm_device_runtime_usage(host), 0, "wake release leaked PM reference");
}

ZTEST(silabs_ncp_sdio, test_polling_requires_awake_peer)
{
	const struct device *ncp = DEVICE_DT_GET(DT_NODELABEL(ncp_sdio));
	const struct device *host = DEVICE_DT_GET(DT_NODELABEL(sdhc_test));

	k_sleep(K_MSEC(30));
	if (DT_PROP_OR(DT_PATH(zephyr_user), fail_enumeration, 0)) {
		const struct gpio_dt_spec wake =
			GPIO_DT_SPEC_GET_OR(DT_NODELABEL(ncp_sdio), wake_gpios, {0});

		zassert_false(device_is_ready(ncp), "enumeration failure was ignored");
		zassert_equal(gpio_emul_output_get(wake.port, wake.pin), 1,
			      "failed initialization keeps the peer awake");
		zassert_equal(pm_device_runtime_usage(host), 0, "enumeration leaked PM reference");
	} else if (DT_PROP(DT_NODELABEL(sdhc_test), card_irq)) {
		zassert_true(device_is_ready(ncp), "interrupt-driven peer initialization failed");
		test_irq_readiness(host);
	} else if (DT_NODE_HAS_PROP(DT_NODELABEL(ncp_sdio), wake_gpios)) {
		zassert_equal(atomic_get(&polls), 0, "polled a potentially sleeping peer");
		zassert_false(device_is_ready(ncp), "sleeping peer accepted without card IRQ");
		zassert_equal(pm_device_runtime_usage(host), 0, "failed init leaked PM reference");
		const struct gpio_dt_spec wake =
			GPIO_DT_SPEC_GET_OR(DT_NODELABEL(ncp_sdio), wake_gpios, {0});

		zassert_equal(gpio_emul_output_get(wake.port, wake.pin), 1,
			      "failed bus start keeps the peer awake");
	} else {
		zassert_true(device_is_ready(ncp), "always-awake polling no longer supported");
		zassert_true(atomic_get(&polls) > 0, "always-awake peer was not polled");
	}
}

ZTEST_SUITE(silabs_ncp_sdio, NULL, NULL, NULL, NULL, NULL);
