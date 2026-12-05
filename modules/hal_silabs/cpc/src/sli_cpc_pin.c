/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pin API of the CPC core (see sli_cpc_pin.h), on top of the Zephyr GPIO API.
 * The core works with physical levels, so the pins are accessed raw.
 */

#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/util.h>

#include "sl_status.h"
#include "sli_cpc_pin.h"

static void cpc_pin_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	sli_cpc_pin_t *pin = CONTAINER_OF(cb, sli_cpc_pin_t, gpio_cb);
	sli_cpc_pin_callback_t callback = pin->callback;

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	if (callback != NULL) {
		callback(pin->context);
	}
}

sl_status_t sli_cpc_pin_configure(const sli_cpc_pin_t *pin, sli_cpc_pin_mode_t mode, bool level)
{
	const struct gpio_dt_spec *spec = &pin->config;
	gpio_flags_t flags;
	int ret;

	switch (mode) {
	case SLI_CPC_PIN_MODE_DISABLED:
		flags = GPIO_DISCONNECTED;
		break;
	case SLI_CPC_PIN_MODE_INPUT_PULL_UP:
		flags = GPIO_INPUT | GPIO_PULL_UP;
		break;
	case SLI_CPC_PIN_MODE_OUTPUT:
		flags = level ? GPIO_OUTPUT_HIGH : GPIO_OUTPUT_LOW;
		break;
	default:
		return SL_STATUS_INVALID_PARAMETER;
	}

	ret = gpio_pin_configure(spec->port, spec->pin, flags);
	if (ret == -ENOTSUP && mode == SLI_CPC_PIN_MODE_DISABLED) {
		/* Not every GPIO controller can disconnect a pin */
		ret = gpio_pin_configure(spec->port, spec->pin, GPIO_INPUT);
	}

	return ret == 0 ? SL_STATUS_OK : SL_STATUS_FAIL;
}

sl_status_t sli_cpc_pin_configure_interrupt(sli_cpc_pin_t *pin, sli_cpc_pin_callback_t callback,
					    void *context)
{
	const struct gpio_dt_spec *spec = &pin->config;
	int ret;

	pin->callback = callback;
	pin->context = context;
	gpio_init_callback(&pin->gpio_cb, cpc_pin_isr, BIT(spec->pin));

	ret = gpio_add_callback(spec->port, &pin->gpio_cb);
	if (ret != 0) {
		goto err;
	}

	ret = gpio_pin_interrupt_configure(spec->port, spec->pin, GPIO_INT_EDGE_BOTH);
	if (ret != 0) {
		(void)gpio_remove_callback(spec->port, &pin->gpio_cb);
		goto err;
	}

	/* An edge before the interrupt was enabled is lost: the callback reads
	 * the level, let it see a line that is already asserted.
	 */
	callback(context);

	return SL_STATUS_OK;

err:
	pin->callback = NULL;
	pin->context = NULL;

	return SL_STATUS_FAIL;
}

void sli_cpc_pin_disable_interrupt(sli_cpc_pin_t *pin)
{
	const struct gpio_dt_spec *spec = &pin->config;

	(void)gpio_pin_interrupt_configure(spec->port, spec->pin, GPIO_INT_DISABLE);
	(void)gpio_remove_callback(spec->port, &pin->gpio_cb);
	pin->callback = NULL;
	pin->context = NULL;
}

sl_status_t sli_cpc_pin_get_input(const sli_cpc_pin_t *pin, bool *level)
{
	int ret = gpio_pin_get_raw(pin->config.port, pin->config.pin);

	if (ret < 0) {
		return SL_STATUS_FAIL;
	}
	*level = ret != 0;

	return SL_STATUS_OK;
}

sl_status_t sli_cpc_pin_set(const sli_cpc_pin_t *pin)
{
	return gpio_pin_set_raw(pin->config.port, pin->config.pin, 1) == 0 ? SL_STATUS_OK
									   : SL_STATUS_FAIL;
}

sl_status_t sli_cpc_pin_clear(const sli_cpc_pin_t *pin)
{
	return gpio_pin_set_raw(pin->config.port, pin->config.pin, 0) == 0 ? SL_STATUS_OK
									   : SL_STATUS_FAIL;
}
