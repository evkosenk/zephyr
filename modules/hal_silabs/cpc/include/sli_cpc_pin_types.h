/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Pin type of the CPC core, on top of the Zephyr GPIO API. The core expects
 * this header from its port, see sli_cpc_pin.h.
 */

#ifndef SLI_CPC_PIN_TYPES_H
#define SLI_CPC_PIN_TYPES_H

#include <zephyr/drivers/gpio.h>

typedef void (*sli_cpc_pin_callback_t)(void *context);

/* The core drives the pin with physical levels: the flags of the spec are ignored */
typedef struct gpio_dt_spec sl_cpc_pin_config_t;

typedef struct {
	sl_cpc_pin_config_t config;
	struct gpio_callback gpio_cb;
	sli_cpc_pin_callback_t callback;
	void *context;
} sli_cpc_pin_t;

#endif /* SLI_CPC_PIN_TYPES_H */
