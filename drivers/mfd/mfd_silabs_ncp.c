/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Services of the "silabs,ncp" device and helpers shared by its transports.
 */

#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>

LOG_MODULE_REGISTER(mfd_silabs_ncp, CONFIG_MFD_LOG_LEVEL);

#include "mfd_silabs_ncp.h"
#include "sli_cpc_port_pm.h"

#define NCP_BUS_RETRY_DELAY K_MSEC(10)

/* Kconfig cannot express NUM_COOP_PRIORITIES-1 as a range bound */
BUILD_ASSERT(CONFIG_MFD_SILABS_NCP_WQ_PRIORITY < CONFIG_NUM_COOP_PRIORITIES,
	     "MFD_SILABS_NCP_WQ_PRIORITY must be a cooperative priority");

static void ncp_bus_get(struct ncp_common *common)
{
	if (atomic_inc(&common->bus_users) == 0) {
		(void)k_work_reschedule_for_queue(&common->mfd.wq, &common->work, K_NO_WAIT);
	}
}

static void ncp_bus_put(struct ncp_common *common)
{
	atomic_val_t users = atomic_dec(&common->bus_users);

	__ASSERT(users > 0, "%s: unbalanced bus release", common->dev->name);
	if (users == 1) {
		(void)k_work_reschedule_for_queue(&common->mfd.wq, &common->work, K_NO_WAIT);
	}
}

void ncp_bus_init_release(struct ncp_common *common)
{
	ncp_bus_put(common);
}

bool ncp_bus_update(struct ncp_common *common)
{
	bool needed = atomic_get(&common->bus_users) > 0;
	int ret;

	if (needed && !common->bus_active) {
		ret = pm_device_runtime_get(common->bus_dev);
		if (ret < 0) {
			LOG_ERR("%s: cannot resume %s: %d", common->dev->name,
				common->bus_dev->name, ret);
			(void)k_work_reschedule_for_queue(&common->mfd.wq, &common->work,
							  NCP_BUS_RETRY_DELAY);
			return false;
		}
		common->bus_active = true;
		if (common->bus_ops->resume != NULL) {
			common->bus_ops->resume(common->dev);
		}
	} else if (!needed && common->bus_active) {
		ret = common->bus_ops->suspend(common->dev);
		if (ret == -EAGAIN) {
			return true;
		}
		ret = pm_device_runtime_put(common->bus_dev);
		if (ret < 0) {
			LOG_ERR("%s: cannot release %s: %d", common->dev->name,
				common->bus_dev->name, ret);
			/* A failed put retains the PM reference. Restore the transport
			 * and retry rather than acquiring another reference on resume.
			 */
			if (common->bus_ops->resume != NULL) {
				common->bus_ops->resume(common->dev);
			}
			(void)k_work_reschedule_for_queue(&common->mfd.wq, &common->work,
							  NCP_BUS_RETRY_DELAY);
			return false;
		}
		common->bus_active = false;
	}

	return common->bus_active;
}

int ncp_wake_hold(const struct ncp_wake_config *wake)
{
	if (wake->gpio.port == NULL) {
		return 0;
	}

	return gpio_pin_configure(wake->gpio.port, wake->gpio.pin, GPIO_OUTPUT_LOW);
}

void ncp_wake_release(const struct ncp_wake_config *wake)
{
	int ret;

	if (wake->gpio.port == NULL) {
		return;
	}

	/* Core teardown may have disconnected the pin. Drive its inactive level. */
	ret = gpio_pin_configure(wake->gpio.port, wake->gpio.pin, GPIO_OUTPUT_HIGH);
	if (ret < 0) {
		LOG_ERR("cannot release wake GPIO %s:%u: %d",
			wake->gpio.port->name, wake->gpio.pin, ret);
	}
}

/*
 * Called by the core from the initialization of the bus, not from an
 * interrupt. The work queue resumes or suspends the bus controller.
 */
void sli_cpc_port_pm_runtime_get(const sl_cpc_bus_t *bus)
{
	ncp_bus_get(CONTAINER_OF(bus, struct ncp_common, mfd.cpc_bus));
}

void sli_cpc_port_pm_runtime_put(const sl_cpc_bus_t *bus)
{
	ncp_bus_put(CONTAINER_OF(bus, struct ncp_common, mfd.cpc_bus));
}

#if defined(CONFIG_SILABS_CPC_PM_RUNTIME)
/*
 * Called by the core from the initialization of the bus and from its thread:
 * for each frame to send and while the co-processor asserts host-wake-gpios.
 */
sl_status_t ncp_drv_pm_runtime_resume(sl_cpc_bus_t *bus)
{
	ncp_bus_get(CONTAINER_OF(bus, struct ncp_common, mfd.cpc_bus));

	return SL_STATUS_OK;
}

void ncp_drv_pm_runtime_suspend(sl_cpc_bus_t *bus)
{
	ncp_bus_put(CONTAINER_OF(bus, struct ncp_common, mfd.cpc_bus));
}
#endif
