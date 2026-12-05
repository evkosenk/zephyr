/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Services of the "silabs,ncp" device and helpers shared by its transports.
 */

#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>

#include "mfd_silabs_ncp.h"
#include "sli_cpc_port_pm.h"

LOG_MODULE_REGISTER(mfd_silabs_ncp, CONFIG_MFD_LOG_LEVEL);

#define NCP_BUS_RETRY_DELAY K_MSEC(10)

/* Kconfig cannot express NUM_COOP_PRIORITIES-1 as a range bound */
BUILD_ASSERT(CONFIG_MFD_SILABS_NCP_WQ_PRIORITY < CONFIG_NUM_COOP_PRIORITIES,
	     "MFD_SILABS_NCP_WQ_PRIORITY must be a cooperative priority");

struct sl_cpc_bus *mfd_silabs_ncp_cpc_bus(const struct device *dev)
{
	struct ncp_common *common = dev->data;

	return &common->cpc_bus;
}

int mfd_silabs_ncp_wq_submit(const struct device *dev, struct k_work *work)
{
	struct ncp_common *common = dev->data;

	return k_work_submit_to_queue(&common->wq, work);
}

int mfd_silabs_ncp_wq_schedule(const struct device *dev, struct k_work_delayable *dwork,
			       k_timeout_t delay)
{
	struct ncp_common *common = dev->data;

	return k_work_schedule_for_queue(&common->wq, dwork, delay);
}

int mfd_silabs_ncp_wq_reschedule(const struct device *dev, struct k_work_delayable *dwork,
				 k_timeout_t delay)
{
	struct ncp_common *common = dev->data;

	return k_work_reschedule_for_queue(&common->wq, dwork, delay);
}

int ncp_common_init(struct ncp_common *common, const struct device *dev,
		    const struct device *bus_dev, const struct ncp_bus_ops *bus_ops,
		    k_work_handler_t handler)
{
	const struct k_work_queue_config cfg = {
		.name = dev->name,
	};
	int ret;

	common->dev = dev;
	common->bus_dev = bus_dev;
	common->bus_ops = bus_ops;

	/* Held by the initialization of the device, until ncp_bus_start() */
	ret = pm_device_runtime_get(bus_dev);
	if (ret < 0) {
		LOG_ERR("%s: cannot resume %s: %d", dev->name, bus_dev->name, ret);
		return ret;
	}
	(void)atomic_set(&common->bus_users, 1);
	common->bus_active = true;

	sli_cpc_frame_list_init(&common->tx_queue);
	sli_cpc_frame_list_init(&common->tx_done);
	sli_cpc_frame_list_init(&common->rx_free);
	sli_cpc_frame_list_init(&common->rx_pending);
	k_work_init_delayable(&common->work, handler);
	k_work_queue_init(&common->wq);
	k_work_queue_start(&common->wq, common->wq_stack, K_KERNEL_STACK_SIZEOF(common->wq_stack),
			   K_PRIO_COOP(CONFIG_MFD_SILABS_NCP_WQ_PRIORITY), &cfg);

	return 0;
}

static void ncp_bus_get(struct ncp_common *common)
{
	if (atomic_inc(&common->bus_users) == 0) {
		(void)k_work_reschedule_for_queue(&common->wq, &common->work, K_NO_WAIT);
	}
}

static void ncp_bus_put(struct ncp_common *common)
{
	atomic_val_t users = atomic_dec(&common->bus_users);

	__ASSERT(users > 0, "%s: unbalanced bus release", common->dev->name);
	if (users == 1) {
		(void)k_work_reschedule_for_queue(&common->wq, &common->work, K_NO_WAIT);
	}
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
			(void)k_work_reschedule_for_queue(&common->wq, &common->work,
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
		common->bus_active = false;
		ret = pm_device_runtime_put(common->bus_dev);
		if (ret < 0) {
			LOG_ERR("%s: cannot release %s: %d", common->dev->name,
				common->bus_dev->name, ret);
		}
	}

	return common->bus_active;
}

#if defined(CONFIG_SILABS_CPC_SLEEPY_REMOTE)
static sl_cpc_wake_out_mode_t ncp_wake_out_mode(const struct ncp_wake_config *wake)
{
	if (wake->gpio.port == NULL) {
		return SL_CPC_WAKE_OUT_DISABLED;
	}

	return wake->confirm ? SL_CPC_WAKE_OUT_MODE_CONFIRM : SL_CPC_WAKE_OUT_MODE_DELAY;
}
#endif

int ncp_wake_hold(const struct ncp_wake_config *wake)
{
	if (wake->gpio.port == NULL) {
		return 0;
	}

	return gpio_pin_configure(wake->gpio.port, wake->gpio.pin, GPIO_OUTPUT_LOW);
}

int ncp_bus_start(struct ncp_common *common, const sli_cpc_drv_ops_t *ops,
		  const struct ncp_wake_config *wake)
{
	const struct device *dev = common->dev;
	sl_cpc_bus_t *bus = &common->cpc_bus;
	const sl_cpc_bus_config_t cfg = {
		.is_secondary = false,
		.rx_frame_pool_count = CONFIG_MFD_SILABS_NCP_RX_FRAME_POOL_COUNT,
		.tx_frame_pool_count = CONFIG_MFD_SILABS_NCP_TX_FRAME_POOL_COUNT,
		.task_priority = osPriorityAboveNormal3,
		.task_stack_ptr = common->cpc_stack,
		.task_stack_len = K_KERNEL_STACK_SIZEOF(common->cpc_stack),
#if defined(CONFIG_SILABS_CPC_SLEEPY_REMOTE)
		.wake_out_mode = ncp_wake_out_mode(wake),
		.wake_out_pin = wake->gpio,
		.wake_out_delay_us = wake->delay_us,
#endif
#if defined(CONFIG_SILABS_CPC_PM_RUNTIME)
		.power_mode = wake->host_gpio.port != NULL ? SL_CPC_POWER_MODE_WAKE_FROM_GPIO
							   : SL_CPC_POWER_MODE_ALWAYS_ON,
		.wake_in_pin = wake->host_gpio,
		.wake_in_response = SL_CPC_WAKE_IN_RESPONSE_NONE,
#endif
	};
	sl_status_t status;
	int ret = 0;

	status = sli_cpc_bus_init(bus, &cfg, ops);
	if (status != SL_STATUS_OK) {
		LOG_ERR("%s: CPC bus init failed: %d", dev->name, status);
		ret = -EIO;
		goto out;
	}

	status = sl_cpc_bus_start(bus);
	if (status != SL_STATUS_OK) {
		LOG_ERR("%s: CPC bus start failed: %d", dev->name, status);
		sli_cpc_bus_deinit(bus);
		ret = -EIO;
	}

out:
	/* The CPC core holds the bus from now on, as long as it needs it */
	ncp_bus_put(common);

	return ret;
}

/*
 * Called by the core from the initialization of the bus, not from an
 * interrupt. The work queue resumes or suspends the bus controller.
 */
void sli_cpc_port_pm_runtime_get(const sl_cpc_bus_t *bus)
{
	ncp_bus_get(CONTAINER_OF(bus, struct ncp_common, cpc_bus));
}

void sli_cpc_port_pm_runtime_put(const sl_cpc_bus_t *bus)
{
	ncp_bus_put(CONTAINER_OF(bus, struct ncp_common, cpc_bus));
}

#if defined(CONFIG_SILABS_CPC_PM_RUNTIME)
/*
 * Called by the core from the initialization of the bus and from its thread:
 * for each frame to send and while the co-processor asserts host-wake-gpios.
 */
sl_status_t ncp_drv_pm_runtime_resume(sl_cpc_bus_t *bus)
{
	ncp_bus_get(CONTAINER_OF(bus, struct ncp_common, cpc_bus));

	return SL_STATUS_OK;
}

void ncp_drv_pm_runtime_suspend(sl_cpc_bus_t *bus)
{
	ncp_bus_put(CONTAINER_OF(bus, struct ncp_common, cpc_bus));
}
#endif

void ncp_refill_rx(struct ncp_common *common)
{
	sl_cpc_frame_t *frame;
	unsigned int key;
	bool was_empty;

	key = irq_lock();
	was_empty = sli_cpc_frame_list_empty(&common->rx_free);
	irq_unlock(key);

	frame = sli_cpc_frame_new(&common->cpc_bus, true);
	while (frame != NULL) {
		key = irq_lock();
		sli_cpc_frame_list_push_back(&common->rx_free, frame);
		irq_unlock(key);
		frame = sli_cpc_frame_new(&common->cpc_bus, true);
	}

	if (was_empty) {
		(void)k_work_reschedule_for_queue(&common->wq, &common->work, K_NO_WAIT);
	}
}

uint32_t ncp_write_slots(struct ncp_common *common)
{
	unsigned int key;
	bool empty;

	key = irq_lock();
	empty = sli_cpc_frame_list_empty(&common->tx_queue);
	irq_unlock(key);

	return empty ? 1U : 0U;
}

uint32_t ncp_drv_write_slots(sl_cpc_bus_t *bus)
{
	return ncp_write_slots(CONTAINER_OF(bus, struct ncp_common, cpc_bus));
}

void ncp_drop_rx_frame(sl_cpc_frame_t *frame)
{
	/* The payload comes from the endpoint, it cannot exist without it */
	__ASSERT(frame->ep != NULL || frame->payload == NULL, "payload without endpoint");

	if (frame->payload != NULL) {
		sli_cpc_buffer_chain_release(&frame->ep->rx_buffer_queue, frame->payload,
					     frame->ep->mtu.local);
		frame->payload = NULL;
	}
	sli_cpc_frame_put_ref(&frame);
}
