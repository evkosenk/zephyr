/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Data and helpers shared by the transports of the "silabs,ncp" device.
 */

#ifndef ZEPHYR_DRIVERS_MFD_MFD_SILABS_NCP_H_
#define ZEPHYR_DRIVERS_MFD_MFD_SILABS_NCP_H_

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/mfd/silabs_ncp.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/util.h>

#include "sl_cpc.h"
#include "sl_cpc_bus.h"
#include "sl_cpc_config.h"
#include "sli_cpc_bus.h"
#include "sli_cpc_drv.h"
#include "sli_cpc_frame.h"
#include "sli_cpc_frame_list.h"
#include "sli_cpc_hdr.h"
#include "sli_cpc_memory.h"

/*
 * Wake lines between the host and the co-processor, from the wake-gpios,
 * wake-delay-us and host-wake-gpios properties. The lines are active low and
 * accessed by their physical level.
 */
struct ncp_wake_config {
	/* Driven by the host to wake the co-processor up */
	struct gpio_dt_spec gpio;
	/* Wait for the co-processor to confirm that it is awake */
	bool confirm;
	/* Otherwise, wait this delay before the first frame */
	uint32_t delay_us;
	/* Driven by the co-processor to wake the host up */
	struct gpio_dt_spec host_gpio;
};

#define NCP_WAKE_CONFIG_INST(inst)                                                                 \
	{                                                                                          \
		.gpio = GPIO_DT_SPEC_INST_GET_OR(inst, wake_gpios, {0}),                           \
		.confirm = !DT_INST_NODE_HAS_PROP(inst, wake_delay_us),                            \
		.delay_us = DT_INST_PROP_OR(inst, wake_delay_us, 0),                               \
		.host_gpio = GPIO_DT_SPEC_INST_GET_OR(inst, host_wake_gpios, {0}),                 \
	}

/*
 * Use of the bus controller by a transport, called from its work queue by
 * ncp_bus_update().
 */
struct ncp_bus_ops {
	/* Start using the bus controller, after it was resumed. Optional */
	void (*resume)(const struct device *dev);
	/* Stop using the bus controller, before it is suspended. Returns
	 * -EAGAIN while a transfer is in flight: the transport calls
	 * ncp_bus_update() again when it ends.
	 */
	int (*suspend)(const struct device *dev);
};

/*
 * Common part of the data of a transport. Must be the first member of the
 * data of every transport: the services of the device find it there.
 */
struct ncp_common {
	struct mfd_silabs_ncp_data mfd;
	/* Stack of the thread of the CPC core for this bus */
	K_KERNEL_STACK_MEMBER(cpc_stack, CONFIG_MFD_SILABS_NCP_CPC_STACK_SIZE);
	const struct device *dev;
	/* Controller of the bus the co-processor sits on */
	const struct device *bus_dev;
	const struct ncp_bus_ops *bus_ops;
	/* Users of the bus: the initialization of the device and the CPC core */
	atomic_t bus_users;
	/* The bus controller is resumed and used by the transport. Owned by
	 * the work queue.
	 */
	bool bus_active;
	/* Runs the transport on the work queue */
	struct k_work_delayable work;
	/* The CPC bus is started */
	bool running;
	/* Frames submitted by the core, waiting for transmission */
	sli_cpc_frame_list_t tx_queue;
	/* Frames sent on the wire, waiting to be handed back to the core */
	sli_cpc_frame_list_t tx_done;
	/* Pre-allocated RX frames */
	sli_cpc_frame_list_t rx_free;
	/* Received frames, waiting to be read by the core */
	sli_cpc_frame_list_t rx_pending;
};

/*
 * Initialize the common data of a "silabs,ncp" device and start its work queue,
 * with the given work handler. bus_dev is the controller of the bus of the
 * device, resumed until ncp_bus_start() returns so that the transport can
 * initialize the co-processor. Called by the transports at the beginning of
 * their device initialization, before anything can schedule work.
 */
static inline int ncp_common_init(struct ncp_common *common, const struct device *dev,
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
	k_work_queue_init(&common->mfd.wq);
	k_work_queue_start(&common->mfd.wq, common->mfd.wq_stack,
			   K_KERNEL_STACK_SIZEOF(common->mfd.wq_stack),
			   K_PRIO_COOP(CONFIG_MFD_SILABS_NCP_WQ_PRIORITY), &cfg);

	return 0;
}

/*
 * Release the initialization reference, including when a transport fails before
 * ncp_bus_start(). The work queue stops using the controller and releases PM.
 */
void ncp_bus_init_release(struct ncp_common *common);

/*
 * Resume or suspend the bus controller as its users require. Called by the
 * transports from their work handler, before they touch the bus. Returns true
 * when the transport may use the bus.
 */
bool ncp_bus_update(struct ncp_common *common);

/*
 * Assert the wake line, if any, so that the co-processor stays awake while the
 * transport initializes. The CPC core takes the line over when the bus starts.
 */
int ncp_wake_hold(const struct ncp_wake_config *wake);

/* Release a wake line held during initialization when the transport fails. */
void ncp_wake_release(const struct ncp_wake_config *wake);

/*
 * Initialize and start the CPC bus with the given driver operations and wake
 * line. Called by the transports at the end of their device initialization.
 */
#if defined(CONFIG_SILABS_CPC_SLEEPY_REMOTE)
static inline sl_cpc_wake_out_mode_t ncp_wake_out_mode(const struct ncp_wake_config *wake)
{
	if (wake->gpio.port == NULL) {
		return SL_CPC_WAKE_OUT_DISABLED;
	}

	return wake->confirm ? SL_CPC_WAKE_OUT_MODE_CONFIRM : SL_CPC_WAKE_OUT_MODE_DELAY;
}
#endif

static inline int ncp_bus_start(struct ncp_common *common, const sli_cpc_drv_ops_t *ops,
				const struct ncp_wake_config *wake)
{
	const struct device *dev = common->dev;
	sl_cpc_bus_t *bus = &common->mfd.cpc_bus;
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
	if (ret < 0) {
		ncp_wake_release(wake);
	}
	/* The CPC core holds the bus from now on, as long as it needs it */
	ncp_bus_init_release(common);

	return ret;
}

#if defined(CONFIG_SILABS_CPC_PM_RUNTIME)
/* Driver operations: the CPC core needs the bus, or does not anymore */
sl_status_t ncp_drv_pm_runtime_resume(sl_cpc_bus_t *bus);
void ncp_drv_pm_runtime_suspend(sl_cpc_bus_t *bus);
#endif

/*
 * Take every RX frame the pool can give, so that the transport receives ahead
 * of the core, and run the transport if it had none. Called when the bus
 * starts and whenever the core frees a RX frame.
 */
static inline void ncp_refill_rx(struct ncp_common *common)
{
	sl_cpc_frame_t *frame;
	unsigned int key;
	bool was_empty;

	key = irq_lock();
	was_empty = sli_cpc_frame_list_empty(&common->rx_free);
	irq_unlock(key);

	frame = sli_cpc_frame_new(&common->mfd.cpc_bus, true);
	while (frame != NULL) {
		key = irq_lock();
		sli_cpc_frame_list_push_back(&common->rx_free, frame);
		irq_unlock(key);
		frame = sli_cpc_frame_new(&common->mfd.cpc_bus, true);
	}

	if (was_empty) {
		(void)k_work_reschedule_for_queue(&common->mfd.wq, &common->work, K_NO_WAIT);
	}
}

/*
 * Frames the core may hand to the transport. The transports send one frame per
 * transfer and keep one ready while the previous one is on the wire; a deeper
 * queue would only let the acknowledgment and the receive window written in
 * the header by the core go stale. ncp_drv_write_slots() is the same as a
 * driver operation.
 */
static inline uint32_t ncp_write_slots(struct ncp_common *common)
{
	unsigned int key;
	bool empty;

	key = irq_lock();
	empty = sli_cpc_frame_list_empty(&common->tx_queue);
	irq_unlock(key);

	return empty ? 1U : 0U;
}

static inline uint32_t ncp_drv_write_slots(sl_cpc_bus_t *bus)
{
	return ncp_write_slots(CONTAINER_OF(bus, struct ncp_common, mfd.cpc_bus));
}

/*
 * Drop a RX frame after sli_cpc_alloc_rx_payload() was attempted on it: give
 * the payload chain back to the endpoint, release the endpoint reference and
 * free the frame. The core then calls on_rx_frame_free().
 */
static inline void ncp_drop_rx_frame(sl_cpc_frame_t *frame)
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

/* Copy a contiguous buffer into a payload chain */
static inline void ncp_copy_to_chain(sl_cpc_buf_t *payload, const uint8_t *src, uint16_t len)
{
	sl_cpc_buf_t *buf = payload;

	while (buf && len > 0) {
		uint16_t chunk = MIN(buf->len, len);

		memcpy(buf->ptr, src, chunk);
		src += chunk;
		len -= chunk;
		buf = (sl_cpc_buf_t *)buf->node.node;
	}
}

/* Copy a payload chain into a contiguous buffer */
static inline void ncp_copy_from_chain(uint8_t *dst, const sl_cpc_buf_t *payload, uint16_t len)
{
	const sl_cpc_buf_t *buf = payload;

	while (buf && len > 0) {
		uint16_t chunk = MIN(buf->len, len);

		memcpy(dst, buf->ptr, chunk);
		dst += chunk;
		len -= chunk;
		buf = (const sl_cpc_buf_t *)buf->node.node;
	}
}

#endif /* ZEPHYR_DRIVERS_MFD_MFD_SILABS_NCP_H_ */
