/*
 * Copyright (c) 2026 Silicon Laboratories Inc.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Wake lines of the silabs,ncp UART transport. The test plays the
 * co-processor on an emulated UART.
 *
 * Wake-out: the host asserts wake-gpios before it transmits and releases it
 * once everything is sent. The first frame of the host is enough to trigger
 * the line.
 *
 * Wake-in: the host suspends the UART while host-wake-gpios is released and
 * it has nothing to send, and resumes it while the line is asserted. A frame
 * to an endpoint that does not exist probes it: the host answers it with a
 * reset frame once the UART receives. The peer then completes startup and sends
 * corrupt and fragmented payloads to a connected user endpoint. The emulated
 * UART keeps bytes while reception is disabled, unlike a powered-down UART.
 */

#include <string.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/mfd/silabs_ncp.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/init.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "sli_cpc_crc.h"
#include "sli_cpc_hdr.h"
#include "sli_cpc_timer.h"
#include "pm_probe.h"
#include "peer.h"

#define NCP_NODE DT_NODELABEL(ncp)

#define NCP_PREAMBLE       0xEBU
#define NCP_CRC_SIZE       sizeof(uint16_t)
#define NCP_HDR_BLOCK_SIZE (1U + SLI_CPC_HEADER_SIZE + NCP_CRC_SIZE)

/* Endpoint that the host does not open */
#define PROBE_ADDR 0x42U

/* Wake confirmation timeout of the CPC core, and some margin */
#define WAKE_CONFIRM_TIMEOUT K_MSEC(1500)
#define WAKE_STEP_TIMEOUT    K_MSEC(100)

/* Within the shortest retransmission period of the host, 100 ms */
#define HOST_IDLE_DELAY K_MSEC(10)
#define PROBE_TIMEOUT   K_MSEC(30)
#define START_LOW DT_PROP_OR(DT_PATH(zephyr_user), host_wake_start_low, 0)
#define INIT_FAILURE DT_PROP_OR(DT_PATH(zephyr_user), expect_init_failure, 0)
#define BOTH_CONFIRM (DT_NODE_HAS_PROP(NCP_NODE, wake_gpios) && \
		      DT_NODE_HAS_PROP(NCP_NODE, host_wake_gpios) && \
		      !DT_NODE_HAS_PROP(NCP_NODE, wake_delay_us))

static const struct device *const uart = DEVICE_DT_GET(DT_BUS(NCP_NODE));
static const struct gpio_dt_spec wake = GPIO_DT_SPEC_GET_OR(NCP_NODE, wake_gpios, {0});
static const struct gpio_dt_spec host_wake = GPIO_DT_SPEC_GET_OR(NCP_NODE, host_wake_gpios, {0});

static void wait_pm_usage(int32_t expected);

static atomic_t expire_on_confirm;
static atomic_t auto_confirm;
static atomic_t confirm_pending;

sl_status_t __real_sli_cpc_timer_stop(sli_cpc_timer_t *timer);
sl_status_t __wrap_sli_cpc_timer_stop(sli_cpc_timer_t *timer);

static void expire_wake_timer(const void *arg)
{
	sli_cpc_timer_t *timer = (sli_cpc_timer_t *)arg;

	timer->callback(timer, timer->data);
}

sl_status_t __wrap_sli_cpc_timer_stop(sli_cpc_timer_t *timer)
{
	if (atomic_cas(&expire_on_confirm, 1, 0)) {
		unsigned int key = irq_lock();
		bool enabled = arch_irq_unlocked(key);

		irq_unlock(key);
		/* Model expiry immediately before cancellation, unless IRQs are masked. */
		if (enabled) {
			irq_offload(expire_wake_timer, timer);
		}
	}
	return __real_sli_cpc_timer_stop(timer);
}

struct wake_edge {
	int64_t time;
	int32_t level;
};

static struct {
	struct k_spinlock lock;
	struct wake_edge edges[32];
	size_t count;
	atomic_t tx_count;
	atomic_t early_tx;
	atomic_t short_delay;
} monitor;

static void wake_changed(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	int32_t level = gpio_emul_output_get(port, wake.pin);
	k_spinlock_key_t key = k_spin_lock(&monitor.lock);
	size_t count = monitor.count;

	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	if (count < ARRAY_SIZE(monitor.edges) &&
	    (count == 0U || monitor.edges[count - 1U].level != level)) {
		monitor.edges[count] = (struct wake_edge){.time = k_uptime_get(), .level = level};
		monitor.count++;
	}
	k_spin_unlock(&monitor.lock, key);
	if (level == 0) {
		atomic_set(&confirm_pending, 1);
	}
}

static void tx_ready(const struct device *dev, size_t size, void *arg)
{
	const int64_t delay_ms = DT_PROP_OR(NCP_NODE, wake_delay_us, 0) / USEC_PER_MSEC;
	k_spinlock_key_t key;

	ARG_UNUSED(dev);
	ARG_UNUSED(size);
	ARG_UNUSED(arg);
	atomic_inc(&monitor.tx_count);
	if (wake.port == NULL) {
		return;
	}
	if (gpio_emul_output_get(wake.port, wake.pin) != 0) {
		atomic_inc(&monitor.early_tx);
	}
	key = k_spin_lock(&monitor.lock);
	if (monitor.count == 0U ||
	    k_uptime_get() - monitor.edges[monitor.count - 1U].time < delay_ms) {
		atomic_inc(&monitor.short_delay);
	}
	k_spin_unlock(&monitor.lock, key);
}

/*
 * gpio_emul applies its pull-up on configure. Override that level before the
 * CPC registers its interrupt, modelling an externally driven startup-low pin.
 * No edge is delivered to CPC: only its call-on-configure can discover the low.
 */
static void startup_low(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(pins);
	zassert_ok(gpio_remove_callback(port, cb));
	zassert_ok(gpio_emul_input_set(port, host_wake.pin, 0));
}

static int monitor_init(void)
{
	static struct gpio_callback wake_cb;
	static struct gpio_callback startup_cb;
	int ret;

	if (wake.port != NULL) {
		gpio_init_callback(&wake_cb, wake_changed, BIT(wake.pin));
		ret = gpio_add_callback(wake.port, &wake_cb);
		if (ret != 0) {
			return ret;
		}
	}
	if (START_LOW) {
		gpio_init_callback(&startup_cb, startup_low, BIT(host_wake.pin));
		ret = gpio_add_callback(host_wake.port, &startup_cb);
		if (ret != 0) {
			return ret;
		}
	}
	uart_emul_callback_tx_data_ready_set(uart, tx_ready, NULL);
	return 0;
}

SYS_INIT(monitor_init, POST_KERNEL, 76);

static struct wake_edge get_edge(size_t index)
{
	struct wake_edge edge = {.level = -1};
	k_spinlock_key_t key = k_spin_lock(&monitor.lock);

	if (index < monitor.count) {
		edge = monitor.edges[index];
	}
	k_spin_unlock(&monitor.lock, key);
	return edge;
}

/* Physical level of the wake line, low is asserted */
static bool wait_wake_level(int level, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);

	while (gpio_emul_output_get(wake.port, wake.pin) != level) {
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_sleep(K_MSEC(1));
	}

	return true;
}

static bool read_tx(uint8_t *buf, size_t len, k_timepoint_t end)
{
	size_t pos = 0;

	while (pos < len) {
		if (atomic_get(&auto_confirm) != 0 && atomic_cas(&confirm_pending, 1, 0)) {
			sli_cpc_hdr_t confirmation = {0};

			/* A WAKE-marked reset for a closed endpoint needs no reply. */
			sli_cpc_header_set_address(&confirmation, PROBE_ADDR);
			sli_cpc_header_set_wake(&confirmation, true);
			sli_cpc_header_set_reset(&confirmation, true);
			test_send_packet(&confirmation, NULL, false, false);
		}
		pos += uart_emul_get_tx_data(uart, &buf[pos], len - pos);
		if (pos == len) {
			break;
		}
		if (sys_timepoint_expired(end)) {
			return false;
		}
		k_sleep(K_MSEC(1));
	}

	return true;
}

/* Read a complete frame and validate both checksums, optionally retaining its payload. */
static bool read_packet(sli_cpc_hdr_t *hdr, uint8_t *payload, size_t capacity, k_timepoint_t end)
{
	uint8_t blk[NCP_HDR_BLOCK_SIZE];
	uint8_t data[256];
	uint8_t crc[NCP_CRC_SIZE];
	size_t len;

	if (!read_tx(blk, sizeof(blk), end)) {
		return false;
	}
	zassert_equal(blk[0], NCP_PREAMBLE, "frame without preamble");
	zassert_equal(sli_cpc_crc(&blk[1], SLI_CPC_HEADER_SIZE),
		      sys_get_le16(&blk[1 + SLI_CPC_HEADER_SIZE]), "invalid header CRC");
	(void)memcpy(hdr, &blk[1], sizeof(*hdr));

	len = sli_cpc_header_get_payload_size(hdr);
	zassert_true(len <= sizeof(data), "host payload exceeds test buffer");
	if (len > 0U) {
		zassert_true(read_tx(data, len, end), "truncated payload");
		zassert_true(read_tx(crc, sizeof(crc), end), "truncated payload CRC");
		zassert_equal(sli_cpc_crc(data, len), sys_get_le16(crc), "invalid payload CRC");
		if (payload != NULL) {
			zassert_true(len <= capacity, "payload exceeds peer buffer");
			memcpy(payload, data, len);
		}
	}

	return true;
}

static bool read_frame(sli_cpc_hdr_t *hdr, k_timepoint_t end)
{
	return read_packet(hdr, NULL, 0U, end);
}

bool test_read_packet(sli_cpc_hdr_t *hdr, uint8_t *payload, size_t capacity, k_timeout_t timeout)
{
	return read_packet(hdr, payload, capacity, sys_timepoint_calc(timeout));
}

void test_send_packet(const sli_cpc_hdr_t *hdr, const uint8_t *payload,
		      bool corrupt_payload, bool fragmented)
{
	uint8_t wire[NCP_HDR_BLOCK_SIZE + 64U + NCP_CRC_SIZE] = {NCP_PREAMBLE};
	size_t payload_len = sli_cpc_header_get_payload_size(hdr);
	size_t len = NCP_HDR_BLOCK_SIZE;

	zassert_true(payload_len <= 64U);
	memcpy(&wire[1], hdr, sizeof(*hdr));
	sys_put_le16(sli_cpc_crc(&wire[1], SLI_CPC_HEADER_SIZE),
		     &wire[1U + SLI_CPC_HEADER_SIZE]);
	if (payload_len > 0U) {
		memcpy(&wire[len], payload, payload_len);
		len += payload_len;
		sys_put_le16(sli_cpc_crc(payload, payload_len) ^ (corrupt_payload ? 1U : 0U),
			     &wire[len]);
		len += NCP_CRC_SIZE;
	}
	for (size_t pos = 0U; pos < len;) {
		size_t chunk = fragmented ? MIN(3U, len - pos) : len;

		zassert_equal(uart_emul_put_rx_data(uart, &wire[pos], chunk), chunk);
		pos += chunk;
		if (fragmented) {
			k_sleep(K_MSEC(2));
		}
	}
}

static bool wait_frame(k_timeout_t timeout)
{
	sli_cpc_hdr_t hdr;

	return read_frame(&hdr, sys_timepoint_calc(timeout));
}

static void wait_control_syn(void)
{
	k_timepoint_t end = sys_timepoint_calc(WAKE_STEP_TIMEOUT);
	sli_cpc_hdr_t hdr;

	while (read_frame(&hdr, end)) {
		if (sli_cpc_header_get_address(&hdr) == 0U && sli_cpc_header_is_syn(&hdr)) {
			zassert_true(sli_cpc_header_is_ack_requested(&hdr),
				     "SYN without ACK request");
			return;
		}
	}
	zassert_unreachable("queued control SYN was not sent");
}

/* Wait for the reset frame the host sends for a frame to a closed endpoint */
static bool wait_reset(uint16_t addr, k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);
	sli_cpc_hdr_t hdr;

	while (read_frame(&hdr, end)) {
		if (sli_cpc_header_is_reset(&hdr) && sli_cpc_header_get_address(&hdr) == addr) {
			return true;
		}
	}

	return false;
}

static void flush_tx(void)
{
	uint8_t buf[64];

	while (uart_emul_get_tx_data(uart, buf, sizeof(buf)) > 0U) {
	}
}

/* Frame without payload from the co-processor */
static void send_header(uint16_t addr, bool wake_bit, bool corrupt)
{
	uint8_t blk[NCP_HDR_BLOCK_SIZE] = {NCP_PREAMBLE};
	sli_cpc_hdr_t hdr = {0};

	sli_cpc_header_set_address(&hdr, addr);
	sli_cpc_header_set_payload_size(&hdr, 0U);
	sli_cpc_header_set_wake(&hdr, wake_bit);
	(void)memcpy(&blk[1], &hdr, sizeof(hdr));
	sys_put_le16(sli_cpc_crc(&blk[1], SLI_CPC_HEADER_SIZE), &blk[1 + SLI_CPC_HEADER_SIZE]);
	if (corrupt) {
		blk[sizeof(blk) - 1U] ^= 1U;
	}

	zassert_equal(uart_emul_put_rx_data(uart, blk, sizeof(blk)), sizeof(blk));
}

static void send_frame(uint16_t addr, bool wake_bit)
{
	send_header(addr, wake_bit, false);
}

static void assert_no_tx(k_timeout_t timeout)
{
	uint8_t byte;

	k_sleep(timeout);
	zassert_equal(uart_emul_get_tx_data(uart, &byte, 1), 0U, "sent without valid confirmation");
	zassert_equal(atomic_get(&monitor.tx_count), 0, "TX occurred before confirmation");
}

ZTEST(silabs_ncp_wake, test_wake_out_confirm)
{
	size_t falling = 0U;
	struct wake_edge asserted;
	struct wake_edge released;
	struct wake_edge retried;
	k_timepoint_t end;

	if (INIT_FAILURE || BOTH_CONFIRM || !DT_NODE_HAS_PROP(NCP_NODE, wake_gpios) ||
	    DT_NODE_HAS_PROP(NCP_NODE, wake_delay_us)) {
		ztest_test_skip();
	}

	zassert_true(wait_wake_level(0, WAKE_STEP_TIMEOUT), "wake line not asserted");

	/* Find the current assertion, ignoring the GPIO initialization levels. */
	while (get_edge(falling + 1U).level != -1) {
		falling++;
	}
	asserted = get_edge(falling);
	zassert_equal(asserted.level, 0);

	send_frame(PROBE_ADDR, false);
	assert_no_tx(PROBE_TIMEOUT);
	send_header(PROBE_ADDR, true, true);
	assert_no_tx(PROBE_TIMEOUT);

	end = sys_timepoint_calc(WAKE_CONFIRM_TIMEOUT);
	while (get_edge(falling + 2U).level == -1 && !sys_timepoint_expired(end)) {
		k_sleep(K_MSEC(1));
	}
	released = get_edge(falling + 1U);
	retried = get_edge(falling + 2U);
	zassert_equal(released.level, 1, "confirmation timeout did not release wake");
	zassert_equal(retried.level, 0, "confirmation timeout did not reassert wake");
	zassert_within(released.time - asserted.time, 1000, 20, "incorrect confirmation timeout");
	assert_no_tx(K_NO_WAIT);

	atomic_set(&expire_on_confirm,
		   DT_PROP_OR(DT_PATH(zephyr_user), wake_confirm_race, 0));
	send_frame(PROBE_ADDR, true);
	wait_control_syn();
	zassert_equal(atomic_get(&expire_on_confirm), 0, "timer-stop hook not exercised");
	zassert_true(wait_wake_level(1, WAKE_STEP_TIMEOUT), "wake line not released");
	zassert_equal(atomic_get(&monitor.early_tx), 0, "wake released before UART TX");
	wait_pm_usage(1);
	flush_tx();
}

ZTEST(silabs_ncp_wake, test_wake_out_delay)
{
	if (INIT_FAILURE || !DT_NODE_HAS_PROP(NCP_NODE, wake_gpios) ||
	    !DT_NODE_HAS_PROP(NCP_NODE, wake_delay_us) ||
	    DT_NODE_HAS_PROP(NCP_NODE, host_wake_gpios)) {
		ztest_test_skip();
	}

	/* A zero-delay pulse can finish before the test thread runs. tx_ready()
	 * samples its level when bytes appear, so do not require polling to see it.
	 */
	if (DT_PROP_OR(NCP_NODE, wake_delay_us, 0) > 0) {
		zassert_true(wait_wake_level(0, WAKE_STEP_TIMEOUT), "wake line not asserted");
	}
	wait_control_syn();
	zassert_true(wait_wake_level(1, WAKE_STEP_TIMEOUT), "wake line not released");
	zassert_equal(atomic_get(&monitor.short_delay), 0, "UART TX before wake delay");
	zassert_equal(atomic_get(&monitor.early_tx), 0, "wake released before UART TX");
	wait_pm_usage(1);
	flush_tx();
}

/*
 * The host also resumes the UART to send its own frames: it retransmits its
 * unanswered handshake after 100 ms, then doubles the timeout up to 500 ms.
 * Wait for one of them and for the UART to be suspended again. The probes
 * are sent in the quiet period that follows.
 */
static void wait_host_idle(void)
{
	zassert_true(wait_frame(K_MSEC(600)), "host does not retransmit");
	k_sleep(HOST_IDLE_DELAY);
	flush_tx();
}

static void set_host_wake_isr(const void *arg)
{
	int32_t level = *(const int32_t *)arg;

	zassert_true(k_is_in_isr(), "GPIO stimulus did not run in ISR context");
	zassert_ok(gpio_emul_input_set(host_wake.port, host_wake.pin, level));
}

static void set_host_wake(int32_t level)
{
	irq_offload(set_host_wake_isr, &level);
}

static void wait_pm_usage(int32_t expected)
{
	k_timepoint_t end = sys_timepoint_calc(PROBE_TIMEOUT);

	while (test_uart_pm_usage() != expected && !sys_timepoint_expired(end)) {
		k_sleep(K_MSEC(1));
	}
	zassert_equal(test_uart_pm_usage(), expected, "unbalanced UART runtime PM");
	test_uart_pm_check();
}

ZTEST(silabs_ncp_wake, test_wake_in)
{
	if (INIT_FAILURE || BOTH_CONFIRM || !DT_NODE_HAS_PROP(NCP_NODE, host_wake_gpios)) {
		ztest_test_skip();
	}

	if (START_LOW) {
		zassert_equal(gpio_pin_get_raw(host_wake.port, host_wake.pin), 0);
		zassert_true(wait_frame(WAKE_STEP_TIMEOUT), "initial host frame missing");
		k_sleep(HOST_IDLE_DELAY);
		wait_pm_usage(1);
		set_host_wake(1);
	}
	wait_host_idle();
	wait_pm_usage(0);
	send_frame(PROBE_ADDR, false);
	zassert_false(wait_reset(PROBE_ADDR, PROBE_TIMEOUT), "received while released");

	/* The frame sent while the host was suspended is received on the wake */
	set_host_wake(0);
	zassert_true(wait_reset(PROBE_ADDR, PROBE_TIMEOUT), "not received once asserted");
	wait_pm_usage(1);

	/* The host keeps receiving while the line stays asserted */
	k_sleep(HOST_IDLE_DELAY);
	send_frame(PROBE_ADDR, false);
	zassert_true(wait_reset(PROBE_ADDR, PROBE_TIMEOUT), "not received while asserted");
	wait_pm_usage(1);

	set_host_wake(1);
	wait_host_idle();
	wait_pm_usage(0);
	send_frame(PROBE_ADDR, false);
	zassert_false(wait_reset(PROBE_ADDR, PROBE_TIMEOUT), "received after the release");
	wait_pm_usage(0);

	/* Discard the emulator-only buffered probe before completing startup. */
	zassert_true(uart_emul_flush_rx_data(uart) > 0U);
	set_host_wake(0);
	test_peer_payload(mfd_silabs_ncp_cpc_bus(DEVICE_DT_GET(NCP_NODE)));
	wait_pm_usage(1);
	test_uart_pm_fail_suspend();
	set_host_wake(1);
	wait_pm_usage(0);
	test_uart_pm_suspend_recovered();
	/* Recovery must not just balance the count: reception must resume too. */
	if (DT_PROP_OR(DT_PATH(zephyr_user), fail_resume, 0)) {
		test_uart_pm_fail_resume();
	}
	set_host_wake(0);
	wait_pm_usage(1);
	send_frame(PROBE_ADDR, false);
	zassert_true(wait_reset(PROBE_ADDR, PROBE_TIMEOUT), "RX did not recover after failed put");
	set_host_wake(1);
	wait_pm_usage(0);
	if (DT_PROP_OR(DT_PATH(zephyr_user), fail_resume, 0)) {
		test_uart_pm_resume_recovered();
	}
	zassert_equal(atomic_get(&monitor.early_tx), 0, "wake released before UART TX");
	zassert_equal(atomic_get(&monitor.short_delay), 0, "UART TX before wake delay");
}

ZTEST(silabs_ncp_wake, test_init_failure)
{
	if (!INIT_FAILURE) {
		ztest_test_skip();
	}

	zassert_false(device_is_ready(DEVICE_DT_GET(NCP_NODE)), "initialization did not fail");
	wait_pm_usage(0);
}

ZTEST(silabs_ncp_wake, test_both_confirm)
{
	if (!BOTH_CONFIRM || INIT_FAILURE) {
		ztest_test_skip();
	}

	zassert_true(wait_wake_level(0, WAKE_STEP_TIMEOUT), "outgoing wake not asserted");
	assert_no_tx(PROBE_TIMEOUT);
	set_host_wake(0);
	wait_pm_usage(1);
	atomic_set(&confirm_pending, 1);
	atomic_set(&auto_confirm, 1);
	test_peer_payload(mfd_silabs_ncp_cpc_bus(DEVICE_DT_GET(NCP_NODE)));
	atomic_set(&auto_confirm, 0);
	zassert_true(wait_wake_level(1, WAKE_STEP_TIMEOUT), "outgoing wake not released");
	set_host_wake(1);
	wait_pm_usage(0);
	zassert_equal(atomic_get(&monitor.early_tx), 0, "wake released before UART TX");
}

ZTEST_SUITE(silabs_ncp_wake, NULL, NULL, NULL, NULL, NULL);
