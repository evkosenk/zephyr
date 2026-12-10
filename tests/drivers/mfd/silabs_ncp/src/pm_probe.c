/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * uart_emul has no PM device. Route only its runtime get/put calls to a test
 * device backed by the real runtime-PM implementation. This checks the NCP's
 * calls and reference accounting, not uart_emul's power management.
 */
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/device.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/ztest.h>

#include "pm_probe.h"

static atomic_t isr_calls;
static atomic_t errors;
static atomic_t fail_suspend;
static atomic_t expected_errors;
static atomic_t fail_resume;
static atomic_t resume_error_pending;
static atomic_t expected_resume_errors;

int __real_pm_device_runtime_get(const struct device *dev);
int __real_pm_device_runtime_put(const struct device *dev);
int __wrap_pm_device_runtime_get(const struct device *dev);
int __wrap_pm_device_runtime_put(const struct device *dev);

static int probe_action(const struct device *dev, enum pm_device_action action)
{
	ARG_UNUSED(dev);

	if (k_is_in_isr()) {
		atomic_inc(&isr_calls);
	}
	if (action != PM_DEVICE_ACTION_RESUME && action != PM_DEVICE_ACTION_SUSPEND) {
		return -ENOTSUP;
	}
	if (action == PM_DEVICE_ACTION_SUSPEND && atomic_cas(&fail_suspend, 1, 0)) {
		return -EBUSY;
	}
	if (action == PM_DEVICE_ACTION_RESUME && atomic_cas(&fail_resume, 1, 0)) {
		atomic_set(&resume_error_pending, 1);
		return -EIO;
	}
	return 0;
}

static int probe_init(const struct device *dev)
{
	return pm_device_runtime_enable(dev);
}

PM_DEVICE_DEFINE(uart_pm_probe, probe_action);
DEVICE_DEFINE(uart_pm_probe, "uart_pm_probe", probe_init, PM_DEVICE_GET(uart_pm_probe),
	      NULL, NULL, POST_KERNEL, 75, NULL);

static bool is_test_uart(const struct device *dev)
{
	return dev == DEVICE_DT_GET(DT_BUS(DT_NODELABEL(ncp)));
}

int __wrap_pm_device_runtime_get(const struct device *dev)
{
	bool uart = is_test_uart(dev);
	int ret;

	if (uart && k_is_in_isr()) {
		atomic_inc(&isr_calls);
	}
	ret = __real_pm_device_runtime_get(uart ? DEVICE_GET(uart_pm_probe) : dev);
	if (uart && ret != 0) {
		if (ret == -EIO && atomic_cas(&resume_error_pending, 1, 0)) {
			atomic_inc(&expected_resume_errors);
		} else {
			atomic_inc(&errors);
		}
	}
	return ret;
}

int __wrap_pm_device_runtime_put(const struct device *dev)
{
	bool uart = is_test_uart(dev);
	int ret;

	if (uart && k_is_in_isr()) {
		atomic_inc(&isr_calls);
	}
	ret = __real_pm_device_runtime_put(uart ? DEVICE_GET(uart_pm_probe) : dev);
	if (uart && ret != 0) {
		if (ret == -EBUSY) {
			atomic_inc(&expected_errors);
		} else {
			atomic_inc(&errors);
		}
	}
	return ret;
}

int test_uart_pm_usage(void)
{
	return pm_device_runtime_usage(DEVICE_GET(uart_pm_probe));
}

void test_uart_pm_check(void)
{
	zassert_equal(atomic_get(&isr_calls), 0, "runtime PM called from ISR");
	zassert_equal(atomic_get(&errors), 0, "runtime PM call failed");
}

void test_uart_pm_fail_suspend(void)
{
	atomic_set(&fail_suspend, 1);
}

void test_uart_pm_suspend_recovered(void)
{
	zassert_equal(atomic_get(&fail_suspend), 0, "suspend failure not injected");
	zassert_equal(atomic_get(&expected_errors), 1, "suspend failure not observed");
}

void test_uart_pm_fail_resume(void)
{
	atomic_set(&fail_resume, 1);
}

void test_uart_pm_resume_recovered(void)
{
	zassert_equal(atomic_get(&fail_resume), 0, "resume failure not injected");
	zassert_equal(atomic_get(&expected_resume_errors), 1, "resume failure not observed");
}
