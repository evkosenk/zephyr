/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SILABS_NCP_TEST_PM_PROBE_H_
#define SILABS_NCP_TEST_PM_PROBE_H_

int test_uart_pm_usage(void);
void test_uart_pm_check(void);
void test_uart_pm_fail_suspend(void);
void test_uart_pm_suspend_recovered(void);
void test_uart_pm_fail_resume(void);
void test_uart_pm_resume_recovered(void);

#endif /* SILABS_NCP_TEST_PM_PROBE_H_ */
