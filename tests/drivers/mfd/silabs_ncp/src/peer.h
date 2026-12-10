/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SILABS_NCP_TEST_PEER_H_
#define SILABS_NCP_TEST_PEER_H_

#include <zephyr/kernel.h>
#include "sl_cpc_bus.h"
#include "sli_cpc_hdr.h"

bool test_read_packet(sli_cpc_hdr_t *hdr, uint8_t *payload, size_t capacity, k_timeout_t timeout);
void test_send_packet(const sli_cpc_hdr_t *hdr, const uint8_t *payload,
		      bool corrupt_payload, bool fragmented);
void test_peer_payload(sl_cpc_bus_t *bus);

#endif /* SILABS_NCP_TEST_PEER_H_ */
