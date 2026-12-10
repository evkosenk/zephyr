/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Minimal peer: complete the primary's startup exchange, then connect a user
 * endpoint. All peer traffic goes through the UART emulator, not CPC internals.
 */
#include <string.h>

#include <zephyr/sys/byteorder.h>
#include <zephyr/ztest.h>

#include "peer.h"
#include "sli_cpc_control.h"

#define PEER_MTU 64U
#define DATA_ADDR 90U
#define PEER_WAIT K_MSEC(600)

static void peer_startup(void)
{
	uint8_t payload[PEER_MTU];
	uint8_t response[sizeof(sli_cpc_control_header_t) + sizeof(uint32_t)];
	sli_cpc_hdr_t hdr;
	sli_cpc_hdr_t reply = {0};
	uint8_t seq = 0x10U;

	do {
		zassert_true(test_read_packet(&hdr, payload, sizeof(payload), PEER_WAIT),
			     "control SYN missing");
	} while (sli_cpc_header_get_address(&hdr) != 0U || !sli_cpc_header_is_syn(&hdr));

	sli_cpc_header_set_address(&reply, 0U);
	sli_cpc_header_set_syn(&reply, true);
	sli_cpc_header_set_ack_request(&reply, true);
	sli_cpc_header_set_payload_size(&reply, PEER_MTU);
	reply.seq = seq++;
	reply.ack = hdr.seq + 1U;
	reply.rx_wnd = 1U;
	test_send_packet(&reply, NULL, false, false);

	for (uint8_t type = SLI_CPC_CTRL_TYPE_PROTOCOL_VERSION;
	     type <= SLI_CPC_CTRL_TYPE_BUS_ENABLE; type++) {
		sli_cpc_control_header_t request;
		sli_cpc_control_header_t ctrl;
		uint16_t data_len = 0U;

		do {
			zassert_true(test_read_packet(&hdr, payload, sizeof(payload), PEER_WAIT),
				     "startup request %u missing", type);
		} while (sli_cpc_header_get_address(&hdr) != 0U ||
			 sli_cpc_header_get_payload_size(&hdr) == 0U);
		zassert_true(sli_cpc_header_get_payload_size(&hdr) >= sizeof(request));
		memcpy(&request, payload, sizeof(request));
		zassert_equal(sli_cpc_control_header_get_type(&request), type);
		zassert_false(sli_cpc_control_header_is_response(&request));
		zassert_equal(hdr.ack, seq, "peer response was not acknowledged");

		memset(response, 0, sizeof(response));
		ctrl = request;
		ctrl.type |= SLI_CPC_CTRL_TYPE_RESPONSE_FLAG;
		ctrl.status = SLI_CPC_CTRL_STATUS_OK;
		if (type == SLI_CPC_CTRL_TYPE_PROTOCOL_VERSION) {
			data_len = sizeof(sli_cpc_protocol_version_response_t);
			zassert_equal(sli_cpc_header_get_payload_size(&hdr),
				      sizeof(request) + data_len);
			memcpy(&response[sizeof(ctrl)], &payload[sizeof(request)], data_len);
		} else if (type == SLI_CPC_CTRL_TYPE_RESET_REASON) {
			data_len = sizeof(sli_cpc_reset_reason_response_t);
		}
		sli_cpc_control_header_set_payload_size(&ctrl, data_len);
		memcpy(response, &ctrl, sizeof(ctrl));
		sli_cpc_header_set_syn(&reply, false);
		sli_cpc_header_set_payload_size(&reply, sizeof(ctrl) + data_len);
		reply.seq = seq++;
		reply.ack = hdr.seq + 1U;
		test_send_packet(&reply, response, false, false);
	}

	do {
		zassert_true(test_read_packet(&hdr, payload, sizeof(payload), PEER_WAIT),
			     "bus-enable response was not acknowledged");
	} while (sli_cpc_header_get_address(&hdr) != 0U || hdr.ack != seq);
}

struct endpoint_events {
	struct k_sem connected;
	struct k_sem received;
	struct k_sem closed;
	sl_cpc_buf_t *buf;
};

static void endpoint_event(sl_cpc_ep_t *ep, sl_cpc_ep_event_type_t type,
			   const sl_cpc_ep_event_t *event, void *arg)
{
	struct endpoint_events *events = arg;

	ARG_UNUSED(ep);
	switch (type) {
	case SL_CPC_EP_EVENT_CONNECTED:
		k_sem_give(&events->connected);
		break;
	case SL_CPC_EP_EVENT_RECV:
		events->buf = event->recv.buf;
		k_sem_give(&events->received);
		break;
	case SL_CPC_EP_EVENT_CLOSED:
		k_sem_give(&events->closed);
		break;
	case SL_CPC_EP_EVENT_ERROR:
		zassert_unreachable("user endpoint error: %u", event->error.status);
		break;
	default:
		break;
	}
}

void test_peer_payload(sl_cpc_bus_t *bus)
{
	struct endpoint_events events;
	sl_cpc_ep_t ep;
	sl_cpc_buf_t buf;
	uint8_t storage[PEER_MTU] __aligned(SL_CPC_BUF_MIN_ALIGNMENT);
	const uint8_t payload[] = "CPC payload delivered to Zephyr";
	sli_cpc_hdr_t hdr;
	sli_cpc_hdr_t reply = {0};
	uint8_t wire_payload[PEER_MTU];

	peer_startup();
	zassert_ok(k_sem_init(&events.connected, 0, 1));
	zassert_ok(k_sem_init(&events.received, 0, 1));
	zassert_ok(k_sem_init(&events.closed, 0, 1));
	zassert_equal(sl_cpc_ep_init(&ep, DATA_ADDR, sizeof(storage), endpoint_event, &events),
		      SL_STATUS_OK);
	sl_cpc_buf_init(&buf, storage, sizeof(storage));
	zassert_equal(sl_cpc_ep_push_recv_buf(&ep, &buf), SL_STATUS_OK);
	zassert_equal(sl_cpc_ep_listen(&ep, bus), SL_STATUS_OK);

	sli_cpc_header_set_address(&reply, DATA_ADDR);
	sli_cpc_header_set_syn(&reply, true);
	sli_cpc_header_set_ack_request(&reply, true);
	sli_cpc_header_set_payload_size(&reply, PEER_MTU);
	reply.seq = 0x20U;
	reply.rx_wnd = 1U;
	test_send_packet(&reply, NULL, false, false);
	do {
		zassert_true(test_read_packet(&hdr, wire_payload, sizeof(wire_payload), PEER_WAIT),
			     "user SYN reply missing");
	} while (sli_cpc_header_get_address(&hdr) != DATA_ADDR);
	zassert_true(sli_cpc_header_is_syn(&hdr));
	zassert_equal(hdr.ack, 0x21U);

	sli_cpc_header_set_syn(&reply, false);
	sli_cpc_header_set_ack_request(&reply, false);
	sli_cpc_header_set_payload_size(&reply, 0U);
	reply.seq++;
	reply.ack = hdr.seq + 1U;
	test_send_packet(&reply, NULL, false, false);
	zassert_ok(k_sem_take(&events.connected, PEER_WAIT), "user endpoint not connected");

	sli_cpc_header_set_ack_request(&reply, true);
	sli_cpc_header_set_payload_size(&reply, sizeof(payload));
	test_send_packet(&reply, payload, true, false);
	zassert_not_equal(k_sem_take(&events.received, K_MSEC(30)), 0,
			  "corrupt payload delivered");

	/* Same sequence after a CRC error; split header, payload and CRC across RX events. */
	test_send_packet(&reply, payload, false, true);
	zassert_ok(k_sem_take(&events.received, PEER_WAIT), "valid payload not delivered");
	zassert_equal(events.buf, &buf);
	zassert_equal(events.buf->tot_len, sizeof(payload));
	zassert_mem_equal(events.buf->ptr, payload, sizeof(payload));
	do {
		zassert_true(test_read_packet(&hdr, wire_payload, sizeof(wire_payload), PEER_WAIT),
			     "payload ACK missing");
	} while (sli_cpc_header_get_address(&hdr) != DATA_ADDR || hdr.ack != reply.seq + 1U);

	sl_cpc_ep_close(&ep);
	zassert_ok(k_sem_take(&events.closed, PEER_WAIT), "user endpoint did not close");
	zassert_equal(sl_cpc_ep_deinit(&ep), SL_STATUS_OK);
}
