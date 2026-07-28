/******************************************************************************
 *
 *  Copyright (C) 2025 STMicroelectronics
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at:
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 *
 *  Unless required by applicable law or agreed to in writing, software
 *  distributed under the License is distributed on an "AS IS" BASIS,
 *  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 *  See the License for the specific language governing permissions and
 *  limitations under the License.
 *
 ******************************************************************************/

#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <pthread.h>
#include <unistd.h>
#include "stpropnci.h"
#include "stpropnci-internal.h"
#include "nci_defs.h"
#include "nfa_hci_defs.h"

static const uint8_t EVT_TRANSMIT_DATA = 0x10;

static bool g_outgoing_cb_called = false;
static void test_outgoing_cb(bool /*dir_to_nfcc*/, uint8_t* /*payload*/,
                             uint16_t /*payloadlen*/) {
  g_outgoing_cb_called = true;
}

class StpropnciTest : public ::testing::Test {
 protected:
  void SetUp() override {
    g_outgoing_cb_called = false;
    ASSERT_TRUE(stpropnci_init(1, test_outgoing_cb));
    stpropnci_state.apdu_pipe_id = 0x05;
  }

  void TearDown() override {
    stpropnci_deinit();
  }

  msg_t* GetPumpCommand(int max_retries = 50) {
    msg_t* m = nullptr;
    for (int i = 0; i < max_retries; i++) {
      pthread_mutex_lock(&stpropnci_state.pumpstate.pump_mtx);
      if (stpropnci_state.pumpstate.toAck.next != nullptr) {
        m = stpropnci_state.pumpstate.toAck.next;
      } else if (stpropnci_state.pumpstate.toSend.next != nullptr) {
        m = stpropnci_state.pumpstate.toSend.next;
      }
      pthread_mutex_unlock(&stpropnci_state.pumpstate.pump_mtx);
      if (m != nullptr && m->rspcb != nullptr) break;
      usleep(2000);
    }
    return m;
  }
};

TEST_F(StpropnciTest, ApduGateTransceive_OversizedPayload_IsRejected) {
  stpropnci_state.apdu_gate_ready = true;
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x05, ST_PROP_NCI_TRANSCEIVE_ADPU_GATE, 0x00, 0x01, 0x02, 0x03};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));
  ASSERT_NE(stpropnci_state.hci_rsp_cb, nullptr);

  std::vector<uint8_t> oversized_payload(400, 0xAA);
  oversized_payload[0] = 0x05;  // apdu_pipe_id
  oversized_payload[1] = (NFA_HCI_EVENT_TYPE << 6) | EVT_TRANSMIT_DATA;

  EXPECT_FALSE(stpropnci_state.hci_rsp_cb(oversized_payload.data(),
                                          oversized_payload.size()));
}

TEST_F(StpropnciTest, ApduGateTransceive_ShortPayload_IsRejected) {
  stpropnci_state.apdu_gate_ready = true;
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x05, ST_PROP_NCI_TRANSCEIVE_ADPU_GATE, 0x00, 0x01, 0x02, 0x03};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));
  ASSERT_NE(stpropnci_state.hci_rsp_cb, nullptr);

  uint8_t short_payload[] = {0x05};
  EXPECT_FALSE(stpropnci_state.hci_rsp_cb(short_payload, sizeof(short_payload)));
}

TEST_F(StpropnciTest, ApduGateTransceive_ValidPayload_IsAccepted) {
  stpropnci_state.apdu_gate_ready = true;
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x05, ST_PROP_NCI_TRANSCEIVE_ADPU_GATE, 0x00, 0x01, 0x02, 0x03};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));
  ASSERT_NE(stpropnci_state.hci_rsp_cb, nullptr);

  uint8_t valid_payload[] = {0x05, (NFA_HCI_EVENT_TYPE << 6) | EVT_TRANSMIT_DATA,
                             0x11, 0x22, 0x33, 0x44};
  EXPECT_TRUE(stpropnci_state.hci_rsp_cb(valid_payload, sizeof(valid_payload)));
}

TEST_F(StpropnciTest, ApduGateAtr_ShortPayload_ReturnsStatusFailed) {
  stpropnci_state.apdu_gate_ready = true;
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x02, ST_PROP_NCI_SETUP_ADPU_GATE, 0x00};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));
  ASSERT_NE(stpropnci_state.hci_rsp_cb, nullptr);

  uint8_t short_payload[] = {0x05};
  EXPECT_TRUE(stpropnci_state.hci_rsp_cb(short_payload, sizeof(short_payload)));
  EXPECT_GE(*stpropnci_state.tmpbufflen, 5);
  EXPECT_EQ(stpropnci_state.tmpbuff[3], ST_PROP_NCI_SETUP_ADPU_GATE);
  EXPECT_EQ(stpropnci_state.tmpbuff[4], NCI_STATUS_FAILED);
}

TEST_F(StpropnciTest, GetCustomPollingRsp_OversizedPayload_IsRejected) {
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x01, ST_PROP_GET_RF_CUSTOM_POLL_FRAME};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));

  msg_t* m = GetPumpCommand();
  ASSERT_NE(m, nullptr);
  ASSERT_NE(m->rspcb, nullptr);

  std::vector<uint8_t> oversized_rsp(400, 0xBB);
  oversized_rsp[0] = (NCI_MT_RSP << NCI_MT_SHIFT) | NCI_GID_PROP;
  oversized_rsp[1] = ST_PROP_NCI_OID;
  oversized_rsp[2] = ST_PROP_GET_RF_CUSTOM_POLL_FRAME;

  EXPECT_FALSE(m->rspcb(MSG_DIR_FROM_NFCC, oversized_rsp.data(),
                        oversized_rsp.size(), NCI_MT_RSP, NCI_GID_PROP,
                        ST_PROP_NCI_OID));
}

TEST_F(StpropnciTest, GetCustomPollingRsp_ShortPayload_IsRejected) {
  uint8_t cmd[] = {(NCI_MT_CMD << NCI_MT_SHIFT) | NCI_GID_PROP, ST_PROP_NCI_OID,
                   0x01, ST_PROP_GET_RF_CUSTOM_POLL_FRAME};
  stpropnci_process(MSG_DIR_FROM_STACK, cmd, sizeof(cmd));

  msg_t* m = GetPumpCommand();
  ASSERT_NE(m, nullptr);
  ASSERT_NE(m->rspcb, nullptr);

  uint8_t short_rsp[] = {(NCI_MT_RSP << NCI_MT_SHIFT) | NCI_GID_PROP,
                         ST_PROP_NCI_OID};
  EXPECT_FALSE(m->rspcb(MSG_DIR_FROM_NFCC, short_rsp, sizeof(short_rsp),
                        NCI_MT_RSP, NCI_GID_PROP, ST_PROP_NCI_OID));
}
