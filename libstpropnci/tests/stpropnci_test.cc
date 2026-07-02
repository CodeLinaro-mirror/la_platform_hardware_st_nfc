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
#include <vector>
#include "stpropnci.h"
#include "stpropnci-internal.h"
#include "nci_defs.h"
#include "nfa_hci_defs.h"
#include <nfc_api.h>

static const uint8_t EVT_TRANSMIT_DATA = 0x10;

static bool g_outgoing_cb_called = false;
static int g_outgoing_cb_count = 0;
static std::vector<uint8_t> g_outgoing_last_payload;
static void test_outgoing_cb(bool /*dir_to_nfcc*/, uint8_t* payload,
                             uint16_t payloadlen) {
  g_outgoing_cb_called = true;
  g_outgoing_cb_count++;
  g_outgoing_last_payload.assign(payload, payload + payloadlen);
}

class StpropnciTest : public ::testing::Test {
 protected:
  void SetUp() override {
    g_outgoing_cb_called = false;
    g_outgoing_cb_count = 0;
    g_outgoing_last_payload.clear();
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

bool WaitForOutgoingCb(int max_retries = 50) {
  for (int i = 0; i < max_retries; i++) {
    if (g_outgoing_cb_called) return true;
    usleep(2000);
  }
  return false;
}

TEST_F(StpropnciTest, CoreConnCredits_ShortPayload_DoesNotCrash) {
  stpropnci_state.hci_cr_cnt = 1;
  uint8_t pkt[] = {0x60, 0x06, 0x01, 0x00};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.hci_cr_cnt, 1);
}

TEST_F(StpropnciTest, CoreConnCredits_ValidPayload_DecrementsCredits) {
  stpropnci_state.hci_cr_cnt = 1;
  uint8_t pkt[] = {0x60, 0x06, 0x03, 0x01, NFC_HCI_CONN_ID, 0x01};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.hci_cr_cnt, 0);
}

TEST_F(StpropnciTest, RfIntfActivated_ShortPayload_DoesNotRemoveWatchdog) {
  ASSERT_TRUE(stpropnci_pump_watchdog_add(WD_FIELD_ON_TOO_LONG, 5000));
  bool found = false;
  pthread_mutex_lock(&stpropnci_state.pumpstate.pump_mtx);
  watchdog_t* curr = stpropnci_state.pumpstate.toWatch.next;
  while (curr != nullptr) {
    if (curr->event == WD_FIELD_ON_TOO_LONG) {
      found = true;
      break;
    }
    curr = curr->next;
  }
  pthread_mutex_unlock(&stpropnci_state.pumpstate.pump_mtx);
  ASSERT_TRUE(found);

  uint8_t pkt[] = {0x61, 0x05, 0x03, 0x00, 0x00, 0x00};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));

  found = false;
  pthread_mutex_lock(&stpropnci_state.pumpstate.pump_mtx);
  curr = stpropnci_state.pumpstate.toWatch.next;
  while (curr != nullptr) {
    if (curr->event == WD_FIELD_ON_TOO_LONG) {
      found = true;
      break;
    }
    curr = curr->next;
  }
  pthread_mutex_unlock(&stpropnci_state.pumpstate.pump_mtx);
  EXPECT_TRUE(found);
}

TEST_F(StpropnciTest, RfIntfActivated_ValidPayload_RemovesWatchdog) {
  ASSERT_TRUE(stpropnci_pump_watchdog_add(WD_FIELD_ON_TOO_LONG, 5000));
  uint8_t pkt[] = {0x61, 0x05, 0x04, 0x01, 0x01, 0x01, 0x01};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));

  bool found = false;
  pthread_mutex_lock(&stpropnci_state.pumpstate.pump_mtx);
  watchdog_t* curr = stpropnci_state.pumpstate.toWatch.next;
  while (curr != nullptr) {
    if (curr->event == WD_FIELD_ON_TOO_LONG) {
      found = true;
      break;
    }
    curr = curr->next;
  }
  pthread_mutex_unlock(&stpropnci_state.pumpstate.pump_mtx);
  EXPECT_FALSE(found);
}

TEST_F(StpropnciTest, RfEeAction_ShortPayload_IsRejected) {
  g_outgoing_cb_called = false;
  uint8_t pkt[] = {0x61, 0x09, 0x05, 0x01, 0x11, 0x01, 0x90, 0x05};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_TRUE(WaitForOutgoingCb());
  EXPECT_EQ(g_outgoing_cb_count, 1);
  std::vector<uint8_t> expected_pkt(pkt, pkt + sizeof(pkt));
  EXPECT_EQ(g_outgoing_last_payload, expected_pkt);
}

TEST_F(StpropnciTest, RfEeAction_ValidPayload_IsProcessed) {
  g_outgoing_cb_called = false;
  uint8_t pkt[] = {0x61, 0x09, 0x07, 0x01, 0x11, 0x01, 0x90, 0x02, 0xAA, 0xBB};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_TRUE(WaitForOutgoingCb());
}

TEST_F(StpropnciTest, RfEeDiscoveryReq_ShortPayload_IsRejected) {
  stpropnci_state.last_ee_discovery_req_length = 0;
  uint8_t pkt[] = {0x61, 0x0A, 0x05, 0x02, 0x01, 0x02, 0x03, 0x04};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.last_ee_discovery_req_length, 0);
}

TEST_F(StpropnciTest, RfEeDiscoveryReq_ValidPayload_IsProcessed) {
  stpropnci_state.last_ee_discovery_req_length = 0;
  uint8_t pkt[] = {0x61, 0x0A, 0x06, 0x01, NFC_EE_DISC_OP_ADD, 0x00, 0x02, NCI_DISCOVERY_TYPE_LISTEN_A, ST_NCI_PROTOCOL_MIFARE};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.last_ee_discovery_req_length, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.nb_ee_info, 1);
  EXPECT_EQ(stpropnci_state.ee_info[0].nfcee_id, 0x02);
  EXPECT_EQ(stpropnci_state.ee_info[0].la, NFC_PROTO_T2T_MASK);
}

TEST_F(StpropnciTest, RfEeDiscoveryReq_TooManyEEs_IsRejected) {
  stpropnci_state.nb_ee_info = 5;
  for (int i = 0; i < 5; i++) {
    stpropnci_state.ee_info[i].nfcee_id = i;
  }
  uint8_t pkt[] = {0x61, 0x0A, 0x06, 0x01, NFC_EE_DISC_OP_ADD, 0x00, 0x10, NCI_DISCOVERY_TYPE_LISTEN_A, ST_NCI_PROTOCOL_MIFARE};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.nb_ee_info, 5);
}

TEST_F(StpropnciTest, NfceeModeSetCmd_FromNfcc_IsIgnored) {
  stpropnci_state.waiting_nfcee_id = 0;
  uint8_t pkt[] = {0x22, 0x01, 0x02, 0x86, 0x01};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.waiting_nfcee_id, 0);
}

TEST_F(StpropnciTest, NfceeModeSetCmd_FromStack_IsProcessed) {
  stpropnci_state.waiting_nfcee_id = 0;
  stpropnci_state.wait_nfcee_ntf = false;
  uint8_t pkt[] = {0x22, 0x01, 0x02, 0x86, 0x01};
  stpropnci_process(MSG_DIR_FROM_STACK, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.waiting_nfcee_id, 0x86);
  EXPECT_TRUE(stpropnci_state.wait_nfcee_ntf);
}

TEST_F(StpropnciTest, NfceeModeSetCmd_ShortPayload_IsRejected) {
  stpropnci_state.waiting_nfcee_id = 0;
  stpropnci_state.wait_nfcee_ntf = false;
  uint8_t pkt[] = {0x22, 0x01, 0x00};
  stpropnci_process(MSG_DIR_FROM_STACK, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.waiting_nfcee_id, 0);
  EXPECT_FALSE(stpropnci_state.wait_nfcee_ntf);

  uint8_t pkt2[] = {0x22, 0x01, 0x01, 0x86};
  stpropnci_process(MSG_DIR_FROM_STACK, pkt2, sizeof(pkt2));
  EXPECT_EQ(stpropnci_state.waiting_nfcee_id, 0);
  EXPECT_FALSE(stpropnci_state.wait_nfcee_ntf);
}

TEST_F(StpropnciTest, NfceeModeSetNtf_ShortPayload_IsRejected) {
  stpropnci_state.nb_active_nfcees = 0;
  stpropnci_state.wait_nfcee_ntf = true;
  stpropnci_state.waiting_nfcee_id = 0x80;
  uint8_t pkt[] = {0x62, 0x01, 0x00};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.nb_active_nfcees, 0);
  EXPECT_TRUE(stpropnci_state.wait_nfcee_ntf);
}

TEST_F(StpropnciTest, NfceeModeSetNtf_TooManyActiveNfcees_IsRejected) {
  stpropnci_state.nb_active_nfcees = 5;
  for (int i = 0; i < 5; i++) {
    stpropnci_state.active_nfcee_ids[i] = i;
  }
  stpropnci_state.wait_nfcee_ntf = true;
  stpropnci_state.waiting_nfcee_id = 0x80;
  uint8_t pkt[] = {0x62, 0x01, 0x01, 0x00};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_EQ(stpropnci_state.nb_active_nfcees, 5);
  for (int i = 0; i < 5; i++) {
    EXPECT_NE(stpropnci_state.active_nfcee_ids[i], 0x80);
  }
}

TEST_F(StpropnciTest, RfIntfActivated_CustPollShortPayload_IsRejected) {
  stpropnci_state.is_rf_intf_cust_tx = false;
  g_outgoing_cb_called = false;
  uint8_t pkt[] = {0x61, 0x05, 0x06, 0x01, 0x01, 0x01, 0x78, 0xFF, 0x01, 0x02};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_TRUE(WaitForOutgoingCb());
  EXPECT_FALSE(stpropnci_state.is_rf_intf_cust_tx);
  EXPECT_EQ(g_outgoing_cb_count, 1);
  std::vector<uint8_t> expected_pkt(pkt, pkt + sizeof(pkt));
  EXPECT_EQ(g_outgoing_last_payload, expected_pkt);
}

TEST_F(StpropnciTest, RfIntfActivated_CustPollValidPayload_IsProcessed) {
  stpropnci_state.is_rf_intf_cust_tx = false;
  g_outgoing_cb_called = false;
  uint8_t pkt[] = {0x61, 0x05, 0x0A, 0x01, 0x01, 0x01, 0x78, 0xFF, 0x01, 0x02, 0x00, 0x00, 0x00};
  stpropnci_process(MSG_DIR_FROM_NFCC, pkt, sizeof(pkt));
  EXPECT_TRUE(WaitForOutgoingCb());
  EXPECT_TRUE(stpropnci_state.is_rf_intf_cust_tx);
}
