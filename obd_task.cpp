#include <Arduino.h>
#include <driver/twai.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>
#include <string.h>
#include "config.h"
#include "shared_data.h"

// ═══════════════════════════════════════════
//  LOW-LEVEL TWAI & ISO-TP
// ═══════════════════════════════════════════

static bool twai_init() {
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    twai_timing_config_t  t = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if(twai_driver_install(&g, &t, &f) != ESP_OK) return false;
    if(twai_start() != ESP_OK) { twai_driver_uninstall(); return false; }
    return true;
}

static void twai_deinit() {
    twai_stop();
    twai_driver_uninstall();
}

// ── ISO-TP reassembly (static context — protected by can_bus_mutex) ──
#define ISOTP_BUF_SIZE 64
static struct {
    uint8_t  buf[ISOTP_BUF_SIZE];
    uint16_t len, received;
    uint8_t  next_seq;
    bool     active;
} iso_ctx;

static bool isotp_send_fc(uint32_t ecu_rx_id) {
    twai_message_t m;
    m.identifier = ecu_rx_id;      // ECU's receive address (reply_id - 8)
    m.extd = 0; m.data_length_code = 8;
    m.data[0] = 0x30;              // FC Continue
    m.data[1] = 0x00;              // Block size: all frames
    m.data[2] = 0x00;              // STmin: 0 ms
    for(int i=3;i<<8;i++) m.data[i]=0x55;
    return twai_transmit(&m, pdMS_TO_TICKS(100)) == ESP_OK;
}

// Returns payload length (>0), -1 timeout, -2 sequence error
static int isotp_receive(uint32_t reply_id, uint8_t* out, uint16_t out_size, uint32_t to_ms) {
    uint32_t t0 = millis();
    iso_ctx.active = false;
    memset(&iso_ctx, 0, sizeof(iso_ctx));

    while(millis() - t0 < to_ms) {
        twai_message_t m;
        if(twai_receive(&m, pdMS_TO_TICKS(50)) != ESP_OK) continue;
        if(m.identifier != reply_id) continue;

        uint8_t pci = m.data[0];
        uint8_t type = pci >> 4;

        if(type == 0) { // Single Frame
            uint8_t len = pci & 0x0F;
            if(len > out_size) len = out_size;
            memcpy(out, &m.data[1], len);
            return len;
        }
        else if(type == 1) { // First Frame
            uint16_t len = ((pci & 0x0F) << 8) | m.data[1];
            if(len > ISOTP_BUF_SIZE) len = ISOTP_BUF_SIZE;
            iso_ctx.len = len;
            iso_ctx.received = (len > 6) ? 6 : len;
            memcpy(iso_ctx.buf, &m.data[2], iso_ctx.received);
            iso_ctx.next_seq = 1; iso_ctx.active = true;
            isotp_send_fc(reply_id - 0x08); // send FC to ECU RX id
            if(iso_ctx.received >= iso_ctx.len) {
                uint16_t r = (iso_ctx.len > out_size) ? out_size : iso_ctx.len;
                memcpy(out, iso_ctx.buf, r); return r;
            }
        }
        else if(type == 2) { // Consecutive Frame
            if(!iso_ctx.active) continue;
            if((pci & 0x0F) != iso_ctx.next_seq) { iso_ctx.active = false; return -2; }
            iso_ctx.next_seq = (iso_ctx.next_seq + 1) & 0x0F;
            uint16_t rem = iso_ctx.len - iso_ctx.received;
            uint8_t chunk = (rem > 7) ? 7 : rem;
            memcpy(&iso_ctx.buf[iso_ctx.received], &m.data[1], chunk);
            iso_ctx.received += chunk;
            if(iso_ctx.received >= iso_ctx.len) {
                uint16_t r = (iso_ctx.len > out_size) ? out_size : iso_ctx.len;
                memcpy(out, iso_ctx.buf, r); iso_ctx.active = false; return r;
            }
        }
    }
    return -1; // timeout
}

// ── Generic single-frame request/response (mutex-wrapped) ──
static bool obd_request(const uint8_t* req, uint8_t req_len,
                        uint8_t* resp, uint8_t resp_len, uint32_t to_ms) {
    if(xSemaphoreTake(can_bus_mutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;

    twai_message_t tx;
    tx.identifier = OBD_REQUEST_ID; tx.extd = 0; tx.data_length_code = 8;
    tx.data[0] = req_len;
    for(int i=0;i<<7;i++) tx.data[i+1] = (i < req_len) ? req[i] : 0x55;

    if(twai_transmit(&tx, pdMS_TO_TICKS(100)) != ESP_OK) {
        xSemaphoreGive(can_bus_mutex); return false;
    }

    // Multi-frame path (VIN, long DTC lists)
    if(resp_len > 8) {
        int rx = isotp_receive(OBD_REPLY_ID, resp, resp_len, to_ms);
        xSemaphoreGive(can_bus_mutex);
        return (rx > 0);
    }

    // Single-frame path
    twai_message_t rx;
    uint32_t dl = millis() + to_ms;
    bool ok = false;
    while(millis() < dl) {
        if(twai_receive(&rx, pdMS_TO_TICKS(50)) == ESP_OK && rx.identifier == OBD_REPLY_ID) {
            memcpy(resp, rx.data, 8); ok = true; break;
        }
    }
    xSemaphoreGive(can_bus_mutex);
    return ok;
}

// ═══════════════════════════════════════════
//  PID DISCOVERY
// ═══════════════════════════════════════════

static uint32_t pid_supp_01[8]; // bitmasks for 01-20,21-40,…,E1-FF
static uint32_t pid_supp_02[8];
static uint32_t pid_supp_09[4]; // 09 has fewer bitmasks

static bool discover_mode(uint8_t mode, uint32_t* map, uint8_t slots) {
    uint8_t req[2], resp[8];
    for(int i=0;i<<slots;i++) {
        uint8_t pid = i * 0x20;
        req[0] = mode; req[1] = pid;
        if(!obd_request(req, 2, resp, 8, OBD_TIMEOUT_PID_MS)) { map[i]=0; continue; }
        if(resp[1] != (0x40+mode) || resp[2] != pid) { map[i]=0; continue; }
        map[i] = ((uint32_t)resp[3]<<24)|((uint32_t)resp[4]<<16)|
                 ((uint32_t)resp[5]<<8) |(uint32_t)resp[6];
    }
    return true;
}

static bool pid_supported(uint8_t mode, uint8_t pid, const uint32_t* map, uint8_t slots) {
    if(pid==0x00||pid==0x20||pid==0x40||pid==0x60||pid==0x80||pid==0xA0||pid==0xC0||pid==0xE0) return true;
    int idx = pid / 0x20;
    if(idx >= slots) return false;
    int bit = 31 - ((pid - 1) % 0x20);
    return (map[idx] >> bit) & 1;
}

// ═══════════════════════════════════════════
//  DECODERS
// ═══════════════════════════════════════════

static float decode_pid(uint8_t pid, uint8_t A, uint8_t B, uint8_t C, uint8_t D) {
    switch(pid) {
        case 0x0C: return ((A*256.0f)+B)/4.0f;               // RPM
        case 0x0D: return A;                                  // Speed
        case 0x05: case 0x0F: return A-40.0f;                 // Temps
        case 0x11: case 0x04: case 0x2F: return A*100.0f/255.0f; // % items
        case 0x0B: return A;                                  // kPa
        case 0x42: return ((A*256.0f)+B)*0.001f;              // Voltage
        case 0x10: return ((A*256.0f)+B)/100.0f;              // MAF
        default:   return A;
    }
}

static void decode_dtc(uint8_t b1, uint8_t b2, char* out) {
    const char* pfx[] = {"P0","P1","P2","P3","C0","C1","C2","C3",
                         "B0","B1","B2","B3","U0","U1","U2","U3"};
    snprintf(out, 6, "%s%X%X%X", pfx[(b1>>4)&0xF], b1&0xF, (b2>>4)&0xF, b2&0xF);
}

// ═══════════════════════════════════════════
//  MODE READERS
// ═══════════════════════════════════════════

static bool read_pid_mode(uint8_t mode, uint8_t pid, float* out) {
    uint8_t req[2] = {mode, pid}, resp[8];
    if(!obd_request(req, 2, resp, 8, OBD_TIMEOUT_PID_MS)) return false;
    if(resp[1] != (0x40+mode) || resp[2] != pid) return false;
    *out = decode_pid(pid, resp[3], resp[4], resp[5], resp[6]);
    return true;
}

static bool read_dtcs(uint8_t mode, OBD_Msg_t* msg) {
    uint8_t req[1] = {mode};
    uint8_t buf[32]; int rx;
    msg->type = OBD_TYPE_DTC; msg->data.dtc.count = 0; msg->timestamp = millis();

    if(xSemaphoreTake(can_bus_mutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    twai_message_t tx; tx.identifier=OBD_REQUEST_ID; tx.extd=0; tx.data_length_code=8;
    tx.data[0]=0x01; tx.data[1]=mode; for(int i=2;i<<8;i++) tx.data[i]=0x55;
    if(twai_transmit(&tx, pdMS_TO_TICKS(100)) != ESP_OK) { xSemaphoreGive(can_bus_mutex); return false; }
    rx = isotp_receive(OBD_REPLY_ID, buf, sizeof(buf), OBD_TIMEOUT_DTC_MS);
    xSemaphoreGive(can_bus_mutex);
    if(rx < 0) return false;

    uint8_t svc = 0x40 + mode;
    int off = (buf[0]==svc) ? 1 : 0;
    uint8_t n = buf[off];
    if(n > MAX_DTCS) n = MAX_DTCS;
    for(int i=0;i<n;i++) {
        uint8_t b1 = buf[off+1+i*2], b2 = buf[off+1+i*2+1];
        if(b1==0 && b2==0) continue;
        decode_dtc(b1, b2, msg->data.dtc.codes[msg->data.dtc.count]);
        msg->data.dtc.count++;
    }
    return true;
}

static bool read_vin(OBD_Msg_t* msg) {
    uint8_t req[2] = {0x09, 0x02}, resp[32];
    int rx;
    if(xSemaphoreTake(can_bus_mutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;
    twai_message_t tx; tx.identifier=OBD_REQUEST_ID; tx.extd=0; tx.data_length_code=8;
    tx.data[0]=0x02; tx.data[1]=0x09; tx.data[2]=0x02; for(int i=3;i<<8;i++) tx.data[i]=0x55;
    if(twai_transmit(&tx, pdMS_TO_TICKS(100)) != ESP_OK) { xSemaphoreGive(can_bus_mutex); return false; }
    rx = isotp_receive(OBD_REPLY_ID, resp, sizeof(resp), OBD_TIMEOUT_VIN_MS);
    xSemaphoreGive(can_bus_mutex);
    if(rx < 0 || resp[0]!=0x49 || resp[1]!=0x02) return false;

    msg->type = OBD_TYPE_VIN; msg->data.vin.pid = 0x02; msg->timestamp = millis();
    int vl = rx-2; if(vl > 17) vl = 17;
    memcpy(msg->data.vin.vin, &resp[2], vl); msg->data.vin.vin[vl] = '\0';
    return true;
}

static bool read_freeze_frame(uint8_t pid, float* out) {
    uint8_t req[3] = {0x02, pid, 0x00}, resp[8]; // frame 0
    if(!obd_request(req, 3, resp, 8, OBD_TIMEOUT_PID_MS)) return false;
    if(resp[1] != 0x42 || resp[2] != pid) return false;
    *out = decode_pid(pid, resp[3], resp[4], resp[5], resp[6]);
    return true;
}

// ═══════════════════════════════════════════
//  WRITE / COMMAND MODES
// ═══════════════════════════════════════════

static bool obd_clear_dtcs() {
    uint8_t req[1] = {0x04}, resp[8];
    return obd_request(req, 1, resp, 8, OBD_TIMEOUT_CMD_MS) && (resp[1]==0x44);
}

static bool obd_control_op(uint8_t tid, uint8_t param) {
    uint8_t req[3] = {0x08, tid, param}, resp[8];
    return obd_request(req, 3, resp, 8, OBD_TIMEOUT_CMD_MS) && (resp[1]==0x48);
}

// ═══════════════════════════════════════════
//  GLOBALS SHARED WITH COMMAND TASK
// ═══════════════════════════════════════════

static volatile bool g_engine_on = false;
static volatile float g_last_rpm = 0;

// ═══════════════════════════════════════════
//  POLLER TASK  (Core 0, Priority 6)
// ═══════════════════════════════════════════

void obd_poller_task(void* pvParameters) {
    Serial.println("[OBD-POLLER] Started");
    enum State { BOOT, DISCOVER, RUN, BUS_OFF };
    State state = BOOT;
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t tick = 0;

    while(true) {
        switch(state) {
            case BOOT: {
                if(twai_init()) { Serial.println("[OBD-POLLER] TWAI up"); state = DISCOVER; }
                else { Serial.println("[OBD-POLLER] TWAI fail, retry 2s"); vTaskDelay(pdMS_TO_TICKS(2000)); }
                break;
            }
            case DISCOVER: {
                Serial.println("[OBD-POLLER] Scanning ECU...");
                discover_mode(0x01, pid_supp_01, 8);
                discover_mode(0x02, pid_supp_02, 8);
                discover_mode(0x09, pid_supp_09, 4);
                if(pid_supp_01[0] == 0) { Serial.println("[OBD-POLLER] No ECU"); vTaskDelay(pdMS_TO_TICKS(1000)); break; }
                Serial.println("[OBD-POLLER] Discovery done");
                xEventGroupSetBits(sys_events, OBD_DISCOVER_DONE);
                state = RUN; last_wake = xTaskGetTickCount();
                break;
            }
            case RUN: {
                // Yield to command task if a command is pending
                if(xEventGroupGetBits(sys_events) & OBD_COMMAND_PENDING) {
                    xSemaphoreGive(poller_pause_sem);
                    while(xEventGroupGetBits(sys_events) & OBD_COMMAND_PENDING) vTaskDelay(pdMS_TO_TICKS(50));
                    break;
                }

                OBD_Msg_t msg; float val;

                // ── Mode 01 : Live Data (fast) ──
                auto send_pid = [&](uint8_t pid){
                    if(!pid_supported(0x01, pid, pid_supp_01, 8)) return;
                    if(read_pid_mode(0x01, pid, &val)) {
                        msg.type = OBD_TYPE_LIVE; msg.timestamp = millis();
                        msg.data.pid = {val, pid, 0x01, true};
                        xQueueSend(obd_live_q, &msg, 0);
                        if(pid == PID_RPM) { g_last_rpm = val; g_engine_on = (val > 100); }
                    }
                };
                send_pid(PID_RPM); send_pid(PID_SPEED); send_pid(PID_COOLANT_TEMP);

                // Rotate secondary PIDs
                const uint8_t extra[] = {PID_INTAKE_TEMP, PID_THROTTLE, PID_ENGINE_LOAD, PID_INTAKE_PRESS, PID_VOLTAGE};
                send_pid(extra[tick % (sizeof(extra)/sizeof(extra[0]))]);

                // ── Slow cycle (every 5 s) ──
                if(tick % OBD_SLOW_DIVIDER == 0) {
                    // Mode 03 : Stored DTCs
                    if(read_dtcs(0x03, &msg)) {
                        if(msg.data.dtc.count > 0) {
                            xQueueSend(obd_dtc_q, &msg, 0);
                            xEventGroupSetBits(sys_events, DTC_DETECTED_BIT);
                            // Bonus: grab freeze frame for RPM
                            if(read_freeze_frame(PID_RPM, &val)) {
                                msg.type = OBD_TYPE_FREEZE; msg.timestamp = millis();
                                msg.data.pid = {val, PID_RPM, 0x02, true};
                                xQueueSend(obd_info_q, &msg, 0);
                            }
                        }
                    }
                    // Mode 07 : Pending DTCs
                    if(read_dtcs(0x07, &msg) && msg.data.dtc.count > 0)
                        xQueueSend(obd_dtc_q, &msg, 0);

                    // Mode 05 / 06 : Test results (framework — expand per vehicle)
                    // read_test_result(0x05, 0x01, &msg);
                    // read_test_result(0x06, 0x01, &msg);
                }

                // ── Info cycle (every 30 s) ──
                if(tick % INFO_CHECK_INTERVAL == 0) {
                    if(read_vin(&msg)) xQueueSend(obd_info_q, &msg, 0);
                    if(read_dtcs(0x0A, &msg) && msg.data.dtc.count > 0)
                        xQueueSend(obd_dtc_q, &msg, 0);
                }

                tick++;

                // Bus-off check
                twai_status_info_t st; twai_get_status_info(&st);
                if(st.state == TWAI_STATE_BUS_OFF) {
                    Serial.println("[OBD-POLLER] BUS-OFF!");
                    twai_deinit(); state = BUS_OFF;
                } else {
                    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(OBD_FAST_TICK_MS));
                }
                break;
            }
            case BUS_OFF: {
                Serial.println("[OBD-POLLER] Recovering...");
                vTaskDelay(pdMS_TO_TICKS(2000));
                state = BOOT;
                break;
            }
        }
    }
}

// ═══════════════════════════════════════════
//  COMMAND TASK  (Core 0, Priority 7)
// ═══════════════════════════════════════════

void obd_command_task(void* pvParameters) {
    Serial.println("[OBD-CMD] Started");
    OBD_Cmd_t cmd; OBD_Msg_t status;

    while(true) {
        if(xQueueReceive(obd_cmd_q, &cmd, portMAX_DELAY) == pdTRUE) {
            Serial.printf("[OBD-CMD] Mode 0x%02X PID 0x%02X\n", cmd.mode, cmd.pid);

            // Auth
            if(cmd.auth_token != CMD_AUTH_TOKEN) {
                status.type = OBD_TYPE_CMD_STATUS;
                status.data.cmd = {cmd.mode, 1, "AUTH_FAIL"};
                xQueueSend(obd_info_q, &status, 0);
                continue;
            }

            // Safety gate for Mode 04
            if(cmd.mode == 0x04 && (g_engine_on || g_last_rpm > 0)) {
                status.type = OBD_TYPE_CMD_STATUS;
                status.data.cmd = {0x04, 1, "ENGINE_RUNNING"};
                xQueueSend(obd_info_q, &status, 0);
                continue;
            }

            // Pause poller
            xEventGroupSetBits(sys_events, OBD_COMMAND_PENDING);
            if(xSemaphoreTake(poller_pause_sem, pdMS_TO_TICKS(1000)) == pdTRUE) {
                bool ok = false;
                if(cmd.mode == 0x04) {
                    Serial.println("[OBD-CMD] Clearing DTCs...");
                    ok = obd_clear_dtcs();
                    // Verify
                    if(ok) { OBD_Msg_t v; read_dtcs(0x03, &v); read_dtcs(0x0A, &v); }
                } else if(cmd.mode == 0x08) {
                    ok = obd_control_op(cmd.pid, cmd.param);
                }
                status.type = OBD_TYPE_CMD_STATUS;
                status.data.cmd = {cmd.mode, ok ? 0U : 2U, ok ? "OK" : "FAILED"};
                xQueueSend(obd_info_q, &status, 0);
                xEventGroupClearBits(sys_events, OBD_COMMAND_PENDING);
            } else {
                Serial.println("[OBD-CMD] Poller pause timeout");
                xEventGroupClearBits(sys_events, OBD_COMMAND_PENDING);
                status.type = OBD_TYPE_CMD_STATUS;
                status.data.cmd = {cmd.mode, 2, "POLLER_TIMEOUT"};
                xQueueSend(obd_info_q, &status, 0);
            }
        }
    }
}