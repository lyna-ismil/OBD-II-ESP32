#include <Arduino.h>
#include <ArduinoJson.h>
#include <string.h>
#include "config.h"
#include "shared_data.h"

void telemetry_task(void* pvParameters) {
    Serial.println("[TEL] Started");

    OBD_Msg_t  obd_msg;
    GPS_Data_t gps;
    NFC_Data_t nfc;

    // Legacy aggregator for live dashboard values
    OBD_Data_t legacy; memset(&legacy, 0, sizeof(legacy));

    while(true) {
        bool has_data = false;
        bool has_dtc  = false;
        bool has_info = false;
        char vin[18]  = "";

        // ── Drain live queue ──
        while(xQueueReceive(obd_live_q, &obd_msg, pdMS_TO_TICKS(10)) == pdTRUE) {
            if(obd_msg.type == OBD_TYPE_LIVE && obd_msg.data.pid.valid) {
                has_data = true;
                uint8_t p = obd_msg.data.pid.pid;
                float v   = obd_msg.data.pid.value;
                if(p == PID_RPM)          legacy.rpm = v;
                if(p == PID_SPEED)        legacy.speed = v;
                if(p == PID_COOLANT_TEMP) legacy.coolant_temp = v;
                if(p == PID_INTAKE_TEMP)  legacy.intake_temp = v;
                if(p == PID_THROTTLE)     legacy.throttle_pos = v;
                if(p == PID_ENGINE_LOAD)  legacy.engine_load = v;
                if(p == PID_INTAKE_PRESS) legacy.intake_press = v;
                if(p == PID_VOLTAGE)      legacy.voltage = v;
                if(p == PID_RPM)          legacy.engine_on = (v > 100);
                legacy.timestamp = obd_msg.timestamp;
            }
        }

        // ── Drain DTC queue ──
        JsonArray dtc_arr = JsonDocument().to<JsonArray>(); // temp placeholder
        JsonDocument dtc_doc;
        while(xQueueReceive(obd_dtc_q, &obd_msg, pdMS_TO_TICKS(10)) == pdTRUE) {
            if(obd_msg.type == OBD_TYPE_DTC) {
                has_data = true; has_dtc = true;
                dtc_arr = dtc_doc["dtcs"].to<JsonArray>();
                for(int i=0; i<<obd_msg.data.dtc.count; i++) dtc_arr.add(obd_msg.data.dtc.codes[i]);
                dtc_doc["count"] = obd_msg.data.dtc.count;
            }
        }

        // ── Drain info queue (VIN, freeze frame, cmd status) ──
        while(xQueueReceive(obd_info_q, &obd_msg, pdMS_TO_TICKS(10)) == pdTRUE) {
            has_data = true; has_info = true;
            if(obd_msg.type == OBD_TYPE_VIN) {
                strncpy(vin, obd_msg.data.vin.vin, 17); vin[17] = '\0';
            }
            else if(obd_msg.type == OBD_TYPE_CMD_STATUS) {
                // Emit command ACK immediately
                JsonDocument c; char b[256];
                c["device_id"] = DEVICE_ID; c["ts"] = millis();
                c["type"] = "cmd_status";
                c["cmd_mode"] = obd_msg.data.cmd.mode;
                c["status"]   = obd_msg.data.cmd.status;
                c["message"]  = obd_msg.data.cmd.message;
                serializeJson(c, b, sizeof(b)); Serial.println(b);
            }
            else if(obd_msg.type == OBD_TYPE_FREEZE) {
                JsonDocument f; char b[128];
                f["device_id"] = DEVICE_ID; f["ts"] = millis();
                f["type"] = "freeze_frame";
                f["pid"]  = obd_msg.data.pid.pid;
                f["value"]= obd_msg.data.pid.value;
                serializeJson(f, b, sizeof(b)); Serial.println(b);
            }
        }

        // ── GPS & NFC ──
        if(xQueueReceive(gps_q, &gps, pdMS_TO_TICKS(50)) == pdTRUE) has_data = true;
        if(xQueueReceive(nfc_q, &nfc, pdMS_TO_TICKS(10)) == pdTRUE) has_data = true;

        // ── Build & emit main JSON ──
        if(has_data) {
            JsonDocument doc; char buf[512];
            doc["device_id"] = DEVICE_ID; doc["ts"] = millis();

            JsonObject o = doc["obd"].to<JsonObject>();
            o["rpm"] = legacy.rpm; o["speed"] = legacy.speed;
            o["coolant_temp"] = legacy.coolant_temp;
            o["intake_temp"]  = legacy.intake_temp;
            o["throttle"]     = legacy.throttle_pos;
            o["engine_load"]  = legacy.engine_load;
            o["intake_press"] = legacy.intake_press;
            o["voltage"]      = legacy.voltage;
            o["engine_on"]    = legacy.engine_on;

            if(gps.valid) {
                doc["lat"] = gps.lat; doc["lng"] = gps.lng;
                doc["gps_speed"] = gps.speed_gps;
            }
            if(has_dtc && dtc_doc["count"] > 0) {
                doc["dtcs"] = dtc_doc["dtcs"];
                doc["dtc_count"] = dtc_doc["count"];
            }
            if(strlen(vin) > 0) doc["vin"] = vin;
            if(nfc.valid) doc["nfc_uid"] = nfc.uid;

            serializeJson(doc, buf, sizeof(buf));
            Serial.println(buf);
        }

        vTaskDelay(pdMS_TO_TICKS(200));
    }
}