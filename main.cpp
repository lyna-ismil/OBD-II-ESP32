#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/event_groups.h>
#include "config.h"
#include "shared_data.h"

// ── Queues ──
QueueHandle_t telemetry_q;
QueueHandle_t gps_q;
QueueHandle_t nfc_q;
QueueHandle_t dtc_q;
QueueHandle_t obd_live_q;
QueueHandle_t obd_dtc_q;
QueueHandle_t obd_info_q;
QueueHandle_t obd_cmd_q;

// ── Semaphores ──
SemaphoreHandle_t spi_mutex;
SemaphoreHandle_t nfc_isr_sem;
SemaphoreHandle_t can_bus_mutex;
SemaphoreHandle_t poller_pause_sem;

// ── Events ──
EventGroupHandle_t sys_events;

// ── Task prototypes ──
void obd_poller_task  (void* pvParameters);
void obd_command_task (void* pvParameters);
void gps_task         (void* pvParameters);
void nfc_task         (void* pvParameters);
void telemetry_task   (void* pvParameters);
void ota_task         (void* pvParameters);
void watchdog_task    (void* pvParameters);

void setup() {
    Serial.begin(115200);
    Serial.println("\n================================");
    Serial.println("   NexDrive ESP32 — Full OBD-II");
    Serial.println("================================");

    // Queues
    telemetry_q  = xQueueCreate(TELEMETRY_Q_SIZE, sizeof(OBD_Data_t));
    gps_q        = xQueueCreate(GPS_Q_SIZE,     sizeof(GPS_Data_t));
    nfc_q        = xQueueCreate(NFC_Q_SIZE,     sizeof(NFC_Data_t));
    dtc_q        = xQueueCreate(DTC_Q_SIZE,     sizeof(DTC_Data_t));
    obd_live_q   = xQueueCreate(OBD_LIVE_Q_SIZE, sizeof(OBD_Msg_t));
    obd_dtc_q    = xQueueCreate(OBD_DTC_Q_SIZE,  sizeof(OBD_Msg_t));
    obd_info_q   = xQueueCreate(OBD_INFO_Q_SIZE, sizeof(OBD_Msg_t));
    obd_cmd_q    = xQueueCreate(OBD_CMD_Q_SIZE,  sizeof(OBD_Cmd_t));

    // Semaphores
    spi_mutex        = xSemaphoreCreateMutex();
    nfc_isr_sem      = xSemaphoreCreateBinary();
    can_bus_mutex    = xSemaphoreCreateMutex();
    poller_pause_sem = xSemaphoreCreateBinary();

    // Event group
    sys_events = xEventGroupCreate();

    // Core 0 — sensors & OBD (priority 6-7)
    xTaskCreatePinnedToCore(obd_poller_task,  "obd_poller",  8192, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(obd_command_task, "obd_cmd",     4096, NULL, 7, NULL, 0);
    xTaskCreatePinnedToCore(gps_task,         "gps_task",    3072, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(watchdog_task,    "watchdog",    2048, NULL, 2, NULL, 0);

    // Core 1 — connectivity
    xTaskCreatePinnedToCore(nfc_task,       "nfc_task",       4096, NULL, 6, NULL, 1);
    xTaskCreatePinnedToCore(telemetry_task, "telemetry_task", 8192, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(ota_task,       "ota_task",       8192, NULL, 3, NULL, 1);

    Serial.println("✅ All tasks created");
}

void loop() {
    vTaskDelete(NULL);
}