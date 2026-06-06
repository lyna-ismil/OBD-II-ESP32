#pragma once
#include <Arduino.h>

// ── Event bits ──
#define GPS_FIX_BIT         (1 << 0)
#define DTC_DETECTED_BIT    (1 << 1)
#define OTA_READY_BIT       (1 << 2)
#define OBD_COMMAND_PENDING (1 << 3)
#define OBD_DISCOVER_DONE   (1 << 4)

// ── Legacy structs (keep for gps/nfc/ota tasks) ──
typedef struct {
    float rpm; float speed; float coolant_temp; float intake_temp;
    float throttle_pos; float engine_load; float intake_press;
    float voltage; bool engine_on; uint32_t timestamp;
} OBD_Data_t;

typedef struct {
    float lat; float lng; float speed_gps; float altitude;
    bool valid; uint32_t timestamp;
} GPS_Data_t;

typedef struct {
    char uid[16]; bool valid; uint32_t timestamp;
} NFC_Data_t;

typedef struct {
    char codes[10][8]; uint8_t count; uint32_t timestamp;
} DTC_Data_t;

// ── New OBD-II tagged message system ──
#define MAX_DTCS      16
#define DTC_CODE_LEN  6
#define MAX_VIN_LEN   18

typedef enum {
    OBD_TYPE_LIVE = 0,
    OBD_TYPE_FREEZE,
    OBD_TYPE_DTC,
    OBD_TYPE_TEST,
    OBD_TYPE_VIN,
    OBD_TYPE_CMD_STATUS
} obd_data_type_t;

typedef struct {
    float value; uint8_t pid; uint8_t mode; bool valid;
} pid_value_t;

typedef struct {
    char codes[MAX_DTCS][DTC_CODE_LEN]; uint8_t count;
} dtc_payload_t;

typedef struct {
    uint8_t obdmid; uint8_t tid; uint16_t value;
    uint16_t min; uint16_t max; uint8_t status;
} test_result_t;

typedef struct {
    char vin[MAX_VIN_LEN]; uint8_t pid;
} vin_payload_t;

typedef struct {
    uint8_t mode; uint8_t status; // 0=OK, 1=REJECTED, 2=FAILED
    char message[32];
} cmd_status_t;

typedef struct {
    obd_data_type_t type; uint32_t timestamp;
    union {
        pid_value_t   pid;
        dtc_payload_t dtc;
        test_result_t test;
        vin_payload_t vin;
        cmd_status_t  cmd;
    } data;
} OBD_Msg_t;

// ── Command from Pi 5 → ESP32 ──
typedef struct {
    uint8_t  mode;      // 0x04 or 0x08
    uint8_t  pid;       // test ID for mode 08
    uint8_t  param;
    uint32_t auth_token;
} OBD_Cmd_t;

// ── Extern handles ──
extern QueueHandle_t telemetry_q;
extern QueueHandle_t gps_q;
extern QueueHandle_t nfc_q;
extern QueueHandle_t dtc_q;
extern QueueHandle_t obd_live_q;
extern QueueHandle_t obd_dtc_q;
extern QueueHandle_t obd_info_q;
extern QueueHandle_t obd_cmd_q;
extern SemaphoreHandle_t spi_mutex;
extern SemaphoreHandle_t nfc_isr_sem;
extern SemaphoreHandle_t can_bus_mutex;
extern SemaphoreHandle_t poller_pause_sem;
extern EventGroupHandle_t sys_events;