#pragma once

// ── Pins ──
#define CAN_TX_PIN        5
#define CAN_RX_PIN        4
#define GPS_RX_PIN        16
#define GPS_TX_PIN        17
#define GPS_BAUD          9600
#define NFC_SS            21
#define RELAY_PIN         25

// ── CAN IDs ──
#define OBD_REQUEST_ID    0x7DF
#define OBD_REPLY_ID      0x7E8

// ── Identity ──
#define DEVICE_ID         "NEXDRIVE_OBD_001"

// ── Queue depths ──
#define TELEMETRY_Q_SIZE  32   // legacy
#define GPS_Q_SIZE        8
#define NFC_Q_SIZE        4
#define DTC_Q_SIZE        4    // legacy
#define OBD_LIVE_Q_SIZE   16
#define OBD_DTC_Q_SIZE    4
#define OBD_INFO_Q_SIZE   4
#define OBD_CMD_Q_SIZE    2

// ── Polling cadence ──
#define OBD_FAST_TICK_MS      500
#define OBD_SLOW_DIVIDER      10   // 5 s
#define INFO_CHECK_INTERVAL   60   // 30 s

// ── Timeouts ──
#define OBD_TIMEOUT_PID_MS    200
#define OBD_TIMEOUT_DTC_MS    500
#define OBD_TIMEOUT_VIN_MS    1000
#define OBD_TIMEOUT_CMD_MS    1000

// ── Command auth ──
#define CMD_AUTH_TOKEN        0xDEADBEEF

// ── Common PIDs ──
#define PID_RPM           0x0C
#define PID_SPEED         0x0D
#define PID_COOLANT_TEMP  0x05
#define PID_INTAKE_TEMP   0x0F
#define PID_THROTTLE      0x11
#define PID_ENGINE_LOAD   0x04
#define PID_INTAKE_PRESS  0x0B
#define PID_VOLTAGE       0x42
#define PID_MAF_RATE      0x10
#define PID_FUEL_LEVEL    0x2F