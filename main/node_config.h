#pragma once
// Runtime node configuration. ONE firmware image runs on every board and in either role; the role (MPU Sender /
// Arm Receiver) and the board model (YD-ESP32-S3 DevKitC / ESP32-S3-Zero) are stored in NVS and changed from the
// web / phone app with the "node_role" and "node_board" commands. A change reboots the board.

#include <stdbool.h>
#include "driver/gpio.h"

typedef enum { NODE_ROLE_RECEIVER = 0, NODE_ROLE_SENDER = 1 } node_role_t;
typedef enum { NODE_BOARD_YD = 0, NODE_BOARD_ZERO = 1, NODE_BOARD_COUNT } node_board_t;

typedef struct {
    const char *id;          // "yd" / "zero" (used by the app)
    const char *name;        // human readable
    int servo_pin[4];        // default servo pins: claw, arm, shoulder, scissor lift
    int i2c_sda;             // MPU-6050
    int i2c_scl;
    int led_pin;             // on-board RGB LED data pin
} node_board_profile_t;

void         node_config_init(void);          // call once, after nvs_flash_init()
node_role_t  node_role(void);
node_board_t node_board(void);
const node_board_profile_t *node_board_profile(void);

bool node_set_role(node_role_t role);         // saved to NVS; returns false if the value is not valid
bool node_set_board(node_board_t board);
bool node_parse_role(const char *s, node_role_t *out);     // "sender"/"receiver" (also "mpu"/"arm")
bool node_parse_board(const char *s, node_board_t *out);   // "yd"/"zero" (also "devkitc"/"s3zero")

// Formats "NODE:role=receiver,board=yd,ble=ESP32S3-Arm-Receiver\n" into buf.
int node_format_line(char *buf, int len);

// Legacy-style helpers used all over the code base (they used to be compile-time macros).
#define NODE_IS_SENDER      (node_role() == NODE_ROLE_SENDER)
#define NODE_IS_RECEIVER    (node_role() == NODE_ROLE_RECEIVER)
#define NODE_ROLE_NAME      (NODE_IS_SENDER ? "MPU-Sender" : "Arm-Receiver")
#define BLE_DEVICE_NAME     (NODE_IS_SENDER ? "ESP32S3-MPU-Sender" : "ESP32S3-Arm-Receiver")
