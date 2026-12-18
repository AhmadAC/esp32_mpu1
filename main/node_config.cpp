#include "node_config.h"
#include "nvs.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>
#include <strings.h>

static const char *TAG = "NODE_CFG";
#define NODE_NS "node"

// Default pins per board. Both boards expose GPIO 4/5/6/12 (servos) and GPIO 8/9 (I2C); only the on-board RGB LED pin
// differs (GPIO 38 on the YD board, GPIO 21 on the ESP32-S3-Zero). Edit a row here if your wiring is different;
// pins can also be changed at runtime with the "pins a b c d" command.
static const node_board_profile_t PROFILES[NODE_BOARD_COUNT] = {
    { "yd",   "YD-ESP32-S3 DevKitC", { 4, 5, 6, 12 }, 8, 9, 38 },
    { "zero", "ESP32-S3-Zero",       { 4, 5, 6, 12 }, 8, 9, 21 },
};

static node_role_t s_role = NODE_ROLE_RECEIVER;
static node_board_t s_board = NODE_BOARD_YD;

void node_config_init(void) {
    nvs_handle_t h;
    if (nvs_open(NODE_NS, NVS_READONLY, &h) == ESP_OK) {
        uint8_t v;
        if (nvs_get_u8(h, "role", &v) == ESP_OK && v <= NODE_ROLE_SENDER) s_role = (node_role_t)v;
        if (nvs_get_u8(h, "board", &v) == ESP_OK && v < NODE_BOARD_COUNT) s_board = (node_board_t)v;
        nvs_close(h);
    }
    ESP_LOGI(TAG, "role=%s board=%s", s_role == NODE_ROLE_SENDER ? "sender" : "receiver", PROFILES[s_board].name);
}

node_role_t node_role(void) { return s_role; }
node_board_t node_board(void) { return s_board; }
const node_board_profile_t *node_board_profile(void) { return &PROFILES[s_board]; }

static bool save_u8(const char *key, uint8_t v) {
    nvs_handle_t h;
    if (nvs_open(NODE_NS, NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = (nvs_set_u8(h, key, v) == ESP_OK) && (nvs_commit(h) == ESP_OK);
    nvs_close(h);
    return ok;
}

bool node_set_role(node_role_t role) {
    if (role != NODE_ROLE_RECEIVER && role != NODE_ROLE_SENDER) return false;
    if (!save_u8("role", (uint8_t)role)) return false;
    s_role = role;
    return true;
}

bool node_set_board(node_board_t board) {
    if ((int)board < 0 || board >= NODE_BOARD_COUNT) return false;
    if (!save_u8("board", (uint8_t)board)) return false;
    s_board = board;
    return true;
}

bool node_parse_role(const char *s, node_role_t *out) {
    if (!s || !out) return false;
    if (!strcasecmp(s, "sender") || !strcasecmp(s, "mpu") || !strcasecmp(s, "tx")) { *out = NODE_ROLE_SENDER; return true; }
    if (!strcasecmp(s, "receiver") || !strcasecmp(s, "arm") || !strcasecmp(s, "rx")) { *out = NODE_ROLE_RECEIVER; return true; }
    return false;
}

bool node_parse_board(const char *s, node_board_t *out) {
    if (!s || !out) return false;
    if (!strcasecmp(s, "yd") || !strcasecmp(s, "devkitc") || !strcasecmp(s, "yd-esp32-s3")) { *out = NODE_BOARD_YD; return true; }
    if (!strcasecmp(s, "zero") || !strcasecmp(s, "s3zero") || !strcasecmp(s, "esp32-s3-zero")) { *out = NODE_BOARD_ZERO; return true; }
    return false;
}

int node_format_line(char *buf, int len) {
    return snprintf(buf, len, "NODE:role=%s,board=%s,ble=%s\n",
                    s_role == NODE_ROLE_SENDER ? "sender" : "receiver", PROFILES[s_board].id, BLE_DEVICE_NAME);
}
