#pragma once
#include <cstring>
#include "esp_gap_bt_api.h"
#include "esp_bt_main.h"
#include "esp_mac.h"
#include "esp_log.h"
#if !__has_include("../../../local-config/ViscPairPrivate.h")
#error "Provision the machine's private local-config/ViscPairPrivate.h for both firmware builds"
#endif
#include "../../../local-config/ViscPairPrivate.h"

namespace visc_pair {
// Factory four-universal-address configuration: BT is base + 2. Check the actual
// interface at every boot before enabling the authenticated SPP service.
constexpr uint8_t central[6]={0x8c,0x94,0xdf,0x92,0xf4,0xfa};
constexpr uint8_t instrument[6]={0xb0,0xcb,0xd8,0xe8,0xf0,0x06};
inline bool peer(bool server,const uint8_t* address) {
    return address && !memcmp(address,server?instrument:central,6);
}
inline bool local(bool server) {
    uint8_t address[6];
    if (esp_read_mac(address,ESP_MAC_BT)!=ESP_OK) return false;
    ESP_LOGI("ViscPair","Local Classic BT %02X:%02X:%02X:%02X:%02X:%02X",
             address[0],address[1],address[2],address[3],address[4],address[5]);
    return !memcmp(address,server?central:instrument,6);
}
inline esp_err_t init() {
    esp_bluedroid_config_t cfg=BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    cfg.ssp_en=false; // Both provisioned endpoints use a full-length private legacy PIN.
    return esp_bluedroid_init_with_cfg(&cfg);
}
inline void pin(bool server,esp_bt_gap_cb_param_t* p) {
    esp_bt_pin_code_t code{};
    memcpy(code,viscPairPin,sizeof(code));
    const bool permitted=peer(server,p->pin_req.bda);
    esp_bt_gap_pin_reply(p->pin_req.bda,permitted,permitted?sizeof(code):0,code);
}
}
