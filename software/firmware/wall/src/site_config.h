// Site settings for the wall controller.  Edit before building.  (Do not commit real Wi-Fi passwords.)
#pragma once
#define WIFI_SSID      "CASSA-OBS"
#define WIFI_PASS      "change-me"
#define HOSTNAME       "iubcore-dome"          // http://iubcore-dome.local
// MAC address of the dome controller (A2): printed on its serial port at start-up
static const uint8_t DOME_MAC[6] = {0x24, 0x6F, 0x28, 0x00, 0x00, 0x02};
#define ESPNOW_CHANNEL 1                        // must match the access point's channel
