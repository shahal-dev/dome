// Site settings for the dome controller.  Edit before building.
#pragma once
// MAC address of the wall controller (A1): printed on its serial port at start-up
static const uint8_t WALL_MAC[6] = {0x24, 0x6F, 0x28, 0x00, 0x00, 0x01};
#define ESPNOW_CHANNEL 1                        // the wall controller's Wi-Fi channel
#define SHUNT_OHMS 0.002                        // R_SH on E-04
#define IS_OHMS 1000.0                          // IS load resistor on DB-1
