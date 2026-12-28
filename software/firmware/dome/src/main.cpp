// IUB CORE dome controller A2 (board DB-1, schematic E-05).  Rides on the dome with the 24 V battery.
// Pin I/O and radio only; every decision is in core/dome_core.cpp (ShutterController).
// Hardware safety that does not depend on this code: limit switches S2/S3 cut R_EN/L_EN at the ends of travel, and
// the dome E-stop S11 (rev C) sits in EN_OUT before the limit switches.
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "dome_core.h"
#include "site_config.h"

using namespace iubcore;

constexpr int P_MOT_IS = 35;   // pin 7
constexpr int P_RPWM = 32;     // pin 8   open
constexpr int P_LPWM = 33;     // pin 9   close
constexpr int P_EN_OUT = 25;   // pin 10  -> S11 -> S2 (open limit) -> R_EN, S3 (closed limit) -> L_EN
constexpr int P_R_EN_RB = 26;  // pin 11  low = open limit (or E-stop) has cut R_EN
constexpr int P_L_EN_RB = 27;  // pin 12  low = closed limit has cut L_EN
constexpr int P_HALL30 = 14;   // pin 13
constexpr int P_HALL60 = 13;   // pin 16
constexpr int P_PB7 = 4;       // pin 26  local CLOSE
constexpr int P_PB6 = 17;      // pin 28  local OPEN
constexpr int P_MAINT = 19;    // pin 31  maintenance switch
constexpr int P_SCL = 22, P_SDA = 23;
constexpr uint8_t AS5600 = 0x36, INA226 = 0x40;
constexpr int PWM_HZ = 20000, PWM_BITS = 10;
constexpr double K_ILIS = 8500.0;

ShutterController ctl;
Preferences prefs;
volatile bool wall_rx = false; WallToDome wall_msg{};

static double now_s() { return esp_timer_get_time() / 1e6; }
void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  if (len == sizeof(WallToDome) && memcmp(mac, WALL_MAC, 6) == 0) { memcpy(&wall_msg, data, sizeof wall_msg); wall_rx = true; }
}
static bool rd16(uint8_t dev, uint8_t reg, uint16_t& v) {
  Wire.beginTransmission(dev); Wire.write(reg); if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)dev, 2) != 2) return false; v = (Wire.read() << 8) | Wire.read(); return true;
}

void setup() {
  pinMode(P_EN_OUT, OUTPUT); digitalWrite(P_EN_OUT, LOW);
  pinMode(P_R_EN_RB, INPUT); pinMode(P_L_EN_RB, INPUT);      // 10k pull-downs on the board (R12, R13)
  for (int p : {P_HALL30, P_HALL60, P_PB7, P_PB6, P_MAINT}) pinMode(p, INPUT_PULLUP);
  ledcSetup(0, PWM_HZ, PWM_BITS); ledcAttachPin(P_RPWM, 0); ledcSetup(1, PWM_HZ, PWM_BITS); ledcAttachPin(P_LPWM, 1);
  analogSetPinAttenuation(P_MOT_IS, ADC_11db);
  Serial.begin(115200); Wire.begin(P_SDA, P_SCL, 400000);
  // INA226: average 16, 1.1 ms conversions, continuous shunt + bus
  Wire.beginTransmission(INA226); Wire.write(0x00); Wire.write(0x45); Wire.write(0x27); Wire.endTransmission();
  prefs.begin("shutter", false);
  if (prefs.isKey("pos")) ctl.restore(prefs.getDouble("pos", 0));
  WiFi.mode(WIFI_STA); esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.printf("IUB CORE dome controller, MAC %s\n", WiFi.macAddress().c_str());
  esp_now_init(); esp_now_register_recv_cb(on_recv);
  esp_now_peer_info_t p = {}; memcpy(p.peer_addr, WALL_MAC, 6); p.channel = ESPNOW_CHANNEL; esp_now_add_peer(&p);
}

void loop() {
  static double next = 0, saved_pos = -1; static ShutterState last_st = ShutterState::Stopped;
  double t = now_s(); if (t < next) return; next = t + 0.01;
  DomeIn in; in.t = t;
  uint16_t raw = 0; in.enc_ok = rd16(AS5600, 0x0C, raw); in.enc_deg = (raw & 0x0FFF) * 360.0 / 4096.0;
  bool en_on = digitalRead(P_EN_OUT) == HIGH;
  in.lim_open = en_on && digitalRead(P_R_EN_RB) == LOW;      // read-back only means something while EN_OUT is high
  in.lim_closed = en_on && digitalRead(P_L_EN_RB) == LOW;
  if (in.lim_open && in.lim_closed) { in.estop = true; in.lim_open = in.lim_closed = false; }   // S11 cuts both: E-stop, not two limits
  in.hall_a = digitalRead(P_HALL30) == LOW; in.hall_b = digitalRead(P_HALL60) == LOW;
  in.maint = digitalRead(P_MAINT) == LOW; in.pb_open = digitalRead(P_PB6) == LOW; in.pb_close = digitalRead(P_PB7) == LOW;
  uint16_t vb = 0, vs = 0;
  if (rd16(INA226, 0x02, vb)) in.vbat = vb * 1.25e-3;
  if (rd16(INA226, 0x01, vs)) in.ibat = (int16_t)vs * 2.5e-6 / SHUNT_OHMS;
  in.charging = in.ibat < -0.5;
  in.imot = analogReadMilliVolts(P_MOT_IS) / 1000.0 / IS_OHMS * K_ILIS;
  if (wall_rx) { noInterrupts(); in.wall = wall_msg; wall_rx = false; interrupts(); in.wall_msg = true; }
  DomeOut o = ctl.update(in);
  // keep EN_OUT high while idle too, so the limit read-back stays valid; the PWM is what moves the motor
  digitalWrite(P_EN_OUT, HIGH);
  int pwm = o.enable ? (int)(fabs(o.duty) * ((1 << PWM_BITS) - 1)) : 0;
  ledcWrite(0, o.duty > 0 ? pwm : 0); ledcWrite(1, o.duty < 0 ? pwm : 0);
  if (o.send) esp_now_send(WALL_MAC, (const uint8_t*)&o.msg, sizeof o.msg);
  // save the position when the shutter stops (flash wear: only on state changes)
  if (ctl.state() != last_st && (ctl.state() != ShutterState::Opening && ctl.state() != ShutterState::Closing) && fabs(ctl.pos() - saved_pos) > 0.2) {
    prefs.putDouble("pos", ctl.pos()); saved_pos = ctl.pos();
  }
  last_st = ctl.state();
}
