// IUB CORE wall controller A1 (board WB-1, schematic E-03 rev C).
// Pin I/O, radio, Wi-Fi and the HTTP / ASCOM Alpaca interface.  All decisions are made in core/dome_core.cpp.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <driver/pcnt.h>
#include "dome_core.h"
#include "site_config.h"

using namespace iubcore;

// ---------------------------------------------------------------- pins (ESP32-WROOM-32E module pin -> GPIO)
constexpr int P_MOT_IS = 35;   // pin 7   summed IS of the three BTS7960 (R10 330 R)
constexpr int P_RPWM = 32;     // pin 8
constexpr int P_LPWM = 33;     // pin 9
constexpr int P_MOT_EN = 25;   // pin 10  R_EN + L_EN of all three drivers (R13 pulls it low at boot)
constexpr int P_ENC_A = 26;    // pin 11  ring encoder, open collector, internal pull-up
constexpr int P_ENC_B = 27;    // pin 12
constexpr int P_HOME = 14;     // pin 13  home sensor, open collector
constexpr int P_K2 = 13;       // pin 16  ULN2003 IN1 -> K2 charge relay
constexpr int P_FAULT = 15;    // pin 23  ULN2003 IN2 -> H3 fault lamp
constexpr int P_IN[8] = {21, 19, 18, 5, 17, 16, 4, 2};   // IN1..IN8 (PC817, active LOW)
// IN1 KEY_LOCAL, IN2 PB1 OPEN, IN3 PB2 CLOSE, IN4 PB3 LEFT, IN5 PB4 RIGHT, IN6 PB5 PARK, IN7 E-STOP OK, IN8 K1_ON
constexpr int P_RG_RX = 22;    // pin 36  RG-15 TX -> ESP RX (3.3 V TTL)
constexpr int P_RG_TX = 23;    // pin 37  ESP TX -> RG-15 RX
constexpr int PWM_HZ = 20000, PWM_BITS = 10;
constexpr double IS_OHMS = 330.0, K_ILIS = 8500.0;    // BTS7960 current-sense ratio

WallController ctl;
WebServer http(80);
WiFiUDP disc;
Preferences prefs;
HardwareSerial rg(2);
volatile bool dome_rx = false; DomeToWall dome_msg{};
int64_t enc_hi = 0; int16_t enc_last = 0;
bool rain = false, rain_ok = false; double rain_seen = -1e9;
String rg_line;
bool alpaca_connected = false; uint32_t stid = 0;

static double now_s() { return esp_timer_get_time() / 1e6; }

// ---------------------------------------------------------------- ring encoder on PCNT unit 0 (x4 quadrature)
void enc_setup() {
  pcnt_config_t a = {}; a.pulse_gpio_num = P_ENC_A; a.ctrl_gpio_num = P_ENC_B; a.channel = PCNT_CHANNEL_0; a.unit = PCNT_UNIT_0;
  a.pos_mode = PCNT_COUNT_DEC; a.neg_mode = PCNT_COUNT_INC; a.lctrl_mode = PCNT_MODE_REVERSE; a.hctrl_mode = PCNT_MODE_KEEP;
  a.counter_h_lim = 30000; a.counter_l_lim = -30000; pcnt_unit_config(&a);
  pcnt_config_t b = a; b.pulse_gpio_num = P_ENC_B; b.ctrl_gpio_num = P_ENC_A; b.channel = PCNT_CHANNEL_1;
  b.pos_mode = PCNT_COUNT_INC; b.neg_mode = PCNT_COUNT_DEC; pcnt_unit_config(&b);
  pcnt_set_filter_value(PCNT_UNIT_0, 200); pcnt_filter_enable(PCNT_UNIT_0);
  gpio_pullup_en((gpio_num_t)P_ENC_A); gpio_pullup_en((gpio_num_t)P_ENC_B);
  pcnt_counter_pause(PCNT_UNIT_0); pcnt_counter_clear(PCNT_UNIT_0); pcnt_counter_resume(PCNT_UNIT_0);
}
int64_t enc_read() {           // called every 10 ms: at 4 deg/s the counter moves ~11 counts per call, far from the limits
  int16_t c = 0; pcnt_get_counter_value(PCNT_UNIT_0, &c);
  int32_t d = (int32_t)c - enc_last; if (d > 30000) d -= 60000; if (d < -30000) d += 60000;
  enc_last = c; if (c > 20000 || c < -20000) { pcnt_counter_clear(PCNT_UNIT_0); enc_last = 0; }
  enc_hi += d; return enc_hi;
}

// ---------------------------------------------------------------- radio
void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  if (len == sizeof(DomeToWall) && memcmp(mac, DOME_MAC, 6) == 0) { memcpy(&dome_msg, data, sizeof dome_msg); dome_rx = true; }
}
void radio_setup() {
  esp_now_init(); esp_now_register_recv_cb(on_recv);
  esp_now_peer_info_t p = {}; memcpy(p.peer_addr, DOME_MAC, 6); p.channel = ESPNOW_CHANNEL; p.encrypt = false; esp_now_add_peer(&p);
}

// ---------------------------------------------------------------- RG-15 rain gauge: polled every 2 s ("R" -> "... RInt 0.00 mmph")
void rain_poll(double t) {
  static double last = 0; if (t - last > 2.0) { last = t; rg.print("R\n"); }
  while (rg.available()) {
    char ch = rg.read();
    if (ch == '\n') {
      int i = rg_line.indexOf("RInt");
      if (i >= 0) { float r = rg_line.substring(i + 4).toFloat(); rain_seen = t; rain = r > 0.0f; rain_ok = true; }
      rg_line = "";
    } else if (rg_line.length() < 120) rg_line += ch;
  }
  if (t - rain_seen > 10.0) rain_ok = false;      // silent sensor counts as rain (core)
}

// ---------------------------------------------------------------- HTTP: status JSON, control screen, ASCOM Alpaca
static const char* SST[] = {"open", "closed", "opening", "closing", "error", "stopped"};
static const char* AZS[] = {"idle", "slewing", "homing", "parking", "jogging", "stopped", "fault", "training", "learning park"};
static const char* KEYS[] = {"OFF", "LOCAL", "REMOTE"};
String status_json() {
  const DomeToWall& d = ctl.dome(); char b[900];
  int st = (int)ctl.shutter();
  snprintf(b, sizeof b,
    "{\"t\":%.1f,\"azimuth\":%.3f,\"az_known\":%s,\"target\":%.2f,\"az_state\":\"%s\",\"slewing\":%s,\"at_home\":%s,\"at_park\":%s,"
    "\"park_az\":%.2f,\"home_az\":%.2f,\"az_speed\":%.2f,\"key\":\"%s\",\"estop\":%s,\"rain\":%s,\"rain_latch\":%s,\"link\":%s,"
    "\"shutter\":\"%s\",\"shutter_code\":%d,\"shutter_pos\":%.2f,\"vbat\":%.2f,\"ibat\":%.2f,\"soc\":%.2f,\"imot\":%.2f,"
    "\"charging\":%s,\"dome_flags\":%u,\"unit_fault\":%s,\"units\":[true,true,true],\"unit_torque\":[0,0,0],\"sim\":false,",
    now_s(), ctl.azimuth(), ctl.azKnown() ? "true" : "false", ctl.target(), AZS[(int)ctl.azState()], ctl.slewing() ? "true" : "false",
    ctl.atHome() ? "true" : "false", ctl.atPark() ? "true" : "false", ctl.cfg.park_az, ctl.cfg.home_az, ctl.azSpeed(),
    KEYS[(int)ctl.keyMode()], ctl.estop() ? "true" : "false", rain ? "true" : "false", ctl.rainLatched() ? "true" : "false",
    ctl.linkOk() ? "true" : "false", SST[st > 5 ? 4 : st], st, ctl.shutterPos(), d.vbat_mv / 1000.0, d.ibat_ma / 1000.0,
    min(1.0, max(0.0, (d.vbat_mv / 1000.0 - 24.0) / 2.8)), d.imot_ma / 1000.0, (d.flags & DF_CHARGING) ? "true" : "false",
    (unsigned)d.flags, ctl.unitFault() ? "true" : "false");
  String s(b);
  { const TrainResult& T = ctl.training(); const ParkLearn& P = ctl.parkLearn(); char x[900];
    snprintf(x, sizeof x, "\"index\":{\"az\":[%.3f,%.3f,%.3f,%.3f],\"len\":[%.3f,%.3f,%.3f,%.3f],\"seen\":[%d,%d,%d,%d],\"last\":%d,\"last_err\":%.3f,"
      "\"last_t\":%.1f,\"lag\":%.3f,\"cpr\":%.1f,\"alarm\":%s,\"hall\":%s},\"training\":{\"running\":%s,\"done\":%s,\"ok\":%s,\"progress\":%.3f,"
      "\"cpr_old\":%.1f,\"cpr\":%.1f,\"lag\":%.3f,\"passes\":%d,\"msg\":\"%s\"},\"park_learn\":{\"running\":%s,\"done\":%s,\"ok\":%s,\"msg\":\"%s\"},",
      ctl.cfg.index_az[0], ctl.cfg.index_az[1], ctl.cfg.index_az[2], ctl.cfg.index_az[3], ctl.cfg.index_len[0], ctl.cfg.index_len[1], ctl.cfg.index_len[2], ctl.cfg.index_len[3],
      ctl.indexSeen(0), ctl.indexSeen(1), ctl.indexSeen(2), ctl.indexSeen(3), ctl.lastIndex(), ctl.lastIndexErr(), ctl.lastIndexT(), ctl.cfg.sensor_lag_deg,
      ctl.cfg.az_counts_per_rev, ctl.driftAlarm() ? "true" : "false", ctl.atHome() ? "true" : "false",
      T.running ? "true" : "false", T.done ? "true" : "false", T.ok ? "true" : "false", T.progress, T.cpr_old, T.cpr, T.lag_deg, T.passes, T.msg,
      P.running ? "true" : "false", P.done ? "true" : "false", P.ok ? "true" : "false", P.msg);
    s += x; }
  s += "\"log\":[";
  int n = 0; const LogLine* L = ctl.log(n);
  for (int i = 0; i < n; ++i) { char l[120]; snprintf(l, sizeof l, "%s{\"t\":%.1f,\"m\":\"%s\"}", i ? "," : "", L[i].t, L[i].text); s += l; }
  return s + "]}";
}
void alpaca_reply(bool hasValue, const String& value, int err = 0, const char* msg = "") {
  uint32_t ctid = http.arg("ClientTransactionID").toInt(); if (!ctid) ctid = http.arg("clienttransactionid").toInt();
  String r = "{\"ClientTransactionID\":" + String(ctid) + ",\"ServerTransactionID\":" + String(++stid) +
             ",\"ErrorNumber\":" + String(err) + ",\"ErrorMessage\":\"" + String(msg) + "\"";
  if (hasValue) r += ",\"Value\":" + value;
  http.send(200, "application/json", r + "}");
}
void alpaca_get(const String& m) {
  auto B = [](bool v) { return String(v ? "true" : "false"); };
  int sc = (int)ctl.shutter(); if (sc > 4) sc = 4;
  if (m == "azimuth") return alpaca_reply(true, String(ctl.azimuth(), 3));
  if (m == "athome") return alpaca_reply(true, B(ctl.atHome()));
  if (m == "atpark") return alpaca_reply(true, B(ctl.atPark()));
  if (m == "shutterstatus") return alpaca_reply(true, String(sc));
  if (m == "slewing") return alpaca_reply(true, B(ctl.slewing() || sc == 2 || sc == 3));
  if (m == "connected") return alpaca_reply(true, B(alpaca_connected));
  if (m == "altitude") return alpaca_reply(true, sc == 0 ? "90" : "0");
  if (m == "slaved") return alpaca_reply(true, "false");
  if (m == "canfindhome" || m == "canpark" || m == "cansetazimuth" || m == "cansetpark" || m == "cansetshutter" || m == "cansyncazimuth") return alpaca_reply(true, "true");
  if (m == "cansetaltitude" || m == "canslave") return alpaca_reply(true, "false");
  if (m == "name") return alpaca_reply(true, "\"IUB CORE dome\"");
  if (m == "description") return alpaca_reply(true, "\"IUB CORE 2.3 m dome (CASSA, IUB)\"");
  if (m == "driverinfo") return alpaca_reply(true, "\"IUB CORE dome firmware\"");
  if (m == "driverversion") return alpaca_reply(true, "\"1.0\"");
  if (m == "interfaceversion") return alpaca_reply(true, "2");
  if (m == "supportedactions") return alpaca_reply(true, "[\"iub:train\",\"iub:learnpark\",\"iub:clearalarm\",\"iub:status\"]");
  alpaca_reply(false, "", 0x400, "not implemented");
}
void alpaca_put(const String& m) {
  if (m == "connected") { alpaca_connected = http.arg("Connected").equalsIgnoreCase("true"); return alpaca_reply(false, ""); }
  if (!alpaca_connected) return alpaca_reply(false, "", 0x407, "not connected");
  const char* why = nullptr; bool ok = true;
  if (m == "abortslew") ok = ctl.abortSlew();
  else if (m == "openshutter") ok = ctl.openShutter(&why);
  else if (m == "closeshutter") ok = ctl.closeShutter(&why);
  else if (m == "findhome") ok = ctl.findHome(&why);
  else if (m == "park") ok = ctl.park(&why);
  else if (m == "setpark") { ok = ctl.setPark(); if (!ok) why = "azimuth unknown"; }
  else if (m == "action") {                       // ASCOM Action: the dome's own operations (training, park learning, full status)
    String a = http.arg("Action"); a.toLowerCase();
    if (a == "iub:train") ok = ctl.startTraining(&why);
    else if (a == "iub:learnpark") ok = ctl.learnPark(&why);
    else if (a == "iub:clearalarm") ctl.clearDriftAlarm();
    else if (a == "iub:status") { String j = status_json(); j.replace("\\", "\\\\"); j.replace("\"", "\\\""); return alpaca_reply(true, "\"" + j + "\""); }
    else return alpaca_reply(false, "", 0x40C, "unknown action");
    return alpaca_reply(true, "\"\"", ok ? 0 : 0x40B, ok ? "" : (why ? why : "refused"));
  }
  else if (m == "slewtoazimuth" || m == "synctoazimuth") {
    if (!http.hasArg("Azimuth")) return alpaca_reply(false, "", 0x401, "Azimuth missing");
    double az = http.arg("Azimuth").toDouble(); if (az < 0 || az >= 360) return alpaca_reply(false, "", 0x401, "Azimuth must be 0 to 360");
    ok = m[0] == 's' && m[1] == 'l' ? ctl.slewToAzimuth(az, &why) : ctl.syncToAzimuth(az, &why);
  } else return alpaca_reply(false, "", 0x400, "not implemented");
  alpaca_reply(false, "", ok ? 0 : 0x40B, ok ? "" : (why ? why : "refused"));
}
void http_setup() {
  http.on("/", HTTP_GET, [] { File f = LittleFS.open("/index.html", "r"); if (!f) { http.send(500, "text/plain", "upload the web screen: pio run -t uploadfs"); return; } http.streamFile(f, "text/html"); f.close(); });
  http.on("/api/status", HTTP_GET, [] { http.send(200, "application/json", status_json()); });
  http.on("/management/apiversions", HTTP_GET, [] { alpaca_reply(true, "[1]"); });
  http.on("/management/v1/description", HTTP_GET, [] { alpaca_reply(true, "{\"ServerName\":\"IUB CORE dome\",\"Manufacturer\":\"CASSA, IUB\",\"ManufacturerVersion\":\"1.0\",\"Location\":\"Dhaka\"}"); });
  http.on("/management/v1/configureddevices", HTTP_GET, [] { alpaca_reply(true, "[{\"DeviceName\":\"IUB CORE dome\",\"DeviceType\":\"Dome\",\"DeviceNumber\":0,\"UniqueID\":\"iub-core-dome-0\"}]"); });
  http.onNotFound([] {
    String u = http.uri(); u.toLowerCase();
    if (u.startsWith("/api/v1/dome/0/")) { String m = u.substring(15); if (http.method() == HTTP_PUT) alpaca_put(m); else alpaca_get(m); return; }
    http.send(404, "application/json", "{\"error\":\"not found\"}");
  });
  http.begin();
}
void discovery_poll() {
  int n = disc.parsePacket(); if (n <= 0) return;
  char b[64] = {0}; disc.read(b, sizeof b - 1);
  if (strncmp(b, "alpacadiscovery1", 16) == 0) { disc.beginPacket(disc.remoteIP(), disc.remotePort()); disc.print("{\"AlpacaPort\":80}"); disc.endPacket(); }
}

// ---------------------------------------------------------------- learned values (training, true north, park) kept in flash
static const char* IK[4] = {"ia0", "ia1", "ia2", "ia3"}; static const char* LK[4] = {"il0", "il1", "il2", "il3"};
double learned_sum() { double x = ctl.cfg.park_az + ctl.cfg.az_counts_per_rev + 7 * ctl.cfg.sensor_lag_deg;
  for (int k = 0; k < 4; ++k) x += (k + 2) * ctl.cfg.index_az[k] + (k + 11) * ctl.cfg.index_len[k]; return x; }
double saved_sum = 0;
void load_learned() {
  Config& c = ctl.cfg; c.park_az = prefs.getDouble("park", c.park_az); c.az_counts_per_rev = prefs.getDouble("cpr", c.az_counts_per_rev);
  c.sensor_lag_deg = prefs.getDouble("lag", c.sensor_lag_deg);
  for (int k = 0; k < 4; ++k) { c.index_az[k] = prefs.getDouble(IK[k], c.index_az[k]); c.index_len[k] = prefs.getDouble(LK[k], c.index_len[k]); }
  c.home_az = c.index_az[0]; saved_sum = learned_sum();
}
void save_learned_if_changed() {     // checked once a second, written only when something was learned (flash wear is negligible)
  if (fabs(learned_sum() - saved_sum) < 1e-6 || ctl.slewing()) return;
  Config& c = ctl.cfg; prefs.putDouble("park", c.park_az); prefs.putDouble("cpr", c.az_counts_per_rev); prefs.putDouble("lag", c.sensor_lag_deg);
  for (int k = 0; k < 4; ++k) { prefs.putDouble(IK[k], c.index_az[k]); prefs.putDouble(LK[k], c.index_len[k]); }
  saved_sum = learned_sum(); Serial.println("learned values saved");
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  pinMode(P_MOT_EN, OUTPUT); digitalWrite(P_MOT_EN, LOW);
  pinMode(P_K2, OUTPUT); digitalWrite(P_K2, LOW); pinMode(P_FAULT, OUTPUT); digitalWrite(P_FAULT, LOW);
  for (int p : P_IN) pinMode(p, INPUT_PULLUP);
  pinMode(P_HOME, INPUT_PULLUP);
  ledcSetup(0, PWM_HZ, PWM_BITS); ledcAttachPin(P_RPWM, 0); ledcSetup(1, PWM_HZ, PWM_BITS); ledcAttachPin(P_LPWM, 1);
  ledcWrite(0, 0); ledcWrite(1, 0);
  analogSetPinAttenuation(P_MOT_IS, ADC_11db);
  Serial.begin(115200); rg.begin(9600, SERIAL_8N1, P_RG_RX, P_RG_TX);
  enc_setup(); LittleFS.begin(true);
  prefs.begin("dome", false); load_learned();
  WiFi.mode(WIFI_STA); WiFi.setHostname(HOSTNAME); WiFi.begin(WIFI_SSID, WIFI_PASS);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
  Serial.printf("IUB CORE wall controller, MAC %s\n", WiFi.macAddress().c_str());
  radio_setup(); http_setup(); disc.begin(32227); MDNS.begin(HOSTNAME);
}

void loop() {
  static double next = 0; double t = now_s();
  http.handleClient(); discovery_poll(); rain_poll(t);
  static double next_save = 0; if (t > next_save) { next_save = t + 1.0; save_learned_if_changed(); }
  if (t < next) return;
  next = t + 0.01;
  WallIn in; in.t = t; in.enc = enc_read(); in.home = digitalRead(P_HOME) == LOW;
  auto on = [](int i) { return digitalRead(P_IN[i]) == LOW; };
  in.key_local = on(0); in.pb_open = on(1); in.pb_close = on(2); in.pb_left = on(3); in.pb_right = on(4); in.pb_park = on(5);
  in.estop_ok = on(6); in.k1_on = on(7);
  in.drive_amps = analogReadMilliVolts(P_MOT_IS) / 1000.0 / IS_OHMS * K_ILIS;
  in.rain = rain; in.rain_ok = rain_ok;
  if (dome_rx) { noInterrupts(); in.dome = dome_msg; dome_rx = false; interrupts(); in.dome_msg = true; }
  WallOut o = ctl.update(in);
  int pwm = (int)(fabs(o.az_duty) * ((1 << PWM_BITS) - 1));
  ledcWrite(0, o.az_duty > 0 ? pwm : 0); ledcWrite(1, o.az_duty < 0 ? pwm : 0);
  digitalWrite(P_MOT_EN, o.drive_enable ? HIGH : LOW);
  digitalWrite(P_K2, o.k2_charge ? HIGH : LOW); digitalWrite(P_FAULT, o.fault_lamp ? HIGH : LOW);
  if (o.send) esp_now_send(DOME_MAC, (const uint8_t*)&o.msg, sizeof o.msg);
}
