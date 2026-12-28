// IUB CORE dome simulator: the real control code (core/dome_core.cpp) driving a physical model of the dome.
// Built as a shared library for sim/server.py (web UI + Alpaca API) and linked into tests/test_scenarios.cpp.
//
// Physical model (rev C numbers from the engineering checks):
//   rotation  443 kg on 12 rollers, I = 556 kg m^2, running load 210 N m at the ring, three gearmotor units, each with a
//             straight torque-speed line (459 N m at 4 deg/s, no-load 5 deg/s) behind a slip clutch set to 401 N m.
//             A dead unit's worm is self-locking, so its clutch slips and drags 401 N m.
//   shutter   lower-panel travel 104.2 deg, 2.08 deg/s at full duty, first-order lag 0.3 s; hardware limit switches cut
//             the driver enable at the ends; halls at 30 and 60 deg; AS5600 on the half shaft (8.678 deg per turn).
//   battery   24 V LiFePO4 20 Ah on the dome, 0.8 W standby, charged at 5 A only when parked and the charge relay is on.
#include "../core/dome_core.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <string>

using namespace iubcore;

struct Sim {
  Config cfg;
  WallController wall{cfg};
  ShutterController dome{cfg};
  double t = 0;
  // azimuth plant
  double az = 37.0, w = 0;                  // true slit azimuth (deg), deg/s
  double enc_acc = 0; int64_t enc = 123456;
  bool unit_alive[3] = {true, true, true};
  double unit_torque[3] = {0, 0, 0};
  // shutter plant
  double sh = 0, shv = 0, shaft_ofs = 77.0;
  double imot = 0;
  // battery
  double soc = 0.85, ibat = 0;
  // world
  bool rain = false, rain_sensor_ok = true, link_up = true, estop_box = false, estop_room = false;
  int key = 2;                              // 0 OFF, 1 LOCAL, 2 REMOTE
  bool pb_open = false, pb_close = false, pb_left = false, pb_right = false, pb_park = false;
  bool maint = false, enc_ok = true;
  double enc_drift = 0;                     // deg of shutter-encoder error to inject (tests the hall re-zero)
  // radio in flight
  bool w2d_has = false, d2w_has = false; WallToDome w2d{}; DomeToWall d2w{};
  WallOut wo{}; DomeOut doo{};
  double vbat() const {
    double s = soc;
    if (s > 0.1) return 25.6 + 1.6 * (s - 0.5);                     // flat LiFePO4 plateau
    return 21.0 + (25.6 + 1.6 * (0.1 - 0.5) - 21.0) * (s / 0.1);     // knee below 10 %
  }
  bool k1() const { return key != 0 && !estop_box && !estop_room; }
  bool parked_contact() const { return std::fabs(wrap180(az - cfg.park_az)) < 0.5; }
  void step(double dt) {
    t += dt;
    // ----- wall controller
    WallIn wi; wi.t = t; wi.enc = enc; { double h = wrap180(az - cfg.home_az); wi.home = h >= 0.0 && h < 0.3; }   // magnet 0.3 deg long: rising edge at home_az going +
    wi.key_local = key == 1 && !estop_box && !estop_room; wi.k1_on = k1(); wi.estop_ok = !estop_box && !estop_room;
    wi.pb_open = pb_open && key == 1; wi.pb_close = pb_close && key == 1; wi.pb_left = pb_left && key == 1; wi.pb_right = pb_right && key == 1; wi.pb_park = pb_park && key == 1;
    double amps = 0; for (int u = 0; u < 3; ++u) if (unit_alive[u]) amps += 0.6 + std::fabs(unit_torque[u]) / 459.0 * 3.2;
    wi.drive_amps = wo.drive_enable ? amps : 0.0;
    wi.rain = rain; wi.rain_ok = rain_sensor_ok;
    wi.dome_msg = d2w_has; wi.dome = d2w; d2w_has = false;
    wo = wall.update(wi);
    if (wo.send && link_up) { w2d = wo.msg; w2d_has = true; }
    // ----- rotation plant
    const double Ts = 401.0, Tst = 459.0 / 0.2, w0 = 5.0, Trun = 210.0, I = 443.0 * 1.12 * 1.12;
    double duty = (wo.drive_enable && k1()) ? wo.az_duty : 0.0, net = 0;
    for (int u = 0; u < 3; ++u) {
      double tq;
      if (unit_alive[u]) tq = std::fmax(-Ts, std::fmin(Ts, Tst * (duty - w / w0)));
      else tq = std::fabs(w) > 1e-3 ? -Ts * (w > 0 ? 1 : -1) : 0.0;
      unit_torque[u] = tq; net += tq;
    }
    double acc;
    if (std::fabs(w) < 1e-3 && std::fabs(net) <= Trun) { acc = 0; w = 0; }
    else acc = (net - Trun * (w > 0 ? 1 : (w < 0 ? -1 : (net > 0 ? 1 : -1)))) / I * 57.2958;
    double w_new = w + acc * dt;
    if (w != 0 && (w_new * w) < 0) w_new = 0;            // friction stops it, does not reverse it
    w = w_new; az = wrap360(az + w * dt);
    enc_acc += w * dt / 360.0 * cfg.az_counts_per_rev; int64_t whole = (int64_t)enc_acc; enc += whole; enc_acc -= whole;
    // ----- dome (shutter) controller
    DomeIn di; di.t = t;
    di.enc_deg = wrap360((sh + enc_drift) / cfg.deg_per_shaft_turn * 360.0 + shaft_ofs); di.enc_ok = enc_ok;
    di.lim_closed = sh <= 0.05; di.lim_open = sh >= cfg.travel_deg - 0.05;
    di.hall_a = std::fabs(sh - cfg.hall_a_deg) < 0.3; di.hall_b = std::fabs(sh - cfg.hall_b_deg) < 0.3;
    di.maint = maint; di.pb_open = pb_open && maint; di.pb_close = pb_close && maint;
    di.vbat = vbat() - 0.05 * ibat; di.ibat = ibat; di.imot = imot;
    bool charging = wo.k2_charge && parked_contact(); di.charging = charging;
    di.wall_msg = w2d_has; di.wall = w2d; w2d_has = false;
    doo = dome.update(di);
    if (doo.send && link_up) { d2w = doo.msg; d2w_has = true; }
    // ----- shutter plant (hardware limit loop cuts the enable at the ends)
    double d = doo.enable ? doo.duty : 0.0;
    if (d > 0 && di.lim_open) d = 0;
    if (d < 0 && di.lim_closed) d = 0;
    double v_target = d * cfg.sh_full_speed;
    shv += (v_target - shv) * std::fmin(1.0, dt / 0.3);
    sh = std::fmax(0.0, std::fmin(cfg.travel_deg, sh + shv * dt));
    imot = std::fabs(d) > 0 ? 0.6 + 2.3 * std::fabs(d) + (shv < 0 ? 0.0 : 0.4) : 0.0;
    ibat = imot + 0.8 / 26.0 - (charging ? 5.0 : 0.0);
    soc = std::fmax(0.0, std::fmin(1.0, soc - ibat * dt / 3600.0 / 20.0));
  }
};

static std::string esc(const char* s) { std::string o; for (; *s; ++s) { if (*s == '"' || *s == '\\') o += '\\'; o += *s; } return o; }
static const char* SST[] = {"open", "closed", "opening", "closing", "error", "stopped"};
static const char* AZS[] = {"idle", "slewing", "homing", "parking", "jogging", "stopped", "fault"};
static const char* KEYS[] = {"OFF", "LOCAL", "REMOTE"};

extern "C" {
void* sim_new() { return new Sim(); }
void sim_free(void* p) { delete static_cast<Sim*>(p); }
void sim_step(void* p, double dt, int n) { Sim* s = static_cast<Sim*>(p); for (int i = 0; i < n; ++i) s->step(dt); }
// returns 1 on success, 0 if refused (reason in why, which may be empty)
int sim_cmd(void* p, const char* name, double arg, char* why, int nwhy) {
  Sim* s = static_cast<Sim*>(p); const char* w = nullptr; bool ok = true; std::string n(name);
  WallController& c = s->wall;
  if (n == "slew") ok = c.slewToAzimuth(arg, &w);
  else if (n == "abort") ok = c.abortSlew();
  else if (n == "home") ok = c.findHome(&w);
  else if (n == "park") ok = c.park(&w);
  else if (n == "setpark") ok = c.setPark();
  else if (n == "sync") ok = c.syncToAzimuth(arg, &w);
  else if (n == "open") ok = c.openShutter(&w);
  else if (n == "close") ok = c.closeShutter(&w);
  else if (n == "rain") s->rain = arg != 0;
  else if (n == "rain_sensor") s->rain_sensor_ok = arg != 0;
  else if (n == "link") s->link_up = arg != 0;
  else if (n == "estop_box") s->estop_box = arg != 0;
  else if (n == "estop_room") s->estop_room = arg != 0;
  else if (n == "key") s->key = (int)arg;
  else if (n == "maint") s->maint = arg != 0;
  else if (n == "fail_unit") s->unit_alive[(int)arg] = false;
  else if (n == "repair_units") { for (bool& a : s->unit_alive) a = true; }
  else if (n == "pb_open") s->pb_open = arg != 0;
  else if (n == "pb_close") s->pb_close = arg != 0;
  else if (n == "pb_left") s->pb_left = arg != 0;
  else if (n == "pb_right") s->pb_right = arg != 0;
  else if (n == "pb_park") s->pb_park = arg != 0;
  else if (n == "battery") s->soc = arg;
  else if (n == "enc_drift") s->enc_drift = arg;
  else { ok = false; w = "unknown command"; }
  if (why && nwhy > 0) std::snprintf(why, nwhy, "%s", (!ok && w) ? w : "");
  return ok ? 1 : 0;
}
int sim_status(void* p, char* buf, int n) {
  Sim* s = static_cast<Sim*>(p); const WallController& c = s->wall; const DomeToWall& dm = c.dome();
  std::string lg = "["; int nl = 0; const LogLine* L = c.log(nl);
  for (int i = 0; i < nl; ++i) { char b[140]; std::snprintf(b, 140, "%s{\"t\":%.1f,\"m\":\"%s\"}", i ? "," : "", L[i].t, esc(L[i].text).c_str()); lg += b; }
  lg += "]";
  int st = (int)c.shutter();
  return std::snprintf(buf, n,
    "{\"t\":%.2f,\"azimuth\":%.3f,\"az_known\":%s,\"target\":%.2f,\"az_state\":\"%s\",\"slewing\":%s,\"at_home\":%s,\"at_park\":%s,"
    "\"park_az\":%.2f,\"home_az\":%.2f,\"az_speed\":%.2f,\"key\":\"%s\",\"estop\":%s,\"estop_box\":%s,\"estop_room\":%s,\"rain\":%s,\"rain_latch\":%s,"
    "\"link\":%s,\"shutter\":\"%s\",\"shutter_code\":%d,\"shutter_pos\":%.2f,\"shutter_true\":%.2f,\"vbat\":%.2f,\"ibat\":%.2f,\"soc\":%.3f,"
    "\"imot\":%.2f,\"charging\":%s,\"dome_flags\":%u,\"unit_fault\":%s,\"units\":[%s,%s,%s],\"unit_torque\":[%.0f,%.0f,%.0f],"
    "\"maint\":%s,\"true_az\":%.3f,\"log\":%s}",
    s->t, c.azimuth(), c.azKnown() ? "true" : "false", c.target(), AZS[(int)c.azState()], c.slewing() ? "true" : "false",
    c.atHome() ? "true" : "false", c.atPark() ? "true" : "false", c.cfg.park_az, c.cfg.home_az, s->w, KEYS[(int)c.keyMode()],
    c.estop() ? "true" : "false", s->estop_box ? "true" : "false", s->estop_room ? "true" : "false", s->rain ? "true" : "false",
    c.rainLatched() ? "true" : "false", c.linkOk() ? "true" : "false", SST[st > 5 ? 4 : st], st, c.shutterPos(), s->sh,
    dm.vbat_mv / 1000.0, dm.ibat_ma / 1000.0, s->soc, dm.imot_ma / 1000.0, (dm.flags & DF_CHARGING) ? "true" : "false",
    (unsigned)dm.flags, c.unitFault() ? "true" : "false",
    s->unit_alive[0] ? "true" : "false", s->unit_alive[1] ? "true" : "false", s->unit_alive[2] ? "true" : "false",
    s->unit_torque[0], s->unit_torque[1], s->unit_torque[2], s->maint ? "true" : "false", s->az, lg.c_str());
}
}
