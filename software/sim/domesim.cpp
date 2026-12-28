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
  // the dome as it is really built (the controller only knows its own config, until training and calibration)
  double true_cpr = 99692.3;                // encoder counts per real turn (chain stretch changes it)
  double strip_az[Config::N_INDEX] = {164.0, 256.3, 345.7, 72.9};   // true azimuth of each index strip's centre
  double strip_len[Config::N_INDEX] = {0.4, 0.8, 1.2, 1.6};
  double hall_short = 0.0, hall_lag = 0.0;  // the hall switch sees a strip shorter, and late in the direction of travel
  double park_true = 0.0;                   // true azimuth where the charging shoes meet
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
  bool parked_contact() const { return std::fabs(wrap180(az - park_true)) < 0.5; }
  bool hall() const {
    double dir = w > 0.02 ? 1 : (w < -0.02 ? -1 : 0);
    for (int k = 0; k < Config::N_INDEX; ++k) { double h = wrap180(az - strip_az[k] - dir * hall_lag); if (std::fabs(h) < 0.5 * (strip_len[k] - hall_short)) return true; }
    return false;
  }
  void as_built() {                         // realistic installation: nobody has calibrated anything yet
    true_cpr = 99903.0;                     // chain 0.21 % longer than drawn
    const double a[4] = {166.85, 258.40, 348.05, 74.60}; for (int k = 0; k < 4; ++k) strip_az[k] = a[k];   // true north 2.85 deg off, spacing off by up to 0.7
    hall_short = 0.10; hall_lag = 0.07; park_true = 3.35;
  }
  void step(double dt) {
    t += dt;
    // ----- wall controller
    WallIn wi; wi.t = t; wi.enc = enc; wi.home = hall();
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
    enc_acc += w * dt / 360.0 * true_cpr; int64_t whole = (int64_t)enc_acc; enc += whole; enc_acc -= whole;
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
static const char* AZS[] = {"idle", "slewing", "homing", "parking", "jogging", "stopped", "fault", "training", "learning park"};
static const char* KEYS[] = {"OFF", "LOCAL", "REMOTE"};

static std::string arr(const double* a, int n, const char* f = "%.3f") { std::string o = "["; char b[32]; for (int i = 0; i < n; ++i) { std::snprintf(b, 32, f, a[i]); if (i) o += ","; o += b; } return o + "]"; }
static std::string extra(Sim* s) {
  const WallController& c = s->wall; const TrainResult& T = c.training(); const ParkLearn& P = c.parkLearn(); const int N = Config::N_INDEX;
  int seen[N]; for (int k = 0; k < N; ++k) seen[k] = c.indexSeen(k);
  char b[2048]; std::string o;
  std::snprintf(b, sizeof b, "\"index\":{\"az\":%s,\"len\":%s,\"seen\":[%d,%d,%d,%d],\"last\":%d,\"last_err\":%.3f,\"last_t\":%.1f,\"lag\":%.3f,\"cpr\":%.1f,\"alarm\":%s,\"hall\":%s},",
    arr(c.cfg.index_az, N).c_str(), arr(c.cfg.index_len, N).c_str(), seen[0], seen[1], seen[2], seen[3], c.lastIndex(), c.lastIndexErr(), c.lastIndexT(),
    c.cfg.sensor_lag_deg, c.cfg.az_counts_per_rev, c.driftAlarm() ? "true" : "false", s->hall() ? "true" : "false"); o += b;
  std::snprintf(b, sizeof b, "\"training\":{\"running\":%s,\"done\":%s,\"ok\":%s,\"progress\":%.3f,\"cpr_old\":%.1f,\"cpr_cw\":%.1f,\"cpr_ccw\":%.1f,\"cpr\":%.1f,\"lag\":%.3f,\"passes\":%d,\"az_old\":%s,\"az_new\":%s,\"len\":%s,\"msg\":\"%s\"},",
    T.running ? "true" : "false", T.done ? "true" : "false", T.ok ? "true" : "false", T.progress, T.cpr_old, T.cpr_cw, T.cpr_ccw, T.cpr, T.lag_deg, T.passes,
    arr(T.az_old, N).c_str(), arr(T.az_new, N).c_str(), arr(T.len_meas, N).c_str(), esc(T.msg).c_str()); o += b;
  std::snprintf(b, sizeof b, "\"park_learn\":{\"running\":%s,\"done\":%s,\"ok\":%s,\"a0\":%.2f,\"a1\":%.2f,\"msg\":\"%s\"},",
    P.running ? "true" : "false", P.done ? "true" : "false", P.ok ? "true" : "false", P.a0, P.a1, esc(P.msg).c_str()); o += b;
  std::snprintf(b, sizeof b, "\"truth\":{\"cpr\":%.1f,\"strip_az\":%s,\"park\":%.2f,\"lag\":%.3f},", s->true_cpr, arr(s->strip_az, N).c_str(), s->park_true, s->hall_lag); o += b;
  return o;
}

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
  else if (n == "train") ok = c.startTraining(&w);
  else if (n == "learn_park") ok = c.learnPark(&w);
  else if (n == "as_built") s->as_built();
  else if (n == "chain_jump") s->enc += (int64_t)std::llround(arg / 360.0 * s->true_cpr);    // encoder idler skips: counts lost
  else if (n == "power_cycle") { c.forgetAzimuth(); s->enc = 500000 + std::rand() % 100000; }
  else if (n == "set_lag") c.cfg.sensor_lag_deg = arg;
  else if (n == "clear_alarm") c.clearDriftAlarm();
  else if (n == "ideal") { Sim* f = new Sim(); s->true_cpr = f->true_cpr; for (int k = 0; k < 4; ++k) s->strip_az[k] = f->strip_az[k]; s->hall_short = 0; s->hall_lag = 0; s->park_true = 0; delete f; }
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
    "\"maint\":%s,\"true_az\":%.3f,%s\"log\":%s}",
    s->t, c.azimuth(), c.azKnown() ? "true" : "false", c.target(), AZS[(int)c.azState()], c.slewing() ? "true" : "false",
    c.atHome() ? "true" : "false", c.atPark() ? "true" : "false", c.cfg.park_az, c.cfg.home_az, s->w, KEYS[(int)c.keyMode()],
    c.estop() ? "true" : "false", s->estop_box ? "true" : "false", s->estop_room ? "true" : "false", s->rain ? "true" : "false",
    c.rainLatched() ? "true" : "false", c.linkOk() ? "true" : "false", SST[st > 5 ? 4 : st], st, c.shutterPos(), s->sh,
    dm.vbat_mv / 1000.0, dm.ibat_ma / 1000.0, s->soc, dm.imot_ma / 1000.0, (dm.flags & DF_CHARGING) ? "true" : "false",
    (unsigned)dm.flags, c.unitFault() ? "true" : "false",
    s->unit_alive[0] ? "true" : "false", s->unit_alive[1] ? "true" : "false", s->unit_alive[2] ? "true" : "false",
    s->unit_torque[0], s->unit_torque[1], s->unit_torque[2], s->maint ? "true" : "false", s->az, extra(s).c_str(), lg.c_str());
}
}
