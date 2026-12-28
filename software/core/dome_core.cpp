#include "dome_core.h"
#include <cmath>
#include <cstring>
#include <cstdio>

namespace iubcore {

// ------------------------------------------------------------------ helpers
uint32_t crc32(const void* data, size_t n) {
  const uint8_t* p = static_cast<const uint8_t*>(data); uint32_t c = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) { c ^= p[i]; for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
  return ~c;
}
void seal(WallToDome& m) { m.crc = crc32(&m, offsetof(WallToDome, crc)); }
void seal(DomeToWall& m) { m.crc = crc32(&m, offsetof(DomeToWall, crc)); }
bool valid(const WallToDome& m) { return m.crc == crc32(&m, offsetof(WallToDome, crc)); }
bool valid(const DomeToWall& m) { return m.crc == crc32(&m, offsetof(DomeToWall, crc)); }
double wrap360(double a) { a = std::fmod(a, 360.0); return a < 0 ? a + 360.0 : a; }
double wrap180(double a) { a = wrap360(a); return a > 180.0 ? a - 360.0 : a; }
static double clamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static double ramp(double cur, double want, double rate, double dt) {
  double d = want - cur, m = rate * dt; return cur + clamp(d, -m, m);
}

// ================================================================== WALL CONTROLLER
void WallController::say(double t, const char* s) {
  if (nlog_ == 24) { std::memmove(log_, log_ + 1, sizeof(LogLine) * 23); nlog_ = 23; }
  log_[nlog_].t = t; std::snprintf(log_[nlog_].text, sizeof(log_[nlog_].text), "%s", s); ++nlog_;
}
bool WallController::remoteAllowed(const char** why) const {
  const char* w = nullptr;
  if (key_ != KeyMode::Remote) w = key_ == KeyMode::Off ? "key switch is OFF" : "key switch is in LOCAL";
  else if (estop_) w = "E-stop is pressed";
  if (w && why) *why = w;
  return w == nullptr;
}
bool WallController::atPark() const { return az_known_ && std::fabs(wrap180(az_ - cfg.park_az)) <= cfg.az_tol + 0.2 && !slewing(); }
ShutterState WallController::shutter() const {
  if (!link_ok_) return ShutterState::Error;
  return static_cast<ShutterState>(dome_.state);
}
bool WallController::slewToAzimuth(double az, const char** why) {
  if (!remoteAllowed(why)) return false;
  if (!az_known_) { if (why) *why = "azimuth unknown: find home first"; return false; }
  if (stalled_) { if (why) *why = "dome stalled: check it, then abort to reset"; return false; }
  target_ = wrap360(az); fine_ = std::fabs(wrap180(target_ - az_)) < 2.0; st_ = AzState::Slewing; return true;
}
bool WallController::abortSlew() {
  st_ = AzState::Stopped; stalled_ = false; park_after_close_ = false;
  if (dome_.state == (uint8_t)ShutterState::Opening || dome_.state == (uint8_t)ShutterState::Closing) pending_ = ShutterCmd::Stop;
  return true;
}
bool WallController::findHome(const char** why) {
  if (!remoteAllowed(why)) return false;
  st_ = AzState::Homing; idx_found_since_home_ = false; return true;
}
bool WallController::startTraining(const char** why) {
  if (!remoteAllowed(why)) return false;
  if (stalled_) { if (why) *why = "dome stalled: check it, then abort to reset"; return false; }
  tr_ = TrainResult(); tr_.running = true; tr_.cpr_old = cfg.az_counts_per_rev;
  for (int k = 0; k < Config::N_INDEX; ++k) tr_.az_old[k] = cfg.index_az[k];
  npass_ = 0; tr_phase_ = 0; tr_start_ = last_enc_; st_ = AzState::Training; train_t0_ = last_t_;
  say(last_t_, "training: two turns clockwise, then two anticlockwise"); return true;
}
bool WallController::learnPark(const char** why) {
  if (!remoteAllowed(why)) return false;
  if (!az_known_) { if (why) *why = "azimuth unknown: find home first"; return false; }
  pl_ = ParkLearn(); pl_.running = true; pl_.from = cfg.park_az; pl_stage_ = 0; st_ = AzState::LearnPark;
  say(last_t_, "learning park: creeping across the charging contacts"); return true;
}
bool WallController::park(const char** why) {
  if (!remoteAllowed(why)) return false;
  if (!az_known_) { st_ = AzState::Homing; idx_found_since_home_ = false; park_after_close_ = true; return true; }   // find an index strip first, then park
  target_ = cfg.park_az; st_ = AzState::Parking; return true;
}
bool WallController::setPark() { if (!az_known_) return false; cfg.park_az = az_; return true; }
bool WallController::syncToAzimuth(double az, const char** why) {
  if (!remoteAllowed(why)) return false;
  if (slewing() || std::fabs(speed_) > 0.02) { if (why) *why = "dome is moving"; return false; }
  double delta = az_known_ ? wrap180(az - az_) : 0.0;
  enc0_ += (int64_t)std::llround(wrap180(az_ - az) / 360.0 * cfg.az_counts_per_rev); az_known_ = true;
  for (double& a : cfg.index_az) a = wrap360(a + delta);      // the index strips follow the new zero (true-north calibration)
  cfg.home_az = cfg.index_az[0];
  char b[72]; std::snprintf(b, 72, "synced: azimuth shifted %+.2f deg (index map moved too)", delta); say(last_t_, b);
  return true;
}
bool WallController::openShutter(const char** why) {
  if (!remoteAllowed(why)) return false;
  if (rain_latch_) { if (why) *why = "rain (or less than 10 min since rain)"; return false; }
  if (!link_ok_) { if (why) *why = "no radio link to the dome"; return false; }
  if (dome_.flags & DF_LOW_BATT) { if (why) *why = "dome battery low"; return false; }
  pending_ = ShutterCmd::Open; return true;
}
bool WallController::closeShutter(const char** why) {
  // closing is allowed in every key position except OFF-with-E-stop; it is the safe direction
  if (estop_) { if (why) *why = "E-stop is pressed"; return false; }
  pending_ = ShutterCmd::Close; return true;
}

void WallController::onIndex(const WallIn& in, int k, double c) {
  ++seen_[k]; last_k_ = k; last_idx_t_ = in.t;
  const double cpr = cfg.az_counts_per_rev, A = cfg.index_az[k];
  char b[72];
  if (!az_known_) {
    enc0_ = (int64_t)std::llround(c - A / 360.0 * cpr); az_known_ = true; last_err_ = 0;
    std::snprintf(b, 72, "azimuth found from index strip %d (%.1f deg)", k + 1, A); say(in.t, b);
  } else if (!tr_.running) {
    double est = wrap360((c - (double)enc0_) / cpr * 360.0), err = wrap180(est - A); last_err_ = err;
    if (std::fabs(err) > cfg.drift_warn) {
      enc0_ += (int64_t)std::llround(err / 360.0 * cpr);
      if (std::fabs(err) > cfg.drift_alarm) { drift_alarm_ = true; std::snprintf(b, 72, "DRIFT ALARM: %+.2f deg at strip %d (chain jumped?) corrected", err, k + 1); }
      else std::snprintf(b, 72, "drift %+.2f deg at strip %d: corrected", err, k + 1);
      say(in.t, b);
    }
  }
  if (st_ == AzState::Homing) idx_found_since_home_ = true;
}

void WallController::finishTraining(double t) {
  tr_.running = false; tr_.done = true; tr_.passes = npass_; st_ = AzState::Idle;
  const double cpr0 = cfg.az_counts_per_rev;
  double sum[2] = {0, 0}; int n[2] = {0, 0};
  for (int i = 0; i < npass_; ++i) for (int j = i + 1; j < npass_; ++j)
    if (passes_[j].k == passes_[i].k && passes_[j].dir == passes_[i].dir) {
      double d = std::fabs(passes_[j].center - passes_[i].center);
      if (std::fabs(d / cpr0 - 1.0) < 0.05) { int di = passes_[i].dir > 0 ? 0 : 1; sum[di] += d; ++n[di]; }
      break;
    }
  if (n[0] == 0 || n[1] == 0) { std::snprintf(tr_.msg, sizeof tr_.msg, "not enough passes (%d): nothing changed", npass_); say(t, tr_.msg); return; }
  tr_.cpr_cw = sum[0] / n[0]; tr_.cpr_ccw = sum[1] / n[1]; double cpr = 0.5 * (tr_.cpr_cw + tr_.cpr_ccw); tr_.cpr = cpr;
  // centres of every strip, both directions, brought into one turn
  double ref = -1; for (int i = 0; i < npass_; ++i) if (passes_[i].k == 0 && passes_[i].dir > 0) { ref = passes_[i].center; break; }
  double cs[Config::N_INDEX][2] = {}; int cn[Config::N_INDEX][2] = {}; double ls[Config::N_INDEX] = {}; int ln[Config::N_INDEX] = {};
  for (int i = 0; i < npass_; ++i) {
    const IndexPass& p = passes_[i]; double c = p.center - std::round((p.center - ref) / cpr) * cpr;
    if (p.k != 0) { double off = c - ref; c -= std::floor(off / cpr) * cpr; }      // keep strips 2-4 ahead of strip 1 within one turn
    int di = p.dir > 0 ? 0 : 1; cs[p.k][di] += c; ++cn[p.k][di]; ls[p.k] += p.len_deg; ++ln[p.k];
  }
  double mid[Config::N_INDEX], lag = 0; int nl = 0;
  for (int k = 0; k < Config::N_INDEX; ++k) {
    if (!cn[k][0] || !cn[k][1]) { std::snprintf(tr_.msg, sizeof tr_.msg, "strip %d not seen both ways: nothing changed", k + 1); say(t, tr_.msg); return; }
    double cw = cs[k][0] / cn[k][0], ccw = cs[k][1] / cn[k][1]; mid[k] = 0.5 * (cw + ccw); lag += 0.5 * (cw - ccw) / cpr * 360.0; ++nl;
    tr_.len_meas[k] = ls[k] / ln[k];
  }
  tr_.lag_deg = lag / nl;
  for (int k = 0; k < Config::N_INDEX; ++k) tr_.az_new[k] = wrap360(cfg.index_az[0] + (mid[k] - mid[0]) / cpr * 360.0);
  // apply: new scale, new strip spacing, zero kept on strip 1 (true north comes from the calibration)
  cfg.az_counts_per_rev = cpr; cfg.sensor_lag_deg = tr_.lag_deg;
  for (int k = 0; k < Config::N_INDEX; ++k) { cfg.index_az[k] = tr_.az_new[k]; cfg.index_len[k] = tr_.len_meas[k]; }
  cfg.home_az = cfg.index_az[0];
  enc0_ = (int64_t)std::llround(mid[0] - cfg.index_az[0] / 360.0 * cpr);
  tr_.ok = true; tr_.progress = 1;
  std::snprintf(tr_.msg, sizeof tr_.msg, "trained: %.1f counts/turn (was %.1f, %+.3f %%), sensor lag %.3f deg", cpr, cpr0, (cpr / cpr0 - 1) * 100, tr_.lag_deg);
  say(t, tr_.msg);
}

WallOut WallController::update(const WallIn& in) {
  WallOut o;
  double dt = last_t_ < 0 ? 0.0 : in.t - last_t_; last_t_ = in.t;
  // ---- position
  double raw = (double)(in.enc - enc0_) / cfg.az_counts_per_rev * 360.0;
  double az_new = wrap360(raw);
  if (dt > 0) { double d = wrap180(az_new - az_); speed_ = 0.8 * speed_ + 0.2 * (d / dt); }
  az_ = az_new;
  home_now_ = in.home; last_enc_ = in.enc;
  // ---- coded index strips: identify by length, correct by centre
  if (in.home && !idx_in_) { idx_in_ = true; idx_rise_ = in.enc; idx_dir_ = speed_ > 0.05 ? 1 : (speed_ < -0.05 ? -1 : 0); }
  if (!in.home && idx_in_) {
    idx_in_ = false;
    int dir = in.enc > idx_rise_ ? 1 : -1;
    if (dir == idx_dir_) {
      double w = std::fabs((double)(in.enc - idx_rise_)), len = w / cfg.az_counts_per_rev * 360.0;
      int best = -1; double bd = 1e9;
      for (int k = 0; k < Config::N_INDEX; ++k) { double d = std::fabs(len - cfg.index_len[k]); if (d < cfg.index_tol && d < bd) { bd = d; best = k; } }
      double raw = 0.5 * (double)(in.enc + idx_rise_);
      if (best >= 0) {
        if (tr_.running && npass_ < 48) passes_[npass_++] = {best, dir, raw, len};
        onIndex(in, best, raw - dir * cfg.sensor_lag_deg / 360.0 * cfg.az_counts_per_rev);
      } else { char b[72]; std::snprintf(b, 72, "index strip of unknown length (%.2f deg): ignored", len); say(in.t, b); }
    }
  }
  az_ = wrap360((double)(in.enc - enc0_) / cfg.az_counts_per_rev * 360.0);   // an index correction takes effect now
  // ---- key, E-stop
  KeyMode key = in.key_local ? KeyMode::Local : (in.k1_on ? KeyMode::Remote : KeyMode::Off);
  if (key != key_) { char b[64]; std::snprintf(b, 64, "key switch -> %s", key == KeyMode::Off ? "OFF" : key == KeyMode::Local ? "LOCAL" : "REMOTE"); say(in.t, b);
                     if (key != KeyMode::Remote && st_ != AzState::Idle && st_ != AzState::Jogging) st_ = AzState::Stopped; }
  key_ = key;
  bool es = !in.estop_ok;
  if (es && !estop_) { say(in.t, "E-STOP pressed: drives off, shutter stopped"); st_ = AzState::Stopped; pending_ = ShutterCmd::Stop; park_after_close_ = false; }
  if (!es && estop_) say(in.t, "E-stop released (nothing restarts by itself)");
  estop_ = es;
  // ---- radio link
  if (in.dome_msg && valid(in.dome)) { dome_ = in.dome; last_dome_t_ = in.t; }
  bool lk = (in.t - last_dome_t_) < cfg.link_timeout_s;
  if (lk != link_ok_) say(in.t, lk ? "radio link to dome OK" : "radio link to dome LOST (dome closes itself after 60 s)");
  link_ok_ = lk;
  // ---- rain
  bool raining = in.rain || !in.rain_ok;                         // a dead rain sensor counts as rain
  if (raining) { if (!rain_latch_) say(in.t, in.rain_ok ? "RAIN: closing shutter" : "rain sensor not answering: treated as rain"); rain_latch_ = true; rain_clear_t_ = in.t; }
  else if (rain_latch_ && in.t - rain_clear_t_ > cfg.rain_holdoff_s) { rain_latch_ = false; say(in.t, "rain clear for 10 min"); }
  if (raining && dome_.state != (uint8_t)ShutterState::Closed && !estop_) {
    pending_ = ShutterCmd::Close;
    if (cfg.park_on_rain && az_known_ && st_ != AzState::Parking && !atPark() && key_ != KeyMode::Off) { target_ = cfg.park_az; st_ = AzState::Parking; }
  }
  // ---- local buttons (LOCAL key only; hold-to-run)
  ShutterCmd jog = ShutterCmd::None;
  if (key_ == KeyMode::Local && !estop_) {
    if (in.pb_open && !rain_latch_) jog = ShutterCmd::JogOpen;
    if (in.pb_close) jog = ShutterCmd::JogClose;
    if ((prev_pb_open_ && !in.pb_open) || (prev_pb_close_ && !in.pb_close)) pending_ = ShutterCmd::Stop;
    if (in.pb_left || in.pb_right) st_ = AzState::Jogging;
    else if (st_ == AzState::Jogging) st_ = AzState::Stopped;
    if (in.pb_park && !prev_pb_park_) { if (az_known_) { target_ = cfg.park_az; fine_ = false; st_ = AzState::Parking; } else { st_ = AzState::Homing; park_after_close_ = true; } }
  }
  prev_pb_open_ = in.pb_open; prev_pb_close_ = in.pb_close; prev_pb_park_ = in.pb_park;
  // ---- azimuth motion
  bool power = in.k1_on && !estop_;
  double want = 0;
  if (!power && slewing()) st_ = AzState::Stopped;
  switch (st_) {
    case AzState::Slewing: case AzState::Parking: {
      double err = wrap180(target_ - az_);
      const double tol = fine_ ? cfg.az_fine_tol : cfg.az_tol;
      if (std::fabs(err) <= tol && std::fabs(speed_) < 0.3) {
        st_ = AzState::Idle; char b[64]; std::snprintf(b, 64, "%s at %.1f deg", st_ == AzState::Parking ? "parked" : "arrived", az_); say(in.t, b);
      } else {
        double mag = clamp(std::fabs(err) / cfg.az_slow_zone, fine_ ? cfg.az_fine_duty : cfg.az_min_duty, 1.0);
        want = err > 0 ? mag : -mag;
        if (std::fabs(err) <= tol) want = 0;
      }
      break; }
    case AzState::Homing:
      want = cfg.az_home_duty;
      if (idx_found_since_home_) {
        if (park_after_close_) { park_after_close_ = false; target_ = cfg.park_az; st_ = AzState::Parking; }
        else { target_ = cfg.index_az[0]; st_ = AzState::Slewing; }
      }
      break;
    case AzState::Training: {
      double turns = std::fabs((double)(in.enc - tr_start_)) / cfg.az_counts_per_rev;
      if (tr_phase_ == 0) { want = 0.6; tr_.progress = 0.5 * std::fmin(1.0, turns / 2.1);
        if (turns >= 2.1) { tr_phase_ = 1; tr_start_ = in.enc; } }
      else { want = -0.6; tr_.progress = 0.5 + 0.5 * std::fmin(1.0, turns / 2.1);
        if (turns >= 2.1) { finishTraining(in.t); want = 0; } }
      break; }
    case AzState::LearnPark: {
      // creep across the shoes one way, then back; the shoe centre is the mean of the four edges (radio lag cancels)
      const double SPAN = 6.0, CREEP = 0.10;
      bool chg = (dome_.flags & DF_CHARGING) != 0;
      if (pl_stage_ == 0) {
        double err = wrap180(pl_.from - SPAN - az_);
        if (std::fabs(err) > cfg.az_tol) { double mag = clamp(std::fabs(err) / cfg.az_slow_zone, cfg.az_min_duty, 1.0); want = err > 0 ? mag : -mag; }
        else if (std::fabs(speed_) < 0.3) { pl_stage_ = 1; pl_n_ = 0; pl_on_ = false; }
      } else if (pl_stage_ == 1 || pl_stage_ == 2) {
        const double dir = pl_stage_ == 1 ? 1.0 : -1.0; want = dir * CREEP;
        if (chg && !pl_on_) { pl_on_ = true; pl_e_[pl_n_++ & 3] = az_; }
        if (!chg && pl_on_) { pl_on_ = false; pl_e_[pl_n_++ & 3] = az_; }
        bool past = dir > 0 ? wrap180(az_ - pl_.from) > SPAN : wrap180(az_ - pl_.from) < -SPAN;
        bool done_pass = (pl_stage_ == 1 && pl_n_ >= 2 && wrap180(az_ - pl_e_[1]) > 0.5) || (pl_stage_ == 2 && pl_n_ >= 4 && wrap180(pl_e_[3] - az_) > 0.5);
        if (done_pass || past) {
          if (pl_stage_ == 1 && pl_n_ >= 2) { pl_stage_ = 2; pl_on_ = false; }
          else {
            pl_.running = false; pl_.done = true; want = 0;
            if (pl_n_ >= 4) {
              double ref = pl_e_[0], m = 0; for (int i = 0; i < 4; ++i) m += wrap180(pl_e_[i] - ref); double mid = wrap360(ref + m / 4);
              pl_.a0 = wrap360(ref + 0.5 * (wrap180(pl_e_[0] - ref) + wrap180(pl_e_[3] - ref)));
              pl_.a1 = wrap360(ref + 0.5 * (wrap180(pl_e_[1] - ref) + wrap180(pl_e_[2] - ref)));
              pl_.ok = true; cfg.park_az = mid; target_ = mid; st_ = AzState::Parking;
              std::snprintf(pl_.msg, sizeof pl_.msg, "shoes charge from %.2f to %.2f deg: park set to %.2f (was %.2f)", pl_.a0, pl_.a1, mid, pl_.from);
            } else { std::snprintf(pl_.msg, sizeof pl_.msg, "no charging within %.0f deg of %.1f: check the shoes", SPAN, pl_.from); st_ = AzState::Stopped; }
            say(in.t, pl_.msg);
          }
        }
      }
      break; }
    case AzState::Jogging: want = in.pb_right ? 0.5 : (in.pb_left ? -0.5 : 0.0); break;
    default: want = 0;
  }
  if (!power) want = 0;
  duty_ = (want == 0 && std::fabs(duty_) > 0 && st_ != AzState::Slewing && st_ != AzState::Parking && st_ != AzState::Training && st_ != AzState::LearnPark) ? 0.0 : ramp(duty_, want, cfg.az_ramp, dt);
  if (st_ == AzState::Idle || st_ == AzState::Stopped || st_ == AzState::Fault) duty_ = 0;
  if (st_ != AzState::Training && tr_.running) { tr_.running = false; std::snprintf(tr_.msg, sizeof tr_.msg, "training stopped before it finished"); }
  // ---- stall / unit-fault detection
  if (std::fabs(duty_) > 0.4) {
    double expect = std::fabs(duty_) * cfg.az_full_speed;
    if (std::fabs(speed_) < 0.2 * expect) { move_t_ += dt; if (move_t_ > cfg.az_stall_s && !stalled_) { stalled_ = true; st_ = AzState::Fault; say(in.t, "DOME STALLED: drives stopped"); } }
    else move_t_ = 0;
    if (std::fabs(duty_) > 0.6 && std::fabs(speed_) > 0.7 * expect && in.drive_amps > cfg.az_unit_fault_amps) {
      fault_t_ += dt; if (fault_t_ > 2.0 && !unit_fault_) { unit_fault_ = true; say(in.t, "DRIVE UNIT FAULT: one unit dragging; dome still turns on two. Check F7-F9."); }
    } else fault_t_ = 0;
  } else { move_t_ = 0; }
  o.az_duty = duty_;
  o.drive_enable = power && duty_ != 0;
  // ---- charging: only when parked and stopped (contacts live only then)
  o.k2_charge = power && ((atPark() && std::fabs(speed_) < 0.05) || (st_ == AzState::LearnPark && pl_stage_ >= 1));
  o.fault_lamp = estop_ || stalled_ || unit_fault_ || !link_ok_ || (dome_.flags & (DF_STALL | DF_OVERCURRENT | DF_LOW_BATT));
  // ---- radio to the dome: on a new command, otherwise 4 Hz; jog repeats while held
  ShutterCmd cmd = pending_ != ShutterCmd::None ? pending_ : jog;
  bool fresh = false;
  if (pending_ != ShutterCmd::None) { ++seq_; pending_ = ShutterCmd::None; fresh = true; }
  else if (jog != ShutterCmd::None && in.t - last_send_ >= 0.2) { ++seq_; fresh = true; }   // jog repeats at 5 Hz while held
  else cmd = ShutterCmd::None;
  if (fresh && jog == ShutterCmd::None) { last_cmd_ = cmd; last_cmd_t_ = in.t; }
  if (!fresh && in.t - last_cmd_t_ < 2.0) cmd = last_cmd_;      // repeat the last command (same seq) for 2 s: a lost packet does not lose it
  if (fresh || in.t - last_send_ >= 0.25) {
    o.send = true; last_send_ = in.t;
    o.msg.seq = seq_; o.msg.cmd = (uint8_t)cmd;
    o.msg.flags = (rain_latch_ ? WF_RAIN : 0) | (estop_ ? WF_ESTOP : 0) | (key_ == KeyMode::Off ? WF_KEY_OFF : 0) | (atPark() ? WF_PARKED : 0);
    seal(o.msg);
  }
  return o;
}

// ================================================================== SHUTTER CONTROLLER
DomeOut ShutterController::update(const DomeIn& in) {
  DomeOut o;
  double dt = last_t_ < 0 ? 0.0 : in.t - last_t_; last_t_ = in.t;
  // ---- position from the AS5600 (multi-turn by unwrapping), re-zeroed by limits and halls
  if (in.enc_ok) {
    if (last_enc_ >= 0) pos_ += wrap180(in.enc_deg - last_enc_) / 360.0 * cfg.deg_per_shaft_turn;
    last_enc_ = in.enc_deg;
  }
  if (in.lim_closed && !in.estop) { pos_ = 0; known_ = true; }
  if (in.lim_open && !in.estop) { pos_ = cfg.travel_deg; known_ = true; }
  if (in.hall_a && !hall_a_prev_) { pos_ = cfg.hall_a_deg; known_ = true; }
  if (in.hall_b && !hall_b_prev_) { pos_ = cfg.hall_b_deg; known_ = true; }
  hall_a_prev_ = in.hall_a; hall_b_prev_ = in.hall_b;
  // ---- commands from the wall
  ShutterCmd cmd = ShutterCmd::None; bool estop = false; bool jog = false;
  if (in.wall_msg && valid(in.wall)) {
    last_wall_t_ = in.t; rain_ = in.wall.flags & WF_RAIN; estop = in.wall.flags & WF_ESTOP;
    if (in.wall.seq != last_seq_) { cmd = (ShutterCmd)in.wall.cmd; last_seq_ = in.wall.seq; }
    jog = cmd == ShutterCmd::JogOpen || cmd == ShutterCmd::JogClose;
  }
  bool link = (in.t - last_wall_t_) < cfg.dome_link_timeout_s;
  if (in.maint) { cmd = ShutterCmd::None; if (in.pb_open) { cmd = ShutterCmd::JogOpen; jog = true; } if (in.pb_close) { cmd = ShutterCmd::JogClose; jog = true; } }
  // ---- the dome's own safety rules (not in maintenance)
  bool low = in.vbat < cfg.vbat_low, dead = in.vbat < cfg.vbat_cutoff;
  auto_ = false;
  if (!in.maint && st_ != ShutterState::Closed && st_ != ShutterState::Error && !dead && (rain_ || !link || low)) {
    if (dir_ >= 0) cmd = ShutterCmd::Close;          // also reverses an opening shutter
    auto_ = true;
  }
  if (estop || in.estop) { cmd = ShutterCmd::Stop; }
  if ((rain_ || low) && (cmd == ShutterCmd::Open || cmd == ShutterCmd::JogOpen)) cmd = ShutterCmd::None;   // refuse to open
  // ---- state machine
  switch (cmd) {
    case ShutterCmd::Open: if (!in.lim_open) { dir_ = +1; st_ = ShutterState::Opening; } break;
    case ShutterCmd::Close: if (!in.lim_closed) { dir_ = -1; st_ = ShutterState::Closing; } break;
    case ShutterCmd::JogOpen: if (!in.lim_open) { dir_ = +1; st_ = ShutterState::Opening; } break;
    case ShutterCmd::JogClose: if (!in.lim_closed) { dir_ = -1; st_ = ShutterState::Closing; } break;
    case ShutterCmd::Stop: dir_ = 0; st_ = ShutterState::Stopped; break;
    default: break;
  }
  if (jog) { jog_mode_ = true; jog_t_ = in.t; }
  else if (cmd == ShutterCmd::Open || cmd == ShutterCmd::Close || cmd == ShutterCmd::Stop) jog_mode_ = false;
  if (jog_mode_ && dir_ != 0 && ((in.t - jog_t_) > 0.6 || (in.maint && !in.pb_open && !in.pb_close))) { dir_ = 0; st_ = ShutterState::Stopped; jog_mode_ = false; }
  if (dir_ > 0 && in.lim_open) { dir_ = 0; st_ = ShutterState::Open; }
  if (dir_ < 0 && in.lim_closed) { dir_ = 0; st_ = ShutterState::Closed; }
  if (dir_ == 0 && st_ != ShutterState::Error) {
    if (in.lim_closed) st_ = ShutterState::Closed; else if (in.lim_open) st_ = ShutterState::Open; else if (st_ != ShutterState::Stopped) st_ = ShutterState::Stopped;
  }
  if (dead && dir_ != 0) { dir_ = 0; st_ = ShutterState::Error; }
  // ---- speed profile: slow near the ends (position known), soft start
  double want = 0;
  if (dir_ != 0) {
    double togo = dir_ > 0 ? cfg.travel_deg - pos_ : pos_;
    double mag = known_ ? clamp(togo / cfg.sh_slow_zone, cfg.sh_min_duty, 1.0) : 0.5;
    want = dir_ * mag;
  }
  duty_ = dir_ == 0 ? 0.0 : ramp(duty_, want, cfg.sh_ramp, dt);
  // ---- stall and over-current
  if (std::fabs(duty_) > 0.4 && in.enc_ok) {
    if (std::fabs(pos_ - last_pos_) > 0.05) { move_t_ = 0; last_pos_ = pos_; } else move_t_ += dt;
    if (move_t_ > cfg.sh_stall_s) { dir_ = 0; duty_ = 0; st_ = ShutterState::Error; flags_ |= DF_STALL; }
  } else move_t_ = 0;
  if (in.imot > cfg.imot_trip) { oc_t_ += dt; if (oc_t_ > 0.5) { dir_ = 0; duty_ = 0; st_ = ShutterState::Error; flags_ |= DF_OVERCURRENT; } } else oc_t_ = 0;
  if (cmd == ShutterCmd::Stop || cmd == ShutterCmd::Open || cmd == ShutterCmd::Close) { if (cmd != ShutterCmd::Stop) flags_ &= ~(DF_STALL | DF_OVERCURRENT); }
  o.duty = duty_; o.enable = dir_ != 0;
  // ---- status to the wall, 4 Hz
  uint16_t f = flags_ & (DF_STALL | DF_OVERCURRENT);
  if (in.lim_open) f |= DF_LIM_OPEN;
  if (in.lim_closed) f |= DF_LIM_CLOSED;
  if (in.maint) f |= DF_MAINT;
  if (low) f |= DF_LOW_BATT;
  if (!link) f |= DF_LINK_LOST;
  if (!known_) f |= DF_POS_UNKNOWN;
  if (auto_) f |= DF_AUTOCLOSE;
  if (in.charging) f |= DF_CHARGING;
  flags_ = f;
  if (in.t - last_send_ >= 0.25) {
    last_send_ = in.t; o.send = true;
    o.msg.seq = ++seq_; o.msg.state = (uint8_t)st_; o.msg.flags = f;
    o.msg.pos_cdeg = (int16_t)std::lround(clamp(pos_, -10, 120) * 100.0);
    o.msg.vbat_mv = (uint16_t)std::lround(in.vbat * 1000.0); o.msg.ibat_ma = (int16_t)std::lround(in.ibat * 1000.0);
    o.msg.imot_ma = (int16_t)std::lround(in.imot * 1000.0); seal(o.msg);
  }
  return o;
}

}  // namespace iubcore
