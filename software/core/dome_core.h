// IUB CORE dome control logic, shared by both ESP32 boards, the host tests and the simulator.
// Plain C++17, no Arduino or ESP-IDF headers: the firmware does the pin I/O and calls update() every 10 ms.
//
//   WallController   runs on board A1 (WB-1) in the wall control box: dome rotation (three drive units on one
//                    PWM), home and park, charging relay, rain, E-stop chain, key switch, local buttons, the
//                    ASCOM Alpaca dome commands, and the radio link to the dome.
//   ShutterController runs on board A2 (DB-1) on the dome: the shutter drive, its position (AS5600 + halls +
//                    limits), battery, and the dome's own safety rules (it closes by itself on rain, lost
//                    link or low battery, even if the wall controller is dead).
#pragma once
#include <cstdint>
#include <cstddef>

namespace iubcore {

// ------------------------------------------------------------------ radio messages (ESP-NOW, 4 Hz each way)
enum class ShutterCmd : uint8_t { None = 0, Open = 1, Close = 2, Stop = 3, JogOpen = 4, JogClose = 5 };
enum class ShutterState : uint8_t { Open = 0, Closed = 1, Opening = 2, Closing = 3, Error = 4, Stopped = 5 };   // 0-4 as ASCOM

enum WallFlags : uint8_t { WF_RAIN = 1, WF_ESTOP = 2, WF_KEY_OFF = 4, WF_PARKED = 8 };
enum DomeFlags : uint16_t {
  DF_LIM_OPEN = 1, DF_LIM_CLOSED = 2, DF_MAINT = 4, DF_LOW_BATT = 8, DF_LINK_LOST = 16, DF_STALL = 32,
  DF_OVERCURRENT = 64, DF_POS_UNKNOWN = 128, DF_AUTOCLOSE = 256, DF_CHARGING = 512 };

struct WallToDome {            // 12 bytes
  uint32_t seq;
  uint8_t  cmd;                // ShutterCmd; acted on when seq changes (jog commands repeat while held)
  uint8_t  flags;              // WallFlags
  uint16_t reserved;
  uint32_t crc;
};
struct DomeToWall {            // 20 bytes
  uint32_t seq;
  uint8_t  state;              // ShutterState
  uint8_t  pad;
  uint16_t flags;              // DomeFlags
  int16_t  pos_cdeg;           // lower-panel travel, 0.01 deg (0 = closed, 10422 = open)
  uint16_t vbat_mv;
  int16_t  ibat_ma;            // + = discharging
  int16_t  imot_ma;
  uint32_t crc;
};
uint32_t crc32(const void* data, size_t n);
void seal(WallToDome& m);
void seal(DomeToWall& m);
bool valid(const WallToDome& m);
bool valid(const DomeToWall& m);

// ------------------------------------------------------------------ geometry and tuning (rev C model)
struct Config {
  // azimuth
  double az_counts_per_rev = 99692.3;  // 600 PPR quadrature encoder on a 13T idler in the 540-link ring chain
  // Coded index magnets (rev C): four magnet strips of different lengths on the ring, read by the one hall sensor.
  // The strip's length (in encoder counts) says which one passed; its centre gives the true slit azimuth.
  // index_az is learned: training sets the spacing, the true-north calibration sets the anchor.
  static constexpr int N_INDEX = 4;
  double index_az[N_INDEX] = {164.0, 256.3, 345.7, 72.9};   // slit azimuth (true) when strip k's centre is at the sensor
  double index_len[N_INDEX] = {0.4, 0.8, 1.2, 1.6};         // strip lengths, deg of ring (10 mm magnets: 2, 4, 6, 8 of them)
  double index_tol = 0.19;             // deg: a measured length must be this close to a strip's length
  double sensor_lag_deg = 0.0;         // half the CW/CCW centre difference (learned by training)
  double drift_warn = 0.15;            // deg: correct and log
  double drift_alarm = 1.0;            // deg: correct, log and raise an alarm (chain jumped a tooth?)
  double home_az = 164.0;              // = index_az[0]; kept for the screen
  double park_az = 0.0;                // charging contacts meet at this slit azimuth
  double az_tol = 0.3;                 // deg: arrived
  double az_full_speed = 4.0;          // deg/s at duty 1
  double az_slow_zone = 6.0;           // deg: ramp down inside this
  double az_min_duty = 0.25;
  double az_fine_tol = 0.04;           // deg: arrived, for moves under 2 deg (centring the slit by hand, slaving trims)
  double az_fine_duty = 0.10;          // creep for those (about 0.25 deg/s)
  double az_ramp = 0.5;                // duty per second (2 s soft start)
  double az_home_duty = 0.35;
  double az_stall_s = 3.0;             // no movement this long at duty > 0.4 -> stalled
  double az_unit_fault_amps = 5.0;     // summed driver current (3 units) while moving at speed: normal ~3.3 A, one unit dead ~6.8 A
  double rain_holdoff_s = 600.0;       // after rain stops, wait this long before allowing open
  double link_timeout_s = 10.0;        // wall: dome silent this long -> link lost
  bool   park_on_rain = true;
  // shutter
  double travel_deg = 104.222;         // lower-panel travel closed -> open (upper panel moves half)
  double deg_per_shaft_turn = 8.678;   // 13T x 12.7 mm = 165.1 mm of chain at r 1 090 mm
  double sh_full_speed = 2.08;         // deg/s at duty 1 (104 deg in 50 s)
  double sh_slow_zone = 5.0;
  double sh_min_duty = 0.30;
  double sh_ramp = 0.8;
  double hall_a_deg = 30.0, hall_b_deg = 60.0;
  double dome_link_timeout_s = 60.0;   // dome: wall silent this long -> close by itself
  double vbat_low = 24.0;              // close, refuse to open
  double vbat_cutoff = 21.0;           // stop everything (protect the cells)
  double imot_trip = 9.0;              // A, 0.5 s
  double sh_stall_s = 3.0;
};

// ------------------------------------------------------------------ wall controller (board A1)
enum class KeyMode : uint8_t { Off = 0, Local = 1, Remote = 2 };
enum class AzState : uint8_t { Idle = 0, Slewing = 1, Homing = 2, Parking = 3, Jogging = 4, Stopped = 5, Fault = 6, Training = 7, LearnPark = 8 };

struct WallIn {
  double  t = 0;               // s, monotonic
  int64_t enc = 0;             // ring encoder count (signed, quadrature)
  bool home = false;           // home sensor active
  bool key_local = false;      // J8-1 (S1 33-34)
  bool k1_on = false;          // J8-8 (K1 21-24): motor power is on
  bool estop_ok = true;        // J8-7 (S0 + S10 21-22 in series)
  bool pb_open = false, pb_close = false, pb_left = false, pb_right = false, pb_park = false;
  double drive_amps = 0;       // summed IS of the three BTS7960 drivers, converted
  bool rain = false;           // RG-15 says rain
  bool rain_ok = true;         // RG-15 answering
  bool dome_msg = false;       // a valid DomeToWall arrived this cycle
  DomeToWall dome{};
};
struct WallOut {
  double az_duty = 0;          // -1..+1, + = azimuth increasing (clockwise from above)
  bool drive_enable = false;   // R_EN/L_EN of all three drivers
  bool k2_charge = false;      // charge relay (park contacts live)
  bool fault_lamp = false;     // H3
  bool send = false;           // send `msg` now
  WallToDome msg{};
};
struct LogLine { double t; char text[72]; };
struct IndexPass { int k; int dir; double center; double len_deg; };
struct TrainResult {
  bool running = false, done = false, ok = false;
  double progress = 0;                 // 0..1
  double cpr_old = 0, cpr_cw = 0, cpr_ccw = 0, cpr = 0;
  double az_old[Config::N_INDEX] = {}, az_new[Config::N_INDEX] = {}, len_meas[Config::N_INDEX] = {}, lag_deg = 0;
  int passes = 0;
  char msg[96] = "";
};
struct ParkLearn { bool running = false, done = false, ok = false; double a0 = 0, a1 = 0, from = 0; char msg[80] = ""; };

class WallController {
 public:
  explicit WallController(const Config& c = Config()) : cfg(c) {}
  WallOut update(const WallIn& in);
  // ASCOM Alpaca dome commands (REMOTE only). Return false + reason if refused.
  bool slewToAzimuth(double az, const char** why = nullptr);
  bool abortSlew();
  bool findHome(const char** why = nullptr);
  bool park(const char** why = nullptr);
  bool setPark();
  bool startTraining(const char** why = nullptr);
  bool learnPark(const char** why = nullptr);
  bool syncToAzimuth(double az, const char** why = nullptr);
  bool openShutter(const char** why = nullptr);
  bool closeShutter(const char** why = nullptr);
  // state for the API / UI
  double azimuth() const { return az_; }
  bool azKnown() const { return az_known_; }
  bool slewing() const { return st_ == AzState::Slewing || st_ == AzState::Homing || st_ == AzState::Parking || st_ == AzState::Jogging || st_ == AzState::Training || st_ == AzState::LearnPark; }
  bool atHome() const { return home_now_; }
  bool atPark() const;
  AzState azState() const { return st_; }
  KeyMode keyMode() const { return key_; }
  double target() const { return target_; }
  ShutterState shutter() const;
  double shutterPos() const { return dome_.pos_cdeg / 100.0; }
  bool linkOk() const { return link_ok_; }
  bool rainLatched() const { return rain_latch_; }
  bool estop() const { return estop_; }
  bool unitFault() const { return unit_fault_; }
  const DomeToWall& dome() const { return dome_; }
  double azSpeed() const { return speed_; }
  const LogLine* log(int& n) const { n = nlog_; return log_; }
  const TrainResult& training() const { return tr_; }
  const ParkLearn& parkLearn() const { return pl_; }
  int lastIndex() const { return last_k_; }
  double lastIndexErr() const { return last_err_; }
  double lastIndexT() const { return last_idx_t_; }
  bool driftAlarm() const { return drift_alarm_; }
  int indexSeen(int k) const { return seen_[k]; }
  void forgetAzimuth() { az_known_ = false; }
  void clearDriftAlarm() { drift_alarm_ = false; }
  Config cfg;
 private:
  void say(double t, const char* s);
  bool remoteAllowed(const char** why) const;
  double az_ = 0, target_ = 0, speed_ = 0, duty_ = 0, last_t_ = -1, last_az_t_ = 0, last_enc_az_ = 0;
  int64_t enc0_ = 0; bool az_known_ = false, home_now_ = false, home_prev_ = false;
  AzState st_ = AzState::Idle; KeyMode key_ = KeyMode::Off;
  bool estop_ = false, rain_latch_ = false, link_ok_ = false, unit_fault_ = false, stalled_ = false;
  double rain_clear_t_ = -1e9, last_dome_t_ = -1e9, move_t_ = 0, fault_t_ = 0;
  DomeToWall dome_{};
  ShutterCmd pending_ = ShutterCmd::None, last_cmd_ = ShutterCmd::None; uint32_t seq_ = 0; double last_send_ = -1, last_cmd_t_ = -1e9;
  bool prev_pb_open_ = false, prev_pb_close_ = false, prev_pb_park_ = false, park_after_close_ = false;
  LogLine log_[24]; int nlog_ = 0;
  // index-strip tracking
  bool idx_in_ = false; int idx_dir_ = 0; int64_t idx_rise_ = 0; bool idx_found_since_home_ = false;
  int last_k_ = -1; double last_err_ = 0, last_idx_t_ = -1; bool drift_alarm_ = false; int seen_[Config::N_INDEX] = {};
  void onIndex(const WallIn& in, int k, double center_counts);
  // training
  TrainResult tr_; IndexPass passes_[48]; int npass_ = 0; int tr_phase_ = 0; int64_t tr_start_ = 0;
  void finishTraining(double t);
  bool fine_ = false;
  ParkLearn pl_; int pl_stage_ = 0, pl_n_ = 0; bool pl_on_ = false; double pl_e_[4] = {}; int64_t last_enc_ = 0; double train_t0_ = 0;
};

// ------------------------------------------------------------------ shutter controller (board A2)
struct DomeIn {
  double t = 0;
  double enc_deg = 0;          // AS5600 raw angle on the left rear half shaft, 0..360
  bool enc_ok = true;
  bool lim_open = false;       // R_EN read-back low: S2 open
  bool lim_closed = false;     // L_EN read-back low: S3 open
  bool hall_a = false, hall_b = false;   // magnet on the lower arm at 30 / 60 deg
  bool maint = false;          // maintenance switch: radio and auto-close ignored, local buttons only
  bool estop = false;          // dome E-stop S11 pressed (both enable read-backs low while EN_OUT is high)
  bool pb_open = false, pb_close = false;
  double vbat = 26.4, ibat = 0, imot = 0;
  bool charging = false;       // park shoes live (seen as negative ibat)
  bool wall_msg = false;
  WallToDome wall{};
};
struct DomeOut {
  double duty = 0;             // + = open (RPWM), - = close (LPWM)
  bool enable = false;         // EN_OUT (through the limit switches and the dome E-stop S11)
  bool send = false;
  DomeToWall msg{};
};

class ShutterController {
 public:
  explicit ShutterController(const Config& c = Config()) : cfg(c) {}
  DomeOut update(const DomeIn& in);
  ShutterState state() const { return st_; }
  double pos() const { return pos_; }
  bool posKnown() const { return known_; }
  uint16_t flags() const { return flags_; }
  void restore(double pos_deg) { pos_ = pos_deg; known_ = true; }   // from NVS after a reset (halls/limits confirm it)
  Config cfg;
 private:
  ShutterState st_ = ShutterState::Stopped;
  double pos_ = 0, duty_ = 0, last_t_ = -1, last_enc_ = -1, last_wall_t_ = -1e9, move_t_ = 0, oc_t_ = 0, last_send_ = -1;
  int dir_ = 0; bool known_ = false, hall_a_prev_ = false, hall_b_prev_ = false;
  uint32_t last_seq_ = 0, seq_ = 0; uint16_t flags_ = 0; bool rain_ = false, auto_ = false, jog_mode_ = false;
  double jog_t_ = -1e9, last_pos_ = 0;
};

double wrap360(double a);
double wrap180(double a);

}  // namespace iubcore
