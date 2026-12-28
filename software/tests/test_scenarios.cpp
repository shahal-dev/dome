// Closed-loop tests: the real controller code against the dome model.  Build and run:
//   g++ -std=c++17 -O2 -I.. ../core/dome_core.cpp test_scenarios.cpp -o test_scenarios && ./test_scenarios
#include "../sim/domesim.cpp"
#include <cstdio>
#include <functional>
#include <vector>

static int fails = 0, passes = 0;
static void check(bool ok, const char* what) { std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what); ok ? ++passes : ++fails; }
static double run_until(Sim& s, std::function<bool()> done, double tmax) {
  double t0 = s.t; while (s.t - t0 < tmax) { s.step(0.01); if (done()) return s.t - t0; } return -1;
}
static void home_and_close(Sim& s) {
  const char* w; run_until(s, [&] { return s.wall.linkOk(); }, 2); s.wall.findHome(&w); run_until(s, [&] { return s.wall.azKnown() && !s.wall.slewing(); }, 200);
  s.wall.closeShutter(&w); run_until(s, [&] { return s.wall.shutter() == ShutterState::Closed; }, 120);
}

int main() {
  const char* w = nullptr;
  { std::puts("1. Find home, then slew the short way round");
    Sim s; s.step(0.01); run_until(s, [&] { return s.wall.linkOk(); }, 2);
    check(!s.wall.slewToAzimuth(90, &w), "slew refused before the azimuth is known");
    home_and_close(s);
    check(s.wall.azKnown() && std::fabs(wrap180(s.wall.azimuth() - s.az)) < 0.05, "home sets the azimuth (error < 0.05 deg)");
    s.wall.slewToAzimuth(10, &w); run_until(s, [&] { return !s.wall.slewing(); }, 200);
    s.wall.slewToAzimuth(350, &w);
    double minaz = 1e9, maxaz = -1e9;
    double tt = run_until(s, [&] { double a = wrap180(s.az); minaz = std::fmin(minaz, a); maxaz = std::fmax(maxaz, a); return !s.wall.slewing(); }, 200);
    check(maxaz < 10.5 && minaz > -10.6, "10 -> 350 deg goes through 0 (20 deg), not the long way");
    check(tt > 0 && tt < 12, "20 deg slew finishes in under 12 s");
    check(std::fabs(wrap180(s.az - 350)) < 0.4, "stops within 0.4 deg of the target");
  }
  { std::puts("2. Open and close the shutter from the PC");
    Sim s; home_and_close(s);
    s.wall.openShutter(&w);
    double t = run_until(s, [&] { return s.wall.shutter() == ShutterState::Open; }, 120);
    check(t > 45 && t < 75, "opens in 45-75 s");
    check(std::fabs(s.wall.shutterPos() - 104.22) < 0.5, "reported position 104.2 deg at the open limit");
    s.wall.closeShutter(&w);
    t = run_until(s, [&] { return s.wall.shutter() == ShutterState::Closed; }, 120);
    check(t > 0, "closes");
  }
  { std::puts("3. Rain while open: shutter closes and the dome parks");
    Sim s; home_and_close(s); s.wall.slewToAzimuth(200, &w); s.wall.openShutter(&w);
    run_until(s, [&] { return s.wall.shutter() == ShutterState::Open && !s.wall.slewing(); }, 150);
    s.rain = true;
    double t = run_until(s, [&] { return s.wall.shutter() == ShutterState::Closed; }, 120);
    check(t > 0 && t < 70, "closed within 70 s of the first drop");
    run_until(s, [&] { return s.wall.atPark(); }, 120);
    check(s.wall.atPark(), "dome parked");
    run_until(s, [&] { return s.wo.k2_charge; }, 5);
    check(s.wo.k2_charge, "charge relay on once parked");
    s.rain = false; s.step(0.01);
    check(!s.wall.openShutter(&w), "open refused straight after rain");
    run_until(s, [] { return false; }, 601);
    check(s.wall.openShutter(&w), "open allowed 10 min after rain");
  }
  { std::puts("4. Radio link lost while open: the dome closes by itself");
    Sim s; home_and_close(s); s.wall.openShutter(&w);
    run_until(s, [&] { return s.wall.shutter() == ShutterState::Open; }, 120);
    s.link_up = false;
    double t = run_until(s, [&] { return s.sh < 0.05; }, 200);
    check(t > 59 && t < 130, "dome closes 60 s after the last message, plus travel");
    check(s.wall.shutter() == ShutterState::Error, "wall reports the shutter state as unknown (error)");
    s.link_up = true; run_until(s, [&] { return s.wall.linkOk(); }, 3);
    check(s.wall.shutter() == ShutterState::Closed, "link back: wall sees it closed");
  }
  { std::puts("5. Low dome battery");
    Sim s; home_and_close(s); s.soc = 0.06; s.step(0.5);
    run_until(s, [] { return false; }, 1);
    check(!s.wall.openShutter(&w), "open refused: dome battery low");
    s.wall.openShutter(&w); run_until(s, [] { return false; }, 10);
    check(s.sh < 0.1, "shutter will not open on a low battery");
  }
  { std::puts("6. E-stop while slewing and while the shutter moves");
    Sim s; home_and_close(s); s.wall.slewToAzimuth(wrap360(s.az + 90), &w); s.wall.openShutter(&w);
    run_until(s, [] { return false; }, 8);
    double az0 = s.az, sh0 = s.sh; s.estop_room = true;
    run_until(s, [] { return false; }, 3);
    check(std::fabs(s.w) < 0.01 && std::fabs(wrap180(s.az - az0)) < 1.5, "rotation stops within 1.5 deg (hardware: K1 drops)");
    check(std::fabs(s.sh - sh0) < 1.5 && std::fabs(s.shv) < 0.01, "shutter stops (radio stop flag)");
    s.estop_room = false; run_until(s, [] { return false; }, 5);
    check(std::fabs(s.w) < 0.01 && std::fabs(s.shv) < 0.01, "nothing restarts when the E-stop is released");
    check(!s.wall.estop(), "E-stop clears");
  }
  { std::puts("7. Key switch");
    Sim s; home_and_close(s); s.key = 0; s.step(0.01);
    check(!s.wall.slewToAzimuth(100, &w), "OFF: PC commands refused");
    s.key = 1; s.step(0.01);
    check(!s.wall.openShutter(&w), "LOCAL: PC commands refused");
    double a0 = s.az; s.pb_right = true; run_until(s, [] { return false; }, 4); double a1 = s.az;
    s.pb_right = false; run_until(s, [] { return false; }, 2);
    check(wrap180(a1 - a0) > 3.0 && s.w == 0, "LOCAL: RIGHT button turns the dome while held and stops on release");
    s.pb_open = true; run_until(s, [] { return false; }, 6); double h = s.sh;
    s.pb_open = false; run_until(s, [] { return false; }, 2);
    check(h > 2 && std::fabs(s.shv) < 0.05, "LOCAL: OPEN button jogs the shutter, stops on release");
  }
  { std::puts("8. One of the three drive units dies during a slew");
    Sim s; home_and_close(s); s.wall.slewToAzimuth(wrap360(s.az + 120), &w);
    run_until(s, [] { return false; }, 6); s.unit_alive[1] = false;
    double t = run_until(s, [&] { return !s.wall.slewing(); }, 120);
    check(t > 0, "slew still completes on two units");
    check(s.wall.unitFault(), "controller flags a drive-unit fault (high current at full speed)");
    s.wall.slewToAzimuth(wrap360(s.az - 60), &w); t = run_until(s, [&] { return !s.wall.slewing(); }, 120);
    check(t > 0 && t < 25, "next 60 deg slew in under 25 s");
  }
  { std::puts("9. Shutter encoder slips 3 deg: halls re-zero it");
    Sim s; home_and_close(s); s.wall.openShutter(&w);
    run_until(s, [&] { return s.sh > 20; }, 60); s.enc_drift = -3.0;
    run_until(s, [&] { return s.sh > 32; }, 60);
    double err = std::fabs(s.dome.pos() - s.sh);
    check(err < 0.5, "position error < 0.5 deg after passing the 30 deg hall");
  }
  { std::puts("10. Wall controller dead (no messages) and rain: dome still closes");
    Sim s; home_and_close(s); s.wall.openShutter(&w);
    run_until(s, [&] { return s.wall.shutter() == ShutterState::Open; }, 120);
    s.link_up = false; s.rain = true;
    double t = run_until(s, [&] { return s.sh < 0.05; }, 200);
    check(t > 0, "closes on lost link alone");
  }
  { std::puts("11. Stalled dome (jammed) stops the drives");
    Sim s; home_and_close(s); for (bool& a : s.unit_alive) a = true;
    s.wall.slewToAzimuth(wrap360(s.az + 90), &w); run_until(s, [] { return false; }, 3);
    s.unit_alive[0] = s.unit_alive[1] = s.unit_alive[2] = false;    // all three seized = jam
    run_until(s, [] { return false; }, 8);
    check(s.wall.azState() == AzState::Fault && s.wo.az_duty == 0, "stall detected, duty 0");
  }
  std::printf("\n%d passed, %d failed\n", passes, fails);
  return fails ? 1 : 0;
}
