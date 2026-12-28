# IUB CORE dome software

Firmware for the two controller boards, the control screen, an ASCOM Alpaca dome interface, and a simulator that runs
the same control code against a model of the dome. It lives in this repo for now and can move to its own later.

```
software/
  core/dome_core.h, .cpp     all control logic (both boards), plain C++17, no hardware calls
  firmware/wall/             board A1 (WB-1) in the wall control box: rotation, rain, E-stops, key, Alpaca, web screen
  firmware/dome/             board A2 (DB-1) on the dome: shutter, battery, the dome's own safety rules
  ui/index.html              the control screen (served by the wall board, or by the simulator)
  sim/domesim.cpp            physical model of the dome + the real control code, as a library
  sim/server.py              simulator server: control screen + Alpaca API on http://localhost:11111
  tests/test_scenarios.cpp   11 closed-loop scenarios, 32 checks
```

## Try it without hardware

Needs a C++ compiler and Python 3 (standard library only).

```
cd software
make test          # builds and runs the scenario tests: expect "32 passed, 0 failed"
make run           # starts the simulator; open http://localhost:11111
```

The simulator panel on the screen lets you make it rain, cut the radio link, press either E-stop, turn the key,
kill one of the three drive units, or flatten the battery, and watch what the control code does. The clock can run
10x or 30x faster.

Any ASCOM Alpaca client (CRITO, NINA, ASCOM Remote, `alpyca`) finds it by Alpaca discovery as **Dome 0**.

## Build and load the firmware

Install [PlatformIO](https://platformio.org) (`pip install platformio`). Both projects build as they are (checked
28 Dec 2026: wall uses 68 % of flash, dome 59 %).

1. Edit `firmware/wall/src/site_config.h` (Wi-Fi name and password, the dome board's MAC address) and
   `firmware/dome/src/site_config.h` (the wall board's MAC address). Each board prints its own MAC on the serial port
   at start-up, so flash both once, read the MACs, fill them in and flash again.
2. Connect a 3.3 V USB-serial adapter to TP1 (TX0), TP2 (RX0) and GND. Hold BOOT (SW2) while powering up.
3. `cd firmware/wall && pio run -t upload && pio run -t uploadfs` (the second command loads the control screen).
4. `cd firmware/dome && pio run -t upload`.
5. Open `http://iubcore-dome.local/` (or the board's IP address) on any phone or PC on the observatory network.

## What the code does

**Wall controller (A1)**

- Three drive units on one PWM, ring encoder, home sensor and park.
- Charge relay on only when parked.
- Rain sensor (a silent sensor counts as rain).
- Box and CASSA-room E-stops, the door key switch, and hold-to-run buttons in LOCAL.
- Alpaca commands only in REMOTE.
- Detects a stalled dome and a dead drive unit. A dead unit shows as high current at full speed; the slip clutches let the other two carry on.
- Closes the shutter and parks on rain. The shutter may open again only 10 minutes after the last rain.

**Dome controller (A2)**

- Shutter position comes from an AS5600 on the half shaft. It is re-zeroed by the 30° and 60° hall switches and the limit switches, and saved to flash when the shutter stops.
- Slows down near the ends.
- Stall and over-current trips.
- Closes **by itself** on rain, on 60 s without a message from the wall, or on a battery below 24.0 V. This works even if the wall board, the PC and the network are all dead.
- The maintenance switch blocks the radio and auto-close and leaves only the local buttons.
- The dome E-stop (S11) cuts both driver enables in hardware.

**Radio:** ESP-NOW, 4 messages a second each way, CRC-checked. Commands are repeated for 2 s, so one lost packet
does not lose a command.

## Tested here (28 Dec 2026)

`make test` runs these scenarios against the model:

1. Find home, then slew the short way round.
2. Open and close the shutter from the PC.
3. Rain while open: close and park.
4. Radio link lost while open.
5. Low dome battery.
6. E-stop while moving: no restart on release.
7. Key switch modes.
8. One drive unit dies mid-slew.
9. Shutter encoder slip: the halls correct it.
10. Wall board dead and rain.
11. Jammed dome.

All 32 checks pass. The firmware compiles for the ESP32, but it has **not run on the real boards yet**. Commission it as section 8 of the build manual says, with the motors' chains off first.
