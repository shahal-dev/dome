# IUB CORE dome software

Firmware for the two controller boards, the dome console (control, telescope slaving, true north, training, the
direction sensor), an ASCOM Alpaca dome interface, and a simulator that runs the same control code against a model of the
dome and a telescope. It lives in this repo for now and can move to its own later; the console uses CRITO's colours and
layout so it can become a CRITO tab (nothing has been added to the CRITO repo).

```
software/
  core/dome_core.h, .cpp     all control logic (both boards), plain C++17, no hardware calls
  firmware/wall/             board A1 (WB-1) in the wall control box: rotation, rain, E-stops, key, Alpaca, web screen
  firmware/dome/             board A2 (DB-1) on the dome: shutter, battery, the dome's own safety rules
  ui/console.html            the dome console (the dome service serves it on http://localhost:11111)
  ui/index.html              the wall board's own small control screen (also at /controller)
  sim/domesim.cpp            physical model of the dome + the real control code, as a library
  sim/sky.py                 sky, telescope geometry, slaving, true-north fitting (standard library only)
  sim/server.py              the dome service: console, slaving, calibration, Alpaca Dome 0 (+ a simulated Telescope 0)
  tests/test_scenarios.cpp   12 closed-loop scenarios, 48 checks
```

## Try it without hardware

Needs a C++ compiler and Python 3 (standard library only).

```
cd software
make test          # builds and runs the scenario tests: expect "48 passed, 0 failed"
make run           # starts the dome service with the simulator; open http://localhost:11111
```

The simulator starts the dome **as built**: true north 2.85° off what the drawings say, the chain 0.21 % longer than
drawn, the magnet strips up to 0.7° from their drawn places, and a small hall-sensor lag. Go through the Training page
in order (find azimuth, train, true north, learn park) and watch the Simulator page's error column go to zero.
`python3 sim/server.py --speed 30` runs everything 30x faster (the 11-minute training takes 22 s).

The Simulator page makes it rain, cuts the radio link, presses either E-stop, turns the key, kills a drive unit,
makes the chain jump a tooth, cuts the power, and sets the sky clock to tonight or to noon.

Any ASCOM Alpaca client (CRITO, NINA, ASCOM Remote, `alpyca`) finds it by Alpaca discovery as **Dome 0**
(with slaving: `Slaved = true` hands the dome to the service). The simulated mount is **Telescope 0** on the same port.

With real hardware the same service runs on the observatory PC:

```
python3 sim/server.py --dome http://iubcore-dome.local --telescope http://<CRITO or ASCOM Remote host>:<port>/0
```

It reads the mount (RA, Dec, pier side) over Alpaca, moves the dome, and keeps the calibration sightings; the wall
controller keeps what was learned (counts per turn, strip map, north, park) in its own flash.

## Direction sensor, training, true north, slaving

- **Direction sensor.** Four strips of N52 magnets, 8, 16, 24 and 32 mm long (0.4°, 0.8°, 1.2°, 1.6° of the ring),
  about 90° apart on the dome skirt, pass the one hall switch on the wall curb (HOME, GPIO 14). The controller measures
  each strip's length in encoder counts to tell which one it is, and uses its middle as the exact position, in either
  direction. After a power cut the dome knows its true azimuth after at most 90° of turning. Every pass checks the
  encoder: under 0.15° it corrects silently, over 1° it raises a drift alarm (the chain jumped a tooth).
- **Training** (`iub:train`, about 11 minutes): two turns each way. Measures counts per real turn, the strip map and
  the hall lag. Run at setup, after chain work, and every few months.
- **True north**: 3-4 sightings of stars (centred by eye, or the more precise slit-edge method), of the sun's patch of
  light through the slit, or of a surveyed landmark. The service fits one correction and syncs the dome; the strip map
  moves with it, so from then on every power-up is in true azimuth.
- **Park learning** (`iub:learnpark`): creeps across the charging shoes both ways and parks on their middle.
- **Slaving**: the slit azimuth comes from the EQ8-R's real geometry (axes crossing at the dome centre, tube 416 mm off
  the axes), not from the telescope's azimuth; the two differ by up to tens of degrees. The dome moves when the slit is
  more than the deadband off the beam, or when any of the 356 mm beam would be clipped, and aims ahead by half the
  look-ahead time. It follows meridian flips and goes ahead of the mount during slews.

## Build and load the firmware

Install [PlatformIO](https://platformio.org) (`pip install platformio`). Both projects build as they are (checked
28 Dec 2026: wall uses 69 % of flash, dome 59 %).

1. Edit `firmware/wall/src/site_config.h` (Wi-Fi name and password, the dome board's MAC address) and
   `firmware/dome/src/site_config.h` (the wall board's MAC address). Each board prints its own MAC on the serial port
   at start-up, so flash both once, read the MACs, fill them in and flash again.
2. Connect a 3.3 V USB-serial adapter to TP1 (TX0), TP2 (RX0) and GND. Hold BOOT (SW2) while powering up.
3. `cd firmware/wall && pio run -t upload && pio run -t uploadfs` (the second command loads the control screen).
4. `cd firmware/dome && pio run -t upload`.
5. Open `http://iubcore-dome.local/` (or the board's IP address) on any phone or PC on the observatory network.

## What the code does

**Wall controller (A1)**

- Three drive units on one PWM, ring encoder, coded index strips, training, park learning.
- Learned values (counts per turn, strip map, hall lag, north, park) saved to flash when they change.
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
12. As built: find azimuth from the nearest strip, train, true-north sync, 0.1° nudge, park learning, a chain jump
    (drift alarm and correction), and a power cut (true azimuth back within 45 s).

All 48 checks pass. The dome service was also run through the whole setup on the simulator: after training, four star
sightings and one sun sighting, the controller's azimuth was within 0.1° of the truth and the 356 mm beam was 100 %
clear while slaved. The firmware compiles for the ESP32, but it has **not run on the real boards yet**. Commission it as section 8 of the build manual says, with the motors' chains off first.
