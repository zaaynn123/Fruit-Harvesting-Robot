# Autonomous Fruit-Harvesting Robot

[![firmware](https://github.com/zaaynn123/Fruit-Harvesting-Robot/actions/workflows/firmware.yml/badge.svg)](https://github.com/zaaynn123/Fruit-Harvesting-Robot/actions/workflows/firmware.yml)

An autonomous line-following robot that harvests ripe fruit from trees. The robot follows the black lines of the arena, finds each tree, checks the colour of the fruit with two colour sensors, sweeps only ripe fruit into its hopper, and tips the harvest out at the unloading bay.

<p align="center">
  <img src="docs/hd_harvesting.jpg" width="32%" alt="Robot beside a tree with harvested fruit in its hopper">
  <img src="docs/hd_arms.jpg" width="32%" alt="Robot with its harvesting arms raised">
  <img src="docs/hd_full_load.jpg" width="32%" alt="Robot with a full load of fruit at the unloading bay">
</p>

| Harvesting a tree | Unloading |
|---|---|
| ![Robot sweeping fruit from a tree into its hopper](docs/harvesting_tree.gif) | ![Robot tipping the fruit out at the unloading bay](docs/unloading.gif) |

*Shown at 2× and 1.5× speed. [Full video](docs/test_run.mp4).*

## The robot

| Subsystem | Design |
|---|---|
| Controller | Arduino Mega 2560 |
| Drive | DC gear motors on each side, driven by a custom dual H-bridge (TIP142/TIP147 Darlington transistors); differential steering |
| Line sensing | 5-sensor IR array at the front, plus one IR sensor on each side level with the wheels for stopping exactly on a junction |
| Fruit sensing | Two TCS3200 colour sensors, one facing each side of the tree |
| Tree docking | Two front contact switches; the robot squares up against the tree stand until both close |
| Harvesting | Two servo-driven arms that sweep fruit off the branches into a hopper on top, and flick it out at the bay |
| Chassis | Aluminium base, analysed in ANSYS (below) |

## Firmware

[`firmware/fruit_harvester`](firmware/fruit_harvester) is an Arduino sketch.

### Mission

The robot counts line junctions from the start. At the junctions that lead to a tree it:

1. stops centred on the junction, using the two side sensors,
2. turns onto the tree's branch line and drives up until both contact switches close,
3. reads both colour sensors: fruit is **ripe** when red is clearly stronger than green,
4. sweeps the arm on each side with ripe fruit, and leaves unripe fruit on the tree,
5. reverses to the junction, re-centres, and turns back onto the route.

After the third tree it reverses to the unloading bay, tips the fruit out and stops.

| Junction | Action |
|---|---|
| 1, 3 | drive straight through |
| 2 | tree 1: right turn, straight run, right turn; U-turn after harvesting |
| 4 | tree 2: two right turns; slow down for the rest of the run |
| 5 | tree 3, then unload and stop |

### Code structure

| File | Contents |
|---|---|
| `config.h` | Every pin, calibrated speed, timing and threshold in one place |
| `robot.h/.cpp` | Drive, line sensors, contact switches, arms; line following, turns, junction centring, tree docking |
| `colour.h/.cpp` | TCS3200 driver and the ripeness decision |
| `mission.h/.cpp` | Junction plan and arm decisions, as pure functions that are unit-tested |
| `fruit_harvester.ino` | The mission state machine |

**Safety:** every wait on a sensor (turning onto a line, centring, docking) gives up after 5 s. The robot then stops and switches off the H-bridge rather than driving on blindly. No H-bridge half ever has both of its inputs driven at once.

### Building

Open `firmware/fruit_harvester/fruit_harvester.ino` in the Arduino IDE, choose **Arduino Mega or Mega 2560**, and upload. The only library needed is **Servo**, which comes with the IDE.

Set `FRUIT_HARVESTER_DEBUG` to `1` in `config.h` to print each step on the serial monitor at 115200 baud.

### Tests

The firmware is tested on a PC, without the robot. The tests run the real sketch against a simulated arena in which turning finds the line, driving forward passes junctions, docking closes the switches, and each colour sensor reports ripe, unripe or nothing.

```sh
make -C firmware/test
```

The tests check:
- a full mission visits the three trees and finishes, in about 110 s of simulated time,
- only ripe fruit is swept,
- a disconnected colour sensor picks nothing,
- the robot unloads once and stays stopped,
- if a tree stand can never be reached, the robot stops and powers down its motors.

GitHub Actions runs these tests and compiles the sketch for the Mega on every push.

## Mechanical design

![Robot base, from the CAD model](docs/cad_base.png)

The chassis is an aluminium box frame, about 183 × 255 × 140 mm, with the wheels inside the frame. Its parts include side plates and the keys for the wheel and sprocket shafts.

The base was modelled in SolidWorks 2021 and is provided as IGES files, which open in any CAD program (SolidWorks, Fusion, FreeCAD, Onshape and others).

- `cad/robot_base.igs`: the complete base as one IGES file, which opens in any CAD program.
- `cad/robot_base_analysis_model.igs`: the simplified model used for the analysis.

### Structural analysis (ANSYS Mechanical)

![Von Mises stress and deformation of the base](docs/ansys_base_results.png)

A static structural analysis of the base, with the load of the robot's components applied:

| | |
|---|---|
| Model | 41 bodies, 74 contacts, 205,645 nodes, 122,531 elements |
| Material | Aluminium alloy |
| Loads | Three distributed forces from the robot's components, with fixed supports |
| Maximum deformation | **0.056 mm** |
| Maximum von Mises stress | **72.7 MPa**, at one point on a shaft mount; 99.9 % of the model stays below 31 MPa |

The peak is very local and typical of a sharp edge where two bodies meet. Even so, it is well below the yield strength of common aluminium alloys (about 250–280 MPa), a safety factor of roughly 3.5. Under normal load the base flexes by less than a tenth of a millimetre, so the line sensors stay at a constant height above the floor.

The ANSYS Workbench project is not included, because its result file (200 MB) exceeds GitHub's file size limit.

## Electronics

`hardware/h-bridge/dual_h_bridge.pdsprj` is the dual H-bridge motor driver, as a Proteus 8 schematic with simulation (Proteus 8.10 or newer).

- Each bridge is built from TIP142 (NPN) and TIP147 (PNP) Darlington power transistors, with 1N4007 flyback diodes across the switches.
- A 7408 AND gate conditions the direction and PWM inputs.
- Logic-state inputs and two motor models are included, so the circuit can be run in the Proteus simulator: switch the inputs and watch each motor turn in either direction.

## Repository layout

```
firmware/fruit_harvester/   Arduino sketch
firmware/test/              host tests (PC)
cad/                        IGES models of the base
hardware/h-bridge/          motor driver schematic and simulation (Proteus)
docs/                       video, GIFs and result images
```
