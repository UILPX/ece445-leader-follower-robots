# Leader–Follower Robots

**University of Illinois Urbana-Champaign · ECE 445 Senior Design · Fall 2026 · Team 55**

Two differential-drive robots take turns following each other. A front camera tracks AprilTags on the leader. When a tag leaves view, the follower uses wheel travel and four ultra-wideband (UWB) radio links to estimate the leader’s position. Two front time-of-flight sensors measure clearance during the final approach.

| Assembled vehicle | Controller installed between the drive wheels |
| :---: | :---: |
| ![Assembled robot with a front sensor opening and a side AprilTag](docs/images/assembled-robot.webp) | ![Populated four-layer controller PCB in the chassis](docs/images/controller-board.webp) |

## Electrical design and bring-up

**Xiuping Liu** designed the four-layer controller PCB and carried out the sensor selection, integration and testing. GPS coverage indoors and under obstructions was a concern, and lidar cost ruled it out for this build. The implemented system combines UART-connected UWB radios, a forward camera, wheel encoders and short-range ToF sensors.

| Design files | What to look for |
| --- | --- |
| [Schematic](hardware/drawings/Schematic.pdf) · [PCB layers](hardware/drawings/PCB_Layers.pdf) · [Editable KiCad project](hardware/pcb/Robot_V1.kicad_pro) | ESP32-S3, two DRV8874 motor channels, encoder inputs, sensor interfaces and test connections |
| [Bill of materials](hardware/pcb/BOM.csv) · [GPIO assignments](hardware/pcb/GPIO.csv) | Component references, package choices and signal mapping |
| [M13 chassis assembly (STEP)](hardware/chassis/M13_assembly.step) · [Printable parts](hardware/chassis) | Motor, PCB and UWB mounting geometry |
| [Mainboard firmware](firmware/esp32bot) · [Camera firmware](firmware/esp32cam) · [UWB processing](controls/convoy_uwb.py) | UART range parsing, encoder feedback, camera streaming and cross-car range fitting |

**Tracing a dead motor output.** Both motors ran on J9, and neither ran on J10. Swapping the motor plugs localized the fault to one board channel. Continuity from driver U3 to J10 was good, and the unplugged connector measured 25 MΩ across its terminals. The working driver’s charge pump measured +5 V across C6. The failed channel measured −0.11 V across C11. Replacing U3 restored +5 V and the motor ran in both directions during unloaded pulse tests.

![Motor controller, gearmotor and test leads during bench testing](docs/images/motor-bench.webp)

## What the robots achieved

| Test | Measurement |
| --- | --- |
| [Wheel travel against a laser reference](measurements/encoder-travel.json) | On a 500 mm reverse move, the laser measured 500 mm. The encoders reported 502.35 mm and 502.62 mm. |
| [UWB calibration](measurements/uwb-lane-calibration.json) | Four links were fitted at five stationary positions on one straight lane. At a sixth position, the bumper-gap estimate was 538.15 mm against a 515.94 mm reference, about 22 mm high. Accuracy at other orientations remains unmeasured by this test. |
| [Final approach](measurements/bumper-gap.json) | From an initial 250 mm gap, the follower stopped at 178 mm on the left and 187 mm on the right. The 100 mm target still needs a measured repeat with the revised controller. |

## Team

Xiuping Liu built the PCB and sensor subsystem, integrated them into the chassis and debugged the motor outputs. Sahil Jain worked on Wi-Fi joystick control, encoder experiments and AprilTag distance and bearing tests. Yuxiang Xing worked on host-side control, camera integration and AprilTag steering experiments.

[Board setup and offline checks](docs/setup.md)
