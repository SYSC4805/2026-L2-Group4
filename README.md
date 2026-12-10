# SYSC 4805 Autonomous Snowplow

Team Electric Indigo · L2 Group 4 · Carleton University · Fall 2026

The robot pushes snow while driving across a taped arena. The Arduino Due controls the motors, reads the boundary sensors, and decides when to reverse, turn, or stop. The Arduino Nano Every reads the obstacle sensors and sends their status to the Due.

## Contents

- [Repository guide](#repository-guide)
- [Sensors and connections](#sensors-and-connections)
- [Clearing strategy](#clearing-strategy)
- [Safety and status](#safety-and-status)
- [Build and upload](#build-and-upload)
- [Team](#team)

## Repository guide

| Folder | What it contains |
| --- | --- |
| [Arduino_Due/MainController](Arduino_Due/MainController) | Main sketch, pin assignments, motor control, boundary sensing, Nano interface, battery monitoring, and safety |
| [Arduino_Nano_Every/SensorHub](Arduino_Nano_Every/SensorHub) | Obstacle sensing, ultrasonic echo timing, digital alerts, heartbeat, and watchdog |
| [Unit_Tests](Unit_Tests) | Standalone sketches for individual subsystems. Check each sketch's pin assignments before using it. |
| [Archived IMU code](Arduino_Due/MainController/Archive/IMU) | Earlier IMU handler and motor-turn baseline |

## Sensors and connections

Pin names below refer to the Arduino header labels. The [Due configuration](Arduino_Due/MainController/Config.h) and [Nano sketch](Arduino_Nano_Every/SensorHub/SensorHub.ino) define the firmware assignments.

### Arduino Due

| Connection | Due pin | Purpose |
| --- | --- | --- |
| Right front reflectance sensor | A0 | Detects boundary tape |
| Left front reflectance sensor | A1 | Detects boundary tape |
| Battery voltage divider | A2 | Optional battery sensing through a 10 kΩ / 10 kΩ divider |
| RGB status LED | D22 red, D23 green, D24 blue | Indicates the current operating state |
| Emergency-stop switch | D25 | Internal pull-up. The switch pulls the input LOW when pressed. |
| Motor driver M1 | D3 direction, D4 enable/PWM | Motor direction and speed command |
| Motor driver M2 | D6 direction, D5 enable/PWM | Motor direction and speed command |
| Motor driver M3 | D7 direction, D8 enable/PWM | Motor direction and speed command |
| Motor driver M4 | D10 direction, D9 enable/PWM | Motor direction and speed command |

The [line sensor handler](Arduino_Due/MainController/LineSensorHandler.cpp) averages four 12-bit ADC conversions per sensor and requires two consecutive averaged readings at or above the tape threshold. The starting thresholds are **3760 left** and **3820 right**. Either sensor can trigger boundary recovery. The [motor handler](Arduino_Due/MainController/MotorHandler.cpp) maps forward, reverse, and pivot commands to the four drivers.

### Arduino Nano Every

| Sensor | Nano pin | Detection rule |
| --- | --- | --- |
| Left digital IR obstacle sensor | D12 | Sensor output LOW means blocked |
| Right digital IR obstacle sensor | A0 / D14 | Sensor output LOW means blocked |
| Front ultrasonic range sensor | D7 trigger, D8 echo | A positive reading up to **25 cm** means blocked |
| Rear VL53L1X time-of-flight sensor | A4 / D18 SDA, A5 / D19 SCL | A reading up to **100 mm** means blocked |

The Nano times both edges of the ultrasonic echo using an interrupt on D8. It triggers a measurement every **60 ms**, with a **50 ms** echo timeout. A timeout does not assert the front alert. The rear sensor uses I²C at **400 kHz** and a **500 ms** continuous measurement interval. [SensorHub firmware](Arduino_Nano_Every/SensorHub/SensorHub.ino) · [Nano Every pinout](https://docs.arduino.cc/resources/pinouts/ABX00028-full-pinout.pdf)

### Nano-to-Due signals

| Signal | Nano output | Due input |
| --- | --- | --- |
| Left obstacle | D2 | D26 |
| Right obstacle | D3 | D27 |
| Front obstacle | D4 | D28 |
| Rear obstacle | D5 | D29 |
| Heartbeat | D6 | D30 |

The Due polls the obstacle inputs. Each alert stays **HIGH while blocked** and goes **LOW when clear**. The heartbeat changes level every **100 ms**. Connect a common ground and route all five signals through the 5 V-to-3.3 V level shifter for the Due inputs. [Due Nano interface](Arduino_Due/MainController/NanoInterface.cpp) · [Arduino Due electrical specifications](https://store.arduino.cc/products/arduino-due)

## Clearing strategy

The earlier strategy aimed to clear parallel strips using two 90° turns with a sideways shift between them. The current strategy drives straight while the path is clear, then reverses and picks a new heading when it encounters tape or a persistent obstacle. This produces a series of straight clearing passes with varying headings.

- **Boundary tape.** The Due stops, checks rear clearance, and reverses until the tape clears. It backs up briefly for turning room, then targets a randomly selected **120–180°** pivot before checking the path again.
- **Front obstacle.** The Due stops for **2 seconds** to let a moving obstacle pass. If it remains and the rear is clear, the robot reverses for **350 ms**, then targets a randomly selected **60–180°** pivot. Boundary detection takes priority during obstacle recovery.
- **Turn direction.** The Due turns away from a blocked side. When both sides are clear, it can choose either direction. It monitors the obstacle alerts during the pivot, can retry a blocked turn in the other direction, and stops if it cannot find a clear path.

The **IMU is no longer used**. The Due estimates turn angles from motor run time using the left and right timing values in [Config.h](Arduino_Due/MainController/Config.h). Actual angles depend on calibration, battery condition, traction, and load. The previous IMU implementation is in the [archive](Arduino_Due/MainController/Archive/IMU). The active recovery logic is in [MainController.ino](Arduino_Due/MainController/MainController.ino).

## Safety and status

- **Emergency stop.** A LOW on D25 latches the stop, including if the switch is already pressed at startup. [Safety handler](Arduino_Due/MainController/SafetyHandler.cpp) · [Emergency-stop test sketch](Unit_Tests/Emergency_Stop)
- **Heartbeat and watchdog.** The Due stops if the Nano heartbeat stops changing for more than **2 seconds**. The Nano services its hardware watchdog from the main loop. [Nano interface](Arduino_Due/MainController/NanoInterface.cpp) · [Watchdog and heartbeat test sketch](Unit_Tests/Watchdog_Heartbeat)
- **Run limit and faults.** The Due stops after **5 minutes** or if recovery reaches a fault condition. Fault stops hold the motors off until reset. [Main controller](Arduino_Due/MainController/MainController.ino)
- **Battery monitor.** Battery checks are disabled by default in the current firmware. When enabled, the configured low-battery threshold is **5.0 V** and the critical threshold is **4.7 V**. [Battery handler](Arduino_Due/MainController/BatteryHandler.cpp) · [Battery monitor test sketch](Unit_Tests/Battery_Monitor)
- **Status LED.** The controller defines seven states covering initialization, navigation, plowing, obstacle avoidance, boundary recovery, low battery, and fault. [LED state mapping](Arduino_Due/MainController/RGBHandler.cpp) · [RGB test sketch](Unit_Tests/RGB_States)

## Build and upload

1. Install **Arduino SAM Boards** for the Due and **Arduino megaAVR Boards** for the Nano Every in Arduino IDE. [Board package guide](https://support.arduino.cc/hc/en-us/articles/4406856349970-Select-board-and-port-in-Arduino-IDE)
2. Install the [Pololu VL53L1X library](https://github.com/pololu/vl53l1x-arduino) through Library Manager for the Nano sketch.
3. Open [MainController.ino](Arduino_Due/MainController/MainController.ino) from its sketch folder. Select the Due and its Programming USB port, then upload. The Due Serial Monitor runs at **115200 baud**.
4. Open [SensorHub.ino](Arduino_Nano_Every/SensorHub/SensorHub.ino). Select **Arduino Nano Every** and its port, then upload. The Nano Serial Monitor runs at **9600 baud**.

For individual checks, see the [motor control](Unit_Tests/Motor_Control) and [line boundary](Unit_Tests/Line_Boundary) sketches. The [IMU calibration sketch](Unit_Tests/IMU_Calibration) belongs to the earlier IMU workflow.

## Team

- Jacob Lemay
- Nathaniel Baird
- Eliana Schartner
- Betselot Semaw
