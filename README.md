# LINE-FOLLOWING ROBOT — LYAPUNOV + PI CONTROL

An autonomous cargo-sorting robot built around an **STM32F103C8T6** for a mechatronics design project at **HCMUT**. The project combines mechanical design, electrical hardware, and embedded firmware: the robot follows a line, stops at a loading area, identifies RED or BLUE cargo, and follows the corresponding branch. UART tools record sensor readings, tracking error, and wheel speeds for experimental analysis.

> [!NOTE]
> RED cargo selects the **left branch**; BLUE cargo selects the **right branch**. The firmware pauses when all five line sensors detect white and resumes when a valid line is found. After successful calibration, power cycle the controller to start a run.

[![Robot algorithm flowchart](assets/drawings/algorithm-flowchart.png)](docs/drawings/algorithm-flowchart.pdf)

## Contents

1. [Features](#features)
2. [Folder Structure](#folder-structure)
3. [Installation and Quick Start](#installation-and-quick-start)
4. [Mechanical Design](#mechanical-design)
5. [Electrical Design](#electrical-design)
6. [Firmware and Control Pipeline](#firmware-and-control-pipeline)
7. [Results](#results)
8. [Limitations](#limitations)
9. [Technical Documentation](#technical-documentation)

## Features

1. **Five-Sensor Line Tracking:** averages 36 ADC scans, normalizes each TCRT5000 using its own calibration references, and filters the weighted line position with EMA.
2. **Cascade Control:** a Lyapunov controller produces a yaw-rate command; independent PI controllers regulate the two wheel speeds using encoder feedback.
3. **Startup Acquisition:** steers from lateral error while acquiring the line and ramps forward speed from 0.10 to 0.35 m/s over 1 second.
4. **Color-Based Routing:** stops at the loading marker, confirms 10 consecutive RED or BLUE readings, and selects the matching branch.
5. **Calibration Storage:** validates stationary white/black measurements and saves references in Flash with CRC and completion checks.
6. **Experimental Recording:** captures UART text, exports CSV series, and generates separate lateral-error and wheel-speed figures.
7. **Sensor Test Firmware:** provides a dedicated build for inspecting the line and color sensors with the motors in standby.

## Folder Structure

```text
LineRobot/
├── Core/
│   ├── Robot/                  # Calibration, sensing, navigation, Lyapunov, PI, and motors
│   ├── Inc/                    # STM32 peripheral and interrupt headers
│   └── Src/                    # Hardware initialization and HAL callbacks
├── Drivers/                    # STM32 HAL and CMSIS
├── Tests/                      # Host checks, controller simulation, and sensor firmware
├── Tools/
│   ├── record_run.py           # UART recording and CSV export
│   ├── plot_run.py             # English e2 and wheel-speed plots
│   └── export_readme_results.py # Export five-trial result tables and figures
├── assets/
│   ├── drawings/               # Engineering drawing previews
│   └── results/                # Trial measurements, result tables, and comparison figures
├── docs/drawings/              # Original mechanical, electrical, and algorithm PDF drawings
├── Runs/                       # Local recordings; excluded from Git
├── cmake/                      # Arm toolchain and generated STM32 build configuration
├── CMakePresets.json            # robot and test-sensor build presets
├── CLI.md                      # Build, flash, UART, and recording commands
└── README.md
```

## Installation and Quick Start

Build requirements are **CMake**, **Ninja**, the **GNU Arm Embedded Toolchain**, and **ST-Link tools**. UART recording requires **Python 3.10 or newer**, PySerial, and Matplotlib. Run these commands from the repository root:

```bash
python3 -m pip install -r Tools/requirements.txt
cmake --preset robot
cmake --build --preset robot
```

Flash `build/robot/LineRobot.bin` using ST-Link. The `test-sensor` preset builds the diagnostic firmware instead. Commands for both firmware targets, serial-port discovery, UART monitoring, and run recording are in [CLI.md](CLI.md).

### Calibration and Operation

On a fresh calibration, place all five sensors over the requested white surface, then over the black surface. Each surface requires 200 consecutive accepted sample sets at intervals of at least 50 ms. Every sensor must remain within a 150-count ADC range; black must exceed its white reference by at least 25 counts. Each surface has a 30-second deadline.

After the references are saved, power cycle the controller. A valid saved calibration starts the mission when line is detected. A pin-only reset requests recalibration. During loading, unrecognized colors are logged repeatedly. If no color is confirmed within 20 seconds of entering `READ_COLOR`, `COLOR_TMO` latches the robot stopped; move it to the start and power cycle the controller to restart.

## Mechanical Design

The assembly drawing shows the complete vehicle, component placement, wheel spacing, and mounting details. The chassis and motor mounts are specified in **6061 aluminum**. The firmware uses an 80 mm wheel diameter, 190 mm wheel spacing, and a 183 mm distance from the wheel axle to the sensor array.

### Robot Assembly

[![Robot assembly drawing](assets/drawings/robot-assembly.png)](docs/drawings/robot-assembly.pdf)

### Component Drawings

<table width="100%" style="width: 100%; table-layout: fixed;">
  <tr>
    <th width="66.6616%" style="padding: 6px 0;">Chassis (A3)</th>
    <th width="33.3384%" style="padding: 6px 0;">Motor Mount (A4)</th>
  </tr>
  <tr>
    <td valign="top" style="padding: 0; border: 0;"><a href="docs/drawings/chassis.pdf"><img src="assets/drawings/chassis.png" alt="Chassis manufacturing drawing" width="100%" style="display: block; width: 100%; height: auto;"></a></td>
    <td valign="top" style="padding: 0; border: 0;"><a href="docs/drawings/motor-mount.pdf"><img src="assets/drawings/motor-mount.png" alt="Motor-mount manufacturing drawing" width="100%" style="display: block; width: 100%; height: auto;"></a></td>
  </tr>
  <tr>
    <td style="padding: 8px 0;">240 × 140 × 5 mm plate, mounting holes, slots, and geometric tolerances.</td>
    <td style="padding: 8px 0;">Shaft opening, fastening holes, base mounting holes, and manufacturing tolerances.</td>
  </tr>
</table>

The original PDF drawings retain their original Vietnamese annotations, dimensions, and title blocks. Click a preview to open the full-resolution drawing.

## Electrical Design

The schematic documents the color-sensor interface, five-channel line sensor, STM32 pin assignments, power supplies, encoders, and motor driver.

[![Electrical schematic](assets/drawings/electrical-schematic.png)](docs/drawings/electrical-schematic.pdf)

| Component | Function |
|---|---|
| STM32F103C8T6 Blue Pill | Mission orchestration, sampling, control, and telemetry |
| Five TCRT5000 sensors | Analog line measurements and lateral-error calculation |
| TCS34725 color sensor | RGBC measurements over I2C at the loading area |
| Two JGB37-520 geared motors with encoders | Differential drive and wheel-speed feedback |
| TB6612FNG driver | Motor direction, standby, and PWM actuation |
| LM2596S supply modules | Regulated power rails shown in the schematic |
| UART | Sensor diagnostics, mission state, and recorded measurements |

## Firmware and Control Pipeline

### Sensing and Control

1. **ADC Acquisition:** DMA collects 36 scans of the five sensors. Calibration and telemetry use their means; position normalization uses the sums to retain fractional precision.
2. **Line Position:** each sensor is normalized using its own white/black references. A soft-floor weighted centroid and an EMA with `alpha = 0.55` produce lateral error `e2`. T1 is on the right and T5 on the left; positive error points toward T5.
3. **Heading Estimation:** encoder motion and changes in `e2` estimate heading error `e3` after at least 12 mm of forward travel. The reference yaw-rate estimate is filtered before use.
4. **Outer Control:** the Lyapunov law combines position and heading corrections with the reference yaw rate. Differential-drive kinematics convert forward speed and commanded yaw rate into wheel RPM targets.
5. **Inner Control:** separate PI controllers compare each target against measured encoder RPM, apply anti-windup, and output PWM duty.

The nominal control schedule is **10 ms**. During initial acquisition, direct lateral-error steering remains active until the speed ramp is complete and the position and measured yaw meet the handoff conditions. During color reading, the robot remains stopped while line measurements and wheel-speed telemetry continue.

| Module | Responsibility |
|---|---|
| [main.c](Core/Robot/main.c) | Mission phases, startup ramp, stop/resume, scheduling, and UART |
| [calibration.c](Core/Robot/calibration.c) | White/black acquisition, validation, and Flash persistence |
| [line_sensor.c](Core/Robot/line_sensor.c) | ADC/DMA acquisition |
| [line_error.c](Core/Robot/line_error.c) | Normalization, line detection, centroid, and EMA |
| [lyapunov.c](Core/Robot/lyapunov.c) | Heading/reference estimation and outer control |
| [fork_navigation.c](Core/Robot/fork_navigation.c) | Branch recognition, sensor selection, and handoff |
| [pi_controller.c](Core/Robot/pi_controller.c) | Independent wheel-speed PI controllers |
| [motor.c](Core/Robot/motor.c) | Encoder RPM, distance, PWM, and standby |
| [color_sensor.c](Core/Robot/color_sensor.c) | RGBC acquisition and RED/BLUE classification |

## Results

The robot was evaluated in **five trials per cargo color at 0.35 m/s**. The tables summarize end-of-line time, wheel-speed difference during branch selection, final lateral error, and whole-run mean absolute error (MAE). Each figure overlays all five trials using the same trial colors.

`Δn = n_R − n_L` is averaged during branch selection. End-of-line time is the first logged all-white stop; final `e2` is the last valid lateral error before that stop. Whole-run MAE is the mean of the absolute valid `e2` readings.

### RED Cargo — Left Branch

**Experimental results for RED cargo at 0.35 m/s**

| Trial | End-of-line time (s) | Δn (rpm) | Final e2 (mm) | Whole-run MAE (mm) |
|---|---:|---:|---:|---:|
| 1 | 22.09 | 44.0 | -2.5 | 4.44 |
| 2 | 22.08 | 43.0 | -2.1 | 5.54 |
| 3 | 22.19 | 32.8 | -0.6 | 4.99 |
| 4 | 22.30 | 45.7 | 0.0 | 4.03 |
| 5 | 22.00 | 29.8 | -3.8 | 4.42 |
| **Mean** | **22.13** | **39.0** | **-1.80** | **4.68** |

The robot selected the left branch in all five trials and reached the end of the line after an average of **22.13 s**. The mean whole-run MAE was **4.68 mm**. Final lateral error ranged from **−3.8 to 0.0 mm**; Trial 4 had zero final error and the lowest whole-run MAE of **4.03 mm**.

[![RED cargo lateral error across five trials](assets/results/red_e2.png)](assets/results/red_e2.svg)

[![RED cargo left and right wheel speeds across five trials](assets/results/red_wheel_speeds.png)](assets/results/red_wheel_speeds.svg)

### BLUE Cargo — Right Branch

**Experimental results for BLUE cargo at 0.35 m/s**

| Trial | End-of-line time (s) | Δn (rpm) | Final e2 (mm) | Whole-run MAE (mm) |
|---|---:|---:|---:|---:|
| 1 | 21.98 | -37.5 | -0.9 | 3.44 |
| 2 | 22.03 | -27.2 | 3.0 | 4.97 |
| 3 | 21.86 | -36.3 | 0.0 | 3.24 |
| 4 | 21.89 | -37.5 | 0.0 | 4.28 |
| 5 | 21.87 | -35.0 | 0.0 | 3.47 |
| **Mean** | **21.93** | **-34.7** | **0.42** | **3.88** |

The robot selected the right branch in all five trials and reached the end of the line after an average of **21.93 s**. The mean whole-run MAE was **3.88 mm**. Final lateral error ranged from **−0.9 to +3.0 mm**, with zero final error in Trials 3–5. Trial 3 had the lowest whole-run MAE of **3.24 mm**.

[![BLUE cargo lateral error across five trials](assets/results/blue_e2.png)](assets/results/blue_e2.svg)

[![BLUE cargo left and right wheel speeds across five trials](assets/results/blue_wheel_speeds.png)](assets/results/blue_wheel_speeds.svg)

## Limitations

- Five trials per cargo color describe repeatability under the tested setup; they do not establish performance under all operating conditions.
- Tracking error is estimated from the line sensors, without independent ground-truth position measurements. Sensor height, calibration, surface reflectance, and lighting affect it.
- Missing or invalid line measurements remain gaps in the plots. Stationary measurements are not evidence of active tracking performance.
- Color classification depends on light level and calibrated ratio thresholds; communication errors and unrecognized colors are reported separately.
- The final all-white condition is a temporary pause that can resume on valid line, rather than a latched mission-complete state.

## Technical Documentation

| Document | Content |
|---|---|
| [CLI.md](CLI.md) | Essential build, flash, UART, and recording commands |
| [Robot assembly — A0 PDF](docs/drawings/robot-assembly.pdf) | Assembly views, component arrangement, and parts list |
| [Electrical schematic — A0 PDF](docs/drawings/electrical-schematic.pdf) | Power, sensors, microcontroller, encoders, and motor driver |
| [Motor mount — A4 PDF](docs/drawings/motor-mount.pdf) | Motor-mount dimensions and manufacturing requirements |
| [Chassis — A3 PDF](docs/drawings/chassis.pdf) | Chassis dimensions, holes, and tolerances |
| [Algorithm flowchart — A0 PDF](docs/drawings/algorithm-flowchart.pdf) | Original algorithm drawing and supporting procedures |
| [Experimental results data and methods](assets/results/README.md) | Metric definitions, UART captures, result tables, and figure reproduction |
