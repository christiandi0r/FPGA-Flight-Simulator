# FPGA Flight Simulator

**ECE 4305/L — Advanced Digital Design Using SystemVerilog**  
**Cal Poly Pomona**  
**Team:** Christian Ruelas and Jonathan Kwon  
**Hardware:** Digilent Nexys A7-100T (Artix-7 FPGA)  
**Tools:** Vivado, Vitis  
**Languages:** SystemVerilog, C++

## Table of contents

- [Overview](#overview)
- [System architecture](#system-architecture)
  - [Architecture summary](#architecture-summary)
  - [What runs in C++?](#what-runs-in-c)
  - [What runs in SystemVerilog?](#what-runs-in-systemverilog)
  - [Custom video core and FPro](#custom-video-core-and-fpro)
- [Controls](#controls)
- [Implemented features](#implemented-features)
- [Flight simulation and terrain collision](#flight-simulation-and-terrain-collision)
  - [Collision model](#collision-model)
  - [Crash and automatic restart](#crash-and-automatic-restart)
- [3D rendering pipeline](#3d-rendering-pipeline)
- [Technical challenges and solutions](#technical-challenges-and-solutions)
  - [Current limitations](#current-limitations)
- [Development workflow](#development-workflow)
- [Hardware verification](#hardware-verification)
- [Team](#team)

## Overview

This project is an interactive FPGA-based flight display and simulator built around the course **FPro** system. Tilting the Nexys A7 board changes the attitude shown on an external VGA monitor. The display includes an artificial horizon, a bright-green pitch ladder and roll indicator, three snowcapped mountains, moving clouds, and live on-screen flight telemetry. A MicroBlaze soft processor reads the onboard ADXL362 accelerometer over SPI, estimates pitch and roll, maintains additional simulated flight variables, and writes display parameters to memory-mapped FPGA registers.

Custom SystemVerilog video cores generate the flight scene directly from pixel coordinates and registered control values. The C++ application also projects mountain vertices and cloud positions from simulated 3D world coordinates into VGA screen coordinates. This separates software-based sensor processing, flight-state updates, collision detection, and scene geometry from continuous hardware-based video rendering. The simulator now supports altitude-dependent terrain collisions, a crash screen with automatic restart, near-plane clipping, and depth-based mountain rendering priority.

> **Project status:** The accelerometer-driven VGA flight display, snowcapped mountains, moving clouds, green attitude HUD, and live VGA telemetry have been demonstrated on the Nexys A7. Terrain collision and automatic restart are implemented. Interactive hardware testing helped refine close-range rendering and depth priority. The class firmware also implements keyboard control over the FPro PS/2 core, including pause, reset, heading and airspeed adjustments, and independent HUD and telemetry toggles.

## System architecture

<p align="center">
  <img src="fpga_flight_simulator_architecture.png" alt="The Nexys A7 routes accelerometer, keyboard, and switch input through FPro to MicroBlaze. The firmware sends scene geometry and overlay controls through memory-mapped video slots to the FPGA video pipeline and VGA monitor." width="1100">
</p>

### Architecture summary

1. **ADXL362 measures acceleration.** The onboard accelerometer senses changes in the gravity vector as the Nexys A7 board is tilted.
2. **C++ reads sensor data using SPI.** MicroBlaze receives X, Y, and Z acceleration values through the FPro SPI core.
3. **C++ updates the flight state.** The firmware estimates pitch and roll from calibrated accelerometer data, reads the switches through `S3_SW`, and processes keyboard input through `S11_PS2`.
4. **C++ checks for terrain collisions.** The firmware tests the aircraft's forward path against altitude-dependent mountain cross-sections and restarts the simulation after a detected collision.
5. **C++ prepares the 3D scene.** The firmware transforms vertices into camera space, clips mountain faces at the near plane, projects them into screen coordinates, and assigns triangle priority by mountain depth.
6. **C++ writes display parameters to FPro registers.** The hardware stores values such as pitch offset, roll slope, mountain triangle edges/colors, and cloud screen positions.
7. **C++ updates the on-screen telemetry.** MicroBlaze formats the simulated flight values and writes characters to the memory-mapped OSD core.
8. **SystemVerilog evaluates each pixel using those values.** The rendering pipeline checks whether the current pixel belongs to the sky, ground, mountain faces and snowcaps, clouds, pitch ladder, roll scale, aircraft marker, or telemetry overlay.
9. **The VGA pipeline outputs the selected RGB color.** The monitor receives the completed pixel stream and displays the updated flight scene.

### What runs in C++?

MicroBlaze executes the C++ application to:

1. Configure the SPI interface and verify the ADXL362 device ID (`0xF2`).
2. Collect and calibrate the three-axis accelerometer measurements.
3. Estimate the board's pitch and roll relative to its initial level orientation, with filtering to reduce jitter.
4. Update the simulated heading, altitude, airspeed, and vertical speed using the flight model.
5. Calculate the aircraft's movement through a simple 3D world.
6. Check for terrain collisions using the aircraft's altitude, heading, and a forward lookahead; manage the crash countdown and flight reset.
7. Transform mountain vertices into camera space, apply near-plane clipping and perspective projection, and project cloud positions onto the VGA display.
8. Cull back-facing triangles, calculate triangle edge coefficients, and dynamically assign hardware triangle slots according to mountain depth.
9. Convert attitude estimates and projected scenery into integer/fixed-point display parameters and write them to video cores through FPro memory-mapped I/O.
10. Process keyboard and switch input for heading, pause, reset, airspeed source selection, and display visibility.
11. Format and write live `PITCH`, `ROLL`, `HDG`, `ALT`, `SPD`, and `VS` values to the VGA character-based OSD.
12. Print flight-state information to the UART terminal for debugging.

The accelerometer estimates tilt during steady or slow movement.

### What runs in SystemVerilog?

The FPGA video logic processes the current pixel coordinate `(x, y)` and determines its RGB output. The horizon core uses stored pitch and roll display parameters to calculate the position of the sky-ground boundary:

```text
horizon_y(x) = 240 + pitch_offset + (((x - 320) * roll_slope) >>> 8)
```

The arithmetic uses signed, fixed-point values: the right shift rescales the roll-related product. The mountain core rasterizes triangular faces using edge equations, including snowcap faces with separate colors. The mountain core evaluates up to 24 registered triangles and resolves overlapping pixels using slot priority. MicroBlaze assigns those slots so that nearer mountains take precedence over farther mountains while each snowcap retains priority over its own mountain body. The cloud core draws three cloud shapes at screen positions provided by MicroBlaze, preserving the existing mountain graphics by drawing clouds only over sky-colored pixels. The HUD overlays the bright-green (`12'h0F0`) pitch ladder, roll scale, downward-pointing roll marker, and fixed aircraft reference. The OSD uses character RAM and a font ROM initialized from `font.mem` to render live white text. Additional pixel-based logic draws four black telemetry panels with cyan borders, divider lines, and degree symbols.

The FPGA fabric generates a continuous pixel stream while MicroBlaze reads the accelerometer and updates registers.

### Custom video core and FPro

The design integrates several custom SystemVerilog video cores into the course FPro video system:

| Video slot | Core | Purpose |
| --- | --- | --- |
| `V0_SYNC` | VGA synchronization | Sends pixels to the VGA monitor |
| `V1_HORIZON` | Artificial horizon | Renders sky and ground; provides attitude data |
| `V2_OSD` | On-screen display | Renders live telemetry text |
| `V3_MOUNTAIN` | Mountain renderer | Renders three snowcapped mountains |
| `V4_CLOUD` | Cloud renderer | Renders three moving clouds |
| `V5_GRAY` | Grayscale filter | Provides grayscale video processing |
| `V6_BAR` | Color bar generator | Provides test-color patterns |
| `V7_HUD` | Attitude HUD | Enables or bypasses the green flight symbology |

The HUD uses pitch and roll values from `V1_HORIZON`. Its `V7_HUD` register at `0x2000` controls bypass. The `V2_OSD` register at `0x2003` controls the telemetry panel backgrounds, borders, and degree symbols. The firmware controls the OSD text layer separately so it can display pause and crash messages with the instrument panels hidden.

The slot numbers select memory-mapped control addresses. The RGB stages run in the following order.

```text
Frame Buffer → Color Bar → Grayscale → Horizon → Mountains → Clouds → HUD → Telemetry Background → OSD → Cyan Borders / Degree Symbols → VGA
```

## Controls

Connect a USB Boot HID keyboard to the board's USB Host port (J5). The board's USB host controller presents the keyboard to the FPGA over PS/2. The firmware checks for a keyboard at startup before entering the flight loop. [Digilent Nexys A7 reference manual](https://digilent.com/reference/_media/reference/programmable-logic/nexys-a7/nexys-a7_rm.pdf#page=14)

| Control | Function |
| --- | --- |
| Tilt the board forward or backward | Control pitch and simulated climb or descent |
| Tilt the board left or right | Control bank and turn the aircraft |
| `A` / `D` | Yaw left / right by changing the simulated heading by 0.5° per key event |
| `W` / `S` | Increase or decrease airspeed by 10 knots per key event when SW14 is OFF |
| SW14 OFF | Use the keyboard for airspeed |
| SW14 ON | Use SW0–SW3 to select airspeed from 60 to 180 knots |
| `P` | Pause or resume flight |
| `R` | Reset the flight state |
| SW15 ON / OFF | Reset and hold flight / release the hold |
| `F1` | Toggle the green attitude HUD |
| `F2` | Toggle the VGA telemetry text and instrument panels |

Use the letter keys without holding Shift. Keyboard yaw changes heading directly. Tilting the board left or right banks the aircraft, which also changes heading through the flight model. The simulator clamps airspeed to 60–180 knots in either speed mode.

## Implemented features

- Accelerometer-driven pitch and roll on the VGA flight display
- ADXL362 communication over the FPro SPI core
- Startup level calibration and smoothed attitude response
- Artificial horizon with sky and ground
- Moving/rotating bright-green (`12'h0F0`) pitch ladder and roll reference
- Bright-green downward-pointing triangle roll marker and fixed aircraft reference
- Three snowcapped mountains with multiple colored triangular faces
- Perspective-projected mountain scenery that moves with simulated flight and aircraft orientation
- Near-plane clipping for all three mountains and their snowcaps
- Back-face culling and dynamic mountain depth sorting to improve terrain occlusion
- Altitude-dependent terrain collision detection using square-pyramid geometry
- Forward collision lookahead and individually tuned mountain clearance margins
- VGA crash notification, UART collision message, two-second countdown, and automatic restart
- Three moving clouds with world positions projected into VGA screen coordinates
- Cloud rendering behind the HUD and in front of sky pixels, without covering mountain faces
- Simulated heading, altitude, airspeed, and vertical speed
- Keyboard controls for heading, airspeed, pause/resume, and reset
- SW14 airspeed source selection, SW0–SW3 airspeed setting, and SW15 reset/hold
- Independent keyboard toggles for the green HUD and VGA telemetry panels
- UART flight telemetry for debugging
- Live VGA telemetry for pitch, roll, heading, altitude, airspeed, and vertical speed
- Four screen-edge black telemetry panels with cyan borders and white text
- Degree symbols for pitch, roll, and heading, plus dividers in the bottom panels
- Character-based VGA text rendering using `V2_OSD`, `font.mem`, and an aligned OSD pixel pipeline
- Custom SystemVerilog rendering integrated with the FPro video pipeline

## Flight simulation and terrain collision

The aircraft moves through a simplified 3D world. The C++ application integrates heading, altitude, and horizontal position using simulated airspeed, pitch, and roll. A simplified coordinated-turn model updates heading from bank angle, while pitch determines the climb or descent rate. The simulation uses a nominal 20 ms integration step; the actual loop period also includes sensor reads, rendering calculations, register writes, and a 20 ms delay.

### Collision model

Each mountain is a square pyramid in world coordinates, so its horizontal cross-section becomes narrower toward the summit. A fixed-radius collision boundary would not accurately represent the sloping terrain. The implemented collision function (`check_mountain_collision`) converts aircraft altitude from feet to meters and calculates the collision half-width at the effective altitude:

```text
h_eff = altitude_ft / 3.28084 - vertical_margin
fraction = clamp(1 - h_eff / mountain_height, 0, 1)
collision_half_width = mountain_radius * fraction + lateral_margin
```

If the effective altitude is above the summit, that mountain is skipped. Otherwise, the application samples 11 points, including the aircraft's current position, along the forward heading:

```text
future_x = aircraft_x + sin(heading_rad) * distance
future_z = aircraft_z + cos(heading_rad) * distance
```

A collision is triggered when both horizontal offsets from the mountain center fall within its collision half-width at any sample. This checks the mountain body as well as the snow-covered region, using the same underlying pyramid geometry.

**Current tuned parameters** (distances in meters):

| Parameter | Mountain 1 | Mountain 2 | Mountain 3 |
| --- | ---: | ---: | ---: |
| Mountain height | 1900 | 1450 | 1700 |
| Base half-width | 500 | 450 | 550 |
| Forward lookahead | 200 | 200 | 200 |
| Lateral margin | 50 | 50 | 15 |
| Vertical margin | 80 | 80 | 80 |
| Lookahead intervals | 10 | 10 | 10 |

Mountain 3 uses a smaller lateral margin to allow closer flybys. Interactive testing after near-plane clipping was implemented led to a 200 m lookahead for crash timing.

### Crash and automatic restart

When a collision is detected, the application freezes normal flight updates, displays a red `CRASHED` / `TERRAIN COLLISION` message using the existing OSD core, prints a collision message to UART, and runs a two-second countdown. It then restores the starting aircraft state and redraws the horizon, terrain, clouds, and telemetry. This reuses the existing hardware interfaces without introducing a dedicated crash-screen core.

## 3D rendering pipeline

The simulator uses a lightweight hybrid software/hardware graphics pipeline. MicroBlaze prepares geometry once per scenery update, while the FPGA evaluates the resulting edge equations continuously for the VGA pixel stream.

```text
3D world vertices (27 mountain vertices)
    -> Camera-space transformation
    -> Near-plane clipping (60 m)
    -> Perspective projection and roll transformation
    -> Triangle generation and back-face culling
    -> Depth-priority slot assignment and edge coefficients
    -> FPro MMIO / scenery commit
    -> SystemVerilog triangle rasterization (24 hardware slots)
    -> VGA pixel stream
```

The implementation caches camera-space vertices and sorts the three mountains by their center depth along the camera's forward axis (using the summit's X/Z position). Each mountain receives eight consecutive hardware triangle slots: four for snowcaps followed by four for body faces. Nearer mountains receive higher pixel priority, while snowcaps remain above their own body faces. The ordering changes with aircraft movement and heading.

Near-plane clipping retains the visible portion of a face when some of its vertices pass behind the near plane. Intersections are calculated in camera space before perspective division. A clipped triangle can become a triangle or a quadrilateral; the latter is split into two triangles. Unused slots within the corresponding four-face group are reused where available, preserving the existing 24-slot hardware interface.

## Technical challenges and solutions

Development involved iterative debugging on the Nexys A7 and VGA monitor, including both firmware and HDL issues. Several visual artifacts initially appeared to be flight-dynamics or collision problems but were ultimately related to geometry processing or rendering priority.

| Challenge | Investigation and solution |
| --- | --- |
| Reversed pitch response and climb/descent direction | Corrected sign conventions so board movement, horizon motion, HUD pitch, and simulated vertical movement behave intuitively. |
| Right-edge VGA artifact during roll | Corrected the horizon rendering issue that produced a thin strip near the right edge of the screen. |
| Crowded HUD and unclear roll indication | Refined pitch-ladder range, line thickness, and the placement/orientation of the green roll marker. |
| Fragmented OSD characters | Aligned the character/font-ROM output with the video pipeline and refined the black-and-cyan telemetry panels. |
| Inconsistent terrain collision sensitivity | Replaced fixed horizontal thresholds with altitude-dependent square-pyramid cross-sections; tuned the lookahead and clearance margins to cover mountain bodies and snowcaps. |
| False or overly sensitive collisions near Mountain 3 | Reduced Mountain 3's lateral clearance from 50 m to 15 m to allow closer flybys while retaining forward collision checks. |
| Mountain 1 appeared to disappear before impact | Increasing collision lookahead alone did not resolve the issue. The renderer discarded entire triangles when a single vertex crossed the near plane. Implemented camera-space near-plane clipping for Mountain 1, then extended it to all three mountains. |
| Distant snowcap appeared through a nearer mountain | Identified a fixed slot-priority problem: all snowcaps previously had priority over all mountain bodies. Grouped snowcaps and bodies by mountain and dynamically ordered those groups by camera-space depth. |

**Engineering outcome:** The project progressed from an accelerometer-controlled attitude display to an interactive flight simulator with projected 3D scenery, terrain collision handling, and an automatic restart mechanism. The close-range rendering improvements and depth-priority fix were tested interactively and produced more natural visuals. These changes reuse the existing mountain hardware registers, demonstrating how software geometry processing can complement a dedicated FPGA rasterizer without requiring a new video core.

### Current limitations

- The educational flight model uses simplified dynamics.
- Terrain collision uses a straight, constant-altitude lookahead with clearance margins. A predicted collision can occur before physical contact.
- Object-level depth sorting can produce artifacts when mountains overlap at certain angles.
- The fixed triangle-slot budget and screen-coordinate clamping can limit rendering accuracy at extreme viewing angles.
- The C++ sort needs three depth comparisons per scenery update. Quantitative performance benchmarking remains open.

## Development workflow

This repository contains SystemVerilog sources, board constraints, FPro drivers, and the MicroBlaze application. The source snapshot requires the course FPro Vivado configuration, including the `cpu` MicroBlaze MCS and `mmcm_fpro` clocking IP instantiated in `mcs_top_complete.sv`.

| Path | Contents |
| --- | --- |
| [`Application/`](Application/) | MicroBlaze C++ simulator, keyboard controls, terrain projection, and collision detection |
| [`Drivers/`](Drivers/) | FPro C++ peripheral drivers and firmware register map |
| [`HDL/`](HDL/) | FPro integration, SystemVerilog renderers, and ROM initialization files |
| [`Constraints/`](Constraints/) | Board pin and clock constraints in `Nexys4_DDR_chu.xdc` |

1. Open the course FPro Vivado project, add the sources and constraints, and set `mcs_top_complete` as the top module. Include `font.mem` and `sin_table.txt` for ROM initialization.
2. Synthesize and implement the hardware, generate the bitstream, and export the hardware platform to Vitis.
3. Build `Application/main.cpp` with the `Drivers/` sources against the matching MicroBlaze hardware platform. Keep the C++ and SystemVerilog slot maps in sync.
4. Plug in the VGA display and keyboard, open the UART terminal, and program the board and launch the application. Hold the board level during the startup calibration prompt.

## Hardware verification

- Confirm that the ADXL362 initializes, the keyboard is recognized, and pitch and roll track board tilt.
- Exercise `A`/`D`, `W`/`S`, both SW14 speed modes, `P`, `R`, and the SW15 reset hold.
- Check that `F1` toggles only the green HUD and `F2` toggles the telemetry text and panel graphics. Verify that pause and crash messages remain readable with telemetry hidden.
- Fly toward each mountain and check close flybys, summit clearance, overlapping terrain, and automatic restart. Confirm that the telemetry visibility setting is restored after a crash.

## Team

| Team member | Primary work area |
| --- | --- |
| **Christian Ruelas** | Flight-display HDL, ADXL362 SPI integration, MicroBlaze C++ simulation |
| **Jonathan Kwon** | VGA telemetry / HUD integration, PS/2 keyboard input integration |
| **Both** | System integration, validation, documentation, and final demo |
