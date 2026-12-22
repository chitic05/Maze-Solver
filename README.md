# NXP Maze-Solving Line Follower

Embedded C firmware for an NXP microcontroller-based line-following robot capable of exploring, minimizing, and rapidly re-solving a line maze. Built for an NXP Cup hackathon using MCUXpresso IDE.

## Demo

[![NXP Maze-Solving Line Follower Demo](https://img.youtube.com/vi/sj20o8PKPYY/hqdefault.jpg)](https://youtu.be/sj20o8PKPYY)

Watch the full run on YouTube: [https://youtu.be/sj20o8PKPYY](https://youtu.be/sj20o8PKPYY)

## Overview

The robot operates in three main modes controlled via onboard DIP switches (debounced at 50 ms):

1. **Explore (`0b00`)** – Navigates the maze using the **right-hand rule** with an 8-sensor IR array, recording every intersection decision (`F`, `R`, `L`, `U`) into a buffer until reaching the solid black `END` marker.

2. **Minimize (`0b01`)** – Halts on the `END` square and collapses redundant dead-end sequences (e.g., `R U L -> U`, `R U F -> L`, `R U R -> F`, `F U F -> U`, `L U R -> U`, `F U R -> L`) in place using modulo-4 arithmetic.

3. **Solve (`0b01` ↔ `0b11` toggle)** – Re-runs the maze from the start following the minimized path buffer directly, stopping automatically at `END` (or manually on toggle).

Any other switch combination (e.g., `0b10`) pauses the robot without clearing the recorded path buffer.

## Key Features

* **Filtered PD Control:** 8-sensor weighted error (`-60` to `+60`) with exponential smoothing on both error (`ERR_FILTER_ALPHA = 0.70`) and derivative (`DERIV_FILTER_ALPHA = 0.35`) terms running on a 5 ms control loop.

* **Adaptive Speed Profile:** Smoothly ramps up on straightaways (`STRAIGHT_SPEED = 45`), slows proportionally in curves, and performs early braking when outer sensors (`S10`/`S17`) trigger at high speed.

* **Active Intersection Braking:** Applies a short reverse pulse proportional to excess speed when entering intersections from straightaway boost, while continuously sampling for the `END` block.

* **Robust Dead-End & Turn Handling:** Uses a breakaway kick impulse for in-place 90°/180° pivots, sensor-confirmed line exit/re-acquisition on center sensors (`S13`, `S14`), and post-turn cooldowns to prevent false triggers in S-curves.

## Hardware & Conventions

* **Platform:** NXP microcontroller (MCUXpresso SDK / IDE) with H-bridge motor driver (`CTIMER0` PWM)

* **Sensor Mapping (`read_sensors`):**

  * `bit 0..3` (`S10..S13`) → Right half (`S10` outermost right)

  * `bit 3, 4` (`S13, S14`) → Center sensors

  * `bit 4..7` (`S14..S17`) → Left half (`S17` outermost left)

* **Switch Inputs (`read_states`):** `GPIO2` pins `5` and `2`

## Repository Structure

Only the application source and header files are tracked in this repository:

```
.
├── source/     # Application firmware (main control loop, PD, maze solver)
├── include/    # Local header files
├── .gitignore
└── README.md
```

> **Note:** MCUXpresso-generated SDK files, drivers, board configs (`board/`, `drivers/`, `CMSIS/`, etc.), and build artifacts (`Debug/`) are excluded via `.gitignore`. To compile, place `source/` and `include/` inside a configured MCUXpresso project matching the target NXP board and pin mux.

## Configuration

Main tuning parameters are defined as macros at the top of the firmware source:

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `BASE_SPEED` | `35` | Nominal speed for alignment and gentle curves |
| `SCAN_SPEED` | `24` | Reduced speed for crossing intersections and confirming `END` |
| `STRAIGHT_SPEED` / `SOLVE_STRAIGHT_SPEED` | `45` | Max speed during straightaway boost |
| `KP` / `KD` | `1.15f` / `3.00f` | Filtered PD controller gains |
| `END_SOLID_MS` | `130` | Continuous black-block duration required to detect `END` |
| `LOOP_MS` | `5` | Main control loop period (ms) |