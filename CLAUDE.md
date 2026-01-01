# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

ESP-IDF port of the Arduino SimpleFOC dual-axis gimbal controller. Uses FOC (Field Oriented Control) with SVPWM modulation to control two BLDC motors with AS5600 magnetic encoders.

## Build Commands

```bash
# Set up ESP-IDF environment first
source /path/to/v5.3.4/esp-idf/export.sh

# Build
idf.py build

# Flash
idf.py -p /dev/ttyUSB0 flash

# Monitor
idf.py -p /dev/ttyUSB0 monitor

# Configure (change pins, PID params)
idf.py menuconfig

# Clean build
idf.py fullclean
```

## Hardware Configuration

**Default Pin Mapping** (configurable via menuconfig):

| Function | Motor A | Motor B |
|----------|---------|---------|
| PWM U | GPIO 32 | GPIO 14 |
| PWM V | GPIO 33 | GPIO 27 |
| PWM W | GPIO 25 | GPIO 26 |
| Enable | GPIO 12 | GPIO 13 |

| I2C Bus | SDA | SCL | Device |
|---------|-----|-----|--------|
| I2C0 | GPIO 21 | GPIO 22 | Encoder A |
| I2C1 | GPIO 19 | GPIO 23 | Encoder B |

## Architecture

```
main/main.c
├── Serial command parser (AP, BP, RUN, FREE, INIT, HELP)
├── Control mode state machine
├── Oscillation logic for auto-demo
└── FOC task (high priority, pinned to core 1)

components/
├── as5600/          # I2C magnetic encoder driver
│   ├── Multi-turn angle tracking
│   └── 12-bit resolution (4096 CPR)
│
├── foc/             # FOC algorithm core
│   ├── foc.c        # Clarke/Park transforms, SVPWM
│   └── pid.c        # PID controller with LPF
│
└── bldc_motor/      # Motor control layer
    ├── MCPWM initialization (20kHz center-aligned PWM)
    ├── FOC calibration (zero angle, sensor direction)
    └── Cascaded PID (angle → velocity → voltage)
```

## Key Implementation Details

**FOC Loop** (`bldc_motor_loop_foc`):
1. Read encoder position via I2C
2. Calculate velocity from position delta
3. Compute electrical angle from mechanical angle
4. Run cascaded PID (angle → velocity → voltage)
5. Apply inverse Park transform
6. Generate SVPWM duty cycles
7. Set MCPWM comparator values

**MCPWM Configuration**:
- Timer resolution: 10MHz (0.1μs per tick)
- PWM frequency: 20kHz (period = 500 ticks)
- Center-aligned (up-down counting) for reduced harmonics
- Uses ESP-IDF v5.x new MCPWM API

**AS5600 Multi-turn Tracking**:
- Detects wraparound by monitoring large angle deltas
- Maintains full_rotations counter
- Returns cumulative shaft angle in radians

## PID Tuning

Modify in `main/main.c` under `init_motors()`:

```c
// Position PID
.pos_P = 15.0f,
.pos_I = 10.0f,
.pos_D = 0.01f,

// Velocity PID
.vel_P = 0.18f,
.vel_I = 0.2f,
.vel_D = 0.01f,
.vel_lpf_Tf = 0.02f,      // Low-pass filter time constant
.vel_output_ramp = 1200.0f, // Max voltage change per second
```

## Serial Commands

Connect at 115200 baud. Commands are case-sensitive.

| Command | Description |
|---------|-------------|
| `AP<angle>` | Motor A target (radians), e.g., `AP1.57` |
| `BP<angle>` | Motor B target (radians) |
| `RUN` | Start oscillation mode |
| `FREE` | Disable motors |
| `INIT` | Return to base position |
| `HELP` | Show commands |

## Differences from Arduino Version

| Feature | Arduino (SimpleFOC) | ESP-IDF |
|---------|---------------------|---------|
| PWM | LEDC/analogWrite | MCPWM (hardware) |
| I2C | Wire/Wire1 | i2c_master driver |
| FOC | SimpleFOC library | Custom implementation |
| Timing | millis() | esp_timer_get_time() |
| Tasks | loop() | FreeRTOS tasks |
