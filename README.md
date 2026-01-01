# FOC Gimbal Controller - ESP-IDF

ESP-IDF port of the Arduino SimpleFOC dual-axis gimbal controller.

## Features

- FOC (Field Oriented Control) with SVPWM modulation
- Dual BLDC motor control with position/velocity loops
- AS5600 magnetic encoder support via I2C
- Serial command interface for real-time control
- Automatic oscillation mode for demonstration

## Hardware Requirements

- ESP32 (tested on LOLIN D32)
- 2x BLDC motors (7 pole pairs)
- 2x AS5600 magnetic encoders
- 2x 3-phase motor driver (e.g., DRV8313)
- 12V power supply

### Pin Configuration

| Function | Motor A | Motor B |
|----------|---------|---------|
| PWM U | GPIO 32 | GPIO 14 |
| PWM V | GPIO 33 | GPIO 27 |
| PWM W | GPIO 25 | GPIO 26 |
| Enable | GPIO 12 | GPIO 13 |
| Encoder SDA | GPIO 21 (I2C0) | GPIO 19 (I2C1) |
| Encoder SCL | GPIO 22 (I2C0) | GPIO 23 (I2C1) |

## Build & Flash

```bash
# Set up ESP-IDF environment
source /path/to/esp-idf/export.sh

# Configure (optional - to change pins)
idf.py menuconfig

# Build
idf.py build

# Flash
idf.py -p /dev/ttyUSB0 flash

# Monitor serial output
idf.py -p /dev/ttyUSB0 monitor
```

## Serial Commands

| Command | Description |
|---------|-------------|
| `AP<angle>` | Set Motor A target angle (radians) |
| `BP<angle>` | Set Motor B target angle (radians) |
| `RUN` | Start automatic oscillation mode |
| `FREE` | Disable motor control |
| `INIT` | Return motors to base position |
| `HELP` | Show available commands |

### Examples

```
AP1.57      # Set Motor A to 90 degrees (π/2 radians)
BP-0.5      # Set Motor B to -0.5 radians
FREE        # Disable motors
RUN         # Resume oscillation mode
```

## Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                      main.c                                  │
│  - Serial command processing                                 │
│  - Control mode state machine                               │
│  - Oscillation logic                                        │
└─────────────────┬───────────────────────────────────────────┘
                  │
┌─────────────────▼───────────────────────────────────────────┐
│                   bldc_motor                                 │
│  - MCPWM configuration                                      │
│  - FOC closed-loop control                                  │
│  - Position/velocity PID                                    │
└────────┬────────────────────────────┬───────────────────────┘
         │                            │
┌────────▼────────┐          ┌────────▼────────┐
│      foc        │          │     as5600      │
│  - SVPWM        │          │  - I2C encoder  │
│  - Clarke/Park  │          │  - Multi-turn   │
│  - Transforms   │          │    tracking     │
└─────────────────┘          └─────────────────┘
```

## PID Tuning

Default PID parameters (configured in `main.c`):

**Position Loop:**
- P: 15.0
- I: 10.0
- D: 0.01

**Velocity Loop:**
- P: 0.18
- I: 0.2
- D: 0.01
- LPF Tf: 0.02
- Output Ramp: 1200

Adjust these values in `main.c` under `init_motors()` to tune for your specific hardware.

## License

MIT License
