# I2C Driver from Scratch — ESP32

Register-level I2C master driver for ESP32, without `Wire.h` or any library.  
Drives a SSD1306 OLED display using only direct hardware register manipulation.

## What this demonstrates

| Skill | How it shows |
|---|---|
| Reading a datasheet | All register offsets come from ESP32 TRM chapter 11 |
| Timing calculations | SCL periods computed from APB clock in code, with comments |
| Open-drain bus | GPIO configured as OD + pull-up in `i2c_configure_gpio()` |
| Command sequencing | CMD0–CMD3 registers filled manually before each transaction |
| ACK/NACK handling | `i2c_wait_done()` checks `I2C_INT_ACK_ERR` flag |
| Peripheral drivers | SSD1306 init sequence from datasheet, zero Adafruit code |
| Portability | Swap `i2c_master.c` for STM32/NXP/Renesas equivalent, rest unchanged |

## Hardware

```
ESP32 GPIO21  ──── SDA ──── SSD1306
ESP32 GPIO22  ──── SCL ──── SSD1306
3.3V  ─── 4.7kΩ ─── SDA   (pull-up)
3.3V  ─── 4.7kΩ ─── SCL   (pull-up)
ESP32 3.3V    ──── VCC ──── SSD1306
ESP32 GND     ──── GND ──── SSD1306
```

Most 0.96" OLED modules include the pull-up resistors on the PCB.

## Project structure

```
i2c_driver/
├── include/
│   ├── i2c_master.h    — register map, command macros, API declarations
│   └── ssd1306.h       — display commands, framebuffer API
├── src/
│   ├── i2c_master.c    — Phase 1: pure register driver (init, write, read)
│   ├── ssd1306.c       — Phase 2: display driver using the I2C driver
│   └── main.c          — Phase 3: demo (splash, info, graphics, counter)
└── main/
    └── CMakeLists.txt  — ESP-IDF component registration
```

## Key implementation details

### I2C timing (100 kHz, 80 MHz APB clock)
```
period    = 80_000_000 / 100_000 = 800 cycles = 10 µs
SCL low   = 800 × 55% = 440 cycles ≈ 5.5 µs  (spec: ≥ 4.7 µs ✓)
SCL high  = 800 × 45% = 360 cycles ≈ 4.5 µs  (spec: ≥ 4.0 µs ✓)
```

### Command list for a write transaction
```
CMD0: RSTART          → START condition
CMD1: WRITE 1 byte    → address byte from TX FIFO (addr<<1 | 0)
CMD2: WRITE N bytes   → data from TX FIFO
CMD3: STOP            → release bus
```

### SSD1306 framebuffer layout
```
128 columns × 8 pages × 8 rows/page = 1024 bytes
buf[page * 128 + col], bit k = row (page*8 + k)
```

## Build

```bash
# With ESP-IDF (recommended)
idf.py set-target esp32
idf.py build
idf.py flash monitor

# With PlatformIO (adjust platformio.ini framework to espidf)
pio run --target upload
```

## Demo screens

1. **Splash** — project name + "No Wire.h, No Adafruit" banner
2. **I2C Config** — port, GPIO, frequency, address
3. **Graphics** — Bresenham lines, fill rect, outline rect, font
4. **Counter** — live transaction counter + progress bar (proves bus is live)
