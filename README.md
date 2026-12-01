
# Ski-Trax

Ski-Trax is an embedded tracking node built around the Heltec WiFi LoRa 32 V3. The goal is a rugged device that skiers can use to find their friends/family on the slopes, without needing a phone with cell service.

<p align="center">
  <img src="images/ski-trax-in-hand.png" width="48%" alt="Ski-Trax handheld device">
  <img src="images/ski-trax-in-snow.png" width="48%" alt="Ski-Trax in the snow">
</p>

## Hardware Stack

- **Main MCU:** Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)
- **GNSS:** SparkFun MAX-M10S breakout (I2C)
- **Display:** Adafruit 2.2" TFT (ILI9341 driver) connected through the Adafruit EYESPI breakout (SPI)
- **IMU:** Adafruit BNO055 9-DOF sensor (I2C)
- **Barometer:** Adafruit BMP390 (I2C)
- **Inputs/Outputs:** Three external buttons, piezo buzzer, TFT backlight PWM

## Hardware Development

### Breadboard Prototype

<p align="center">
  <img src="images/ski-trax-breadboard-proto.png" width="80%" alt="Initial breadboard prototype">
</p>

### PCB Design

Custom two-layer PCB designed in KiCad to integrate the Heltec board, sensors, display, and user controls.

<p align="center">
  <img src="images/ski-trax-schematic.png" width="95%" alt="KiCad schematic">
</p>

<p align="center">
  <img src="images/ski-trax-pcb.png" width="48%" alt="KiCad PCB design">
  <img src="images/ski-trax-pcbs-on-table.png" width="48%" alt="Fabricated PCBs">
</p>

### Enclosure and Assembly

<p align="center">
  <img src="images/ski-trax-case-animation.gif" width="48%" alt="Enclosure design animation">
  <img src="images/ski-trax-internals.png" width="48%" alt="Internal electronics and assembly">
</p>

## Pin Assignments

| Function | Heltec GPIO | Notes |
|----------|-------------|-------|
| I2C SDA | 47 | Shared by MAX-M10S, BNO055, BMP390 |
| I2C SCL | 48 | Shared by MAX-M10S, BNO055, BMP390 |
| TFT SCK | 3 | Hardware SPI via EyeSPI ribbon |
| TFT MOSI | 4 | Hardware SPI via EyeSPI ribbon |
| TFT CS | 7 | |
| TFT D/C | 5 | |
| TFT RST | 6 | |
| TFT Backlight PWM | 2 | Driven with LEDC PWM |
| Button – Dim | 40 | Input with pull-up |
| Button – Buzzer | 41 | Input with pull-up |
| Button – Brighten | 42 | Input with pull-up |
| Piezo Buzzer | 39 | LEDC PWM output |

> Note: LoRa radio is built into the Heltec board.
