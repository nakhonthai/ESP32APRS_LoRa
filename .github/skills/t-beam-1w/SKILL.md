---
name: t-beam-1w
description: Firmware development for the LilyGo T-Beam-1W (ESP32-S3 + SX1262 1W LoRa, L76K GNSS, SH1106 OLED, SD card, fan). Use when writing or debugging Arduino/PlatformIO code for this board — pin mapping, RF switch / LNA control, TX power, GNSS, power and battery limits. Not for T-Beam v1.x (SX1276/ESP32) or T-Beam Supreme.
---

# LilyGo T-Beam-1W (SX1262) — Firmware Skill

Source: LilyGo-LoRa-Series `docs/en/t_beam_1w_sx1262/t_beam_1w_sx1262.md`
Repo: https://github.com/Xinyuan-LilyGO/LilyGo-LoRa-Series
Schematic: `schematic/T-Beam-1W_V1.0.pdf` in the repo (check exact filename in repo)

## 0. Rules for the AI (read first)

1. Use ONLY the pins in section 3. Never invent or guess GPIOs.
2. Never generate code that transmits before the RF switch/LNA state is set (section 4). Wrong switch position during TX can destroy the PA.
3. Always remind the user to connect the antenna before powering/transmitting.
4. Do not assume the board charges the battery. It does not (section 6).
5. If a value is not in this file (e.g. TCXO voltage, exact RadioLib calls), say so and tell the user to check the official example / `utilities.h` in the repo. Do not make up numbers.
6. Target: ESP32-S3, Arduino framework. Prefer RadioLib for SX1262 unless the user says otherwise.
7. Keep answers short; give complete compilable snippets; use `Serial` over USB CDC.

## 1. Hardware overview

| Item | Detail |
|---|---|
| MCU | ESP32-S3, 16 MB flash, OPI PSRAM |
| LoRa | SX1262 + TCXO, external PA (+12 dBm gain) and LNA |
| Variants | 868 MHz module: 830–950 MHz / 433 MHz module: 400–520 MHz |
| Max output | 32 dBm (≈1.6 W peak) at SX1262 setting +22 dBm |
| Modulation | LoRa, FSK, GFSK, MSK, GMSK, OOK |
| Rate | LoRa 0.018–37.5 kbps, FSK 1.2–300 kbps |
| GNSS | L76K |
| Display | OLED SH1106, I2C 0x3C |
| Storage | microSD (shares SPI bus) |
| Extra | Cooling fan, NTC, 2 buttons, LEDs, QWIIC socket |
| Power | 7.4 V battery NP-F970 / NP-F550; USB-C 3.9–6 V |

## 2. Build settings

### Arduino IDE
| Option | Value |
|---|---|
| Board | ESP32S3 Dev Module |
| USB CDC On Boot | Enable |
| CPU Frequency | 240 MHz (WiFi) |
| Core Debug Level | None |
| USB DFU On Boot | Disable |
| Erase All Flash Before Sketch Upload | Disable |
| Flash Mode | QIO 80 MHz |
| Flash Size | 16MB (128Mb) |
| Arduino Runs On | Core1 |
| USB Firmware MSC On Boot | Disable |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |
| PSRAM | OPI PSRAM |
| Upload Speed | 921600 |
| Programmer | Esptool |

- Copy all folders from the repo `lib/` into the Arduino sketchbook libraries folder.
- In each example's `utilities.h`, uncomment `#define T_BEAM_1W_SX1262` (otherwise compile error).

### PlatformIO
- Open the whole `LilyGo-LoRa-Series` folder in VS Code.
- In `platformio.ini`: uncomment the board in `default_envs`, and uncomment exactly ONE `src_dir = ...` line.
- Upload via USB-C. The Micro-USB port is only for module firmware upgrade.
- If upload fails or the USB device keeps reconnecting: hold BOOT, press RST, release BOOT, then upload.

## 3. Pin map (GPIO)

| Function | GPIO | Free for user |
|---|---|---|
| UART1 TX (QWIIC) | 43 | yes |
| UART1 RX (QWIIC) | 44 | yes |
| I2C SDA (QWIIC) | 8 | no |
| I2C SCL (QWIIC) | 9 | no |
| SPI MOSI | 11 | no |
| SPI MISO | 12 | no |
| SPI SCK | 13 | no |
| SD CS | 10 | no |
| SD MOSI/MISO/SCK | shared with SPI bus | no |
| GNSS L76K TX | 6 | no |
| GNSS L76K RX | 5 | no |
| GNSS PPS | 7 | no |
| GNSS Wake-up | 16 | no |
| LoRa SCK/MISO/MOSI | shared with SPI bus | no |
| LoRa CS | 15 | no |
| LoRa RESET | 3 | no |
| LoRa DIO1 | 1 | no |
| LoRa BUSY | 38 | no |
| LoRa LDO EN (radio power) | 40 | no |
| LoRa Ctrl (LNA power) | 21 | no |
| Button 1 (BOOT) | 0 | no (customizable in app) |
| Button 2 | 17 | customizable |
| On-board LED | 18 | HIGH=on, LOW=off |
| NTC ADC | 14 | no |
| Battery ADC | 4 | no |
| Fan control | 41 | no |

Header pins marked with `*` are wired to internal modules — do not use them.

I2C: OLED SH1106 @ 0x3C (shared bus).
SPI bus is shared by LoRa, SD card (separate CS: LoRa=15, SD=10). Always deselect the other CS.

## 4. RF control — CRITICAL

**LDO EN (GPIO40)** — power of the radio module
- HIGH = radio ON, LOW = radio OFF. Must be HIGH before any radio init.

**Ctrl (GPIO21)** — LNA power
- RX: HIGH (LNA on)
- TX: LOW (LNA off)
- Sleep: LOW

**RF switch (SPDT, driven by SX1262 DIO2)**

| DIO2 | Ctrl | State |
|---|---|---|
| 1 | 0 | ANT↔TX, PA on, LNA off |
| 0 | 1 | ANT↔RX, PA off, LNA on |

- Configure SX1262 so DIO2 drives the RF switch (RadioLib: `radio.setDio2AsRfSwitch(true)`).
- Switch to TX path BEFORE transmitting. A wrong position during TX can damage the PA.
- Give the PA ramp/stabilization time before TX data: **> 800 µs** (SX1262 ramp time setting).
- TCXO: module uses TCXO; set TCXO voltage per the official example (not stated in doc — verify).

### Skeleton (verify against official example before shipping)
```cpp
#include <RadioLib.h>
#include <SPI.h>

#define LORA_SCK   13
#define LORA_MISO  12
#define LORA_MOSI  11
#define LORA_CS    15
#define LORA_RST    3
#define LORA_DIO1   1
#define LORA_BUSY  38
#define LORA_LDO_EN 40
#define LORA_CTRL  21   // LNA power

SX1262 radio = new Module(LORA_CS, LORA_DIO1, LORA_RST, LORA_BUSY);

void radioInit() {
  pinMode(LORA_LDO_EN, OUTPUT);
  digitalWrite(LORA_LDO_EN, HIGH);        // radio power on
  pinMode(LORA_CTRL, OUTPUT);
  digitalWrite(LORA_CTRL, LOW);           // safe default (TX path / LNA off)
  delay(10);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  // int st = radio.begin(freqMHz, bw, sf, cr, syncWord, powerDbm, preamble, tcxoV);
  // radio.setDio2AsRfSwitch(true);
}

void setRxMode() { digitalWrite(LORA_CTRL, HIGH); /* then radio.startReceive() */ }
void setTxMode() { digitalWrite(LORA_CTRL, LOW);  /* then radio.transmit()/startTransmit() */ }
```

## 5. TX power

Doc: SX1262 at +22 dBm (max) → module output maximum (32 dBm).
Measured reference at lower settings:

| Software setting | Module output |
|---|---|
| 5 dBm | 18 dBm |
| 0 dBm | 14 dBm |
| -5 dBm | 10 dBm |
| -6 dBm | 8.6 dBm |
| -9 dBm | 3 dBm |

- Values are bench measurements; instruments may differ slightly.
- Output power is NOT equal to the software value — the external PA adds gain. Always compute against the table, and default to a low setting for bench tests.
- Max input power the LNA tolerates: +15 dBm (never connect a strong source to the antenna port).
- Respect local regulations (frequency, power, duty cycle, licence class) when choosing frequency and power.

## 6. Power

- USB-C input: 3.9–6 V. **The board does NOT charge the external 7.4 V battery** — battery is discharge-only.
- Battery must supply ≥ 2 A discharge, otherwise battery protection may trip during high-power TX (symptom: sudden reset/power loss when transmitting).
- Battery voltage: ADC on GPIO4 (use a divider-aware conversion; check schematic for the ratio).
- Sleep current figures in the repo were measured at 7 V battery.
- Fan: GPIO41 — switch on during sustained high-power TX; use NTC (GPIO14) for temperature-based control.

## 7. Peripherals

- **GNSS L76K**: UART on GPIO5 (RX of ESP32 side per label "GNSS RX") / GPIO6 — check direction in schematic; PPS on GPIO7 (PPS LED flashes when pulse arrives, cannot be turned off); wake-up on GPIO16.
- **OLED SH1106**: I2C 0x3C on SDA=8, SCL=9. Use an SH1106 driver, not SSD1306 (offset differs).
- **SD**: SPI shared bus, CS=10.
- **LEDs**: user LED GPIO18; PPS LED (hardware, fixed); USB LED (on when USB connected, hardware).
- **Buttons**: BOOT(GPIO0), IO17 (user), RST.

## 8. Common faults checklist

| Symptom | Likely cause |
|---|---|
| Compile error about board/pins | `T_BEAM_1W_SX1262` not defined in `utilities.h` |
| Radio init fails | LDO EN (40) not HIGH, wrong CS/BUSY/DIO1/RST, SPI not started with correct pins |
| No RX / weak RX | Ctrl (21) not HIGH in RX, wrong frequency variant (433 vs 868) |
| TX weak or module hot/dead | Antenna missing, RF switch not in TX path, PA ramp too short |
| Reset when transmitting | Battery cannot deliver ≥2 A / protection trip |
| Won't flash / USB flickers | Enter download mode: hold BOOT + press RST |
| SD or LoRa random errors | Both CS asserted or SPI bus conflict |
| OLED garbled/shifted | Using SSD1306 driver instead of SH1106 |

## 9. Response style (for DeepSeek Flash)

- Answer in the user's language (Thai if the user writes Thai); keep code comments in English.
- Give one complete, minimal example per request; no unrelated boilerplate.
- State assumptions and anything marked "verify" explicitly.
- When asked for high-power TX code, include: antenna warning, Ctrl/RF-switch state, PA ramp time, battery ≥2 A note.