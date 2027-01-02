# Audi TT (8N) Cockpit Gateway (`tt_bsd_controller`)

A custom ESP32-based automotive gateway (**Rev 2.2**) for the Mk1 Audi TT (8N / PQ34) that bridges a 77 GHz Blind Spot Detection (BSD) radar system, dual steering-wheel haptic actuators, an Android head unit (TEYES), a smartphone companion app (BLE), and the factory Magneti Marelli M73 instrument cluster Driver Information System (FIS / ColorMFA) over 100 kbps Fault-Tolerant CAN.

## Progress & Live Vehicle Demos

Both FIS display zones have been verified on a 2001 Audi TT Roadster (8N) with a Magneti Marelli M73 cluster and ColorMFA:

| Top Radio Banner (Area A) | Full-Screen Navigation (Area B) |
| :---: | :---: |
| ![Top Radio Banner — AUDI TT / HELLO](images/hello_audi_tt.jpeg) | ![Full-Screen Navigation — 500 m Arrow & AUDI TT](images/Full_screen_navigation.jpeg) |
| Cyclic broadcast (`0x439`, `0x660`–`0x664`, `0x261`, `0x263`) rendering `AUDI TT` (top-left) and `HELLO` (top-right) simultaneously. | 8N-specific `0x6C0` / `0x6C1` TP 1.6 session (`53 8A` fullscreen claim, `0x57` write, `0x39` commit) rendering distance, maneuver arrow tiles, and `AUDI TT`. |

## Hardware Documentation (Rev 2.2)

- **Schematic (SVG):** [audi can.svg](hardware/fabrication/audi%20can.svg)
- **PCB Layout — Front (`F.Cu`):** [audi can-front.svg](hardware/fabrication/audi%20can-front.svg)
- **PCB Layout — Back (`B.Cu`):** [audi can-back.svg](hardware/fabrication/audi%20can-back.svg)

### Schematic
![Rev 2.2 Schematic](hardware/fabrication/audi%20can.svg)

### PCB Layout
| Front Copper (`F.Cu`) | Back Copper (`B.Cu`) |
| :---: | :---: |
| ![PCB Front Layout](hardware/fabrication/audi%20can-front.svg) | ![PCB Back Layout](hardware/fabrication/audi%20can-back.svg) |

## Hardware Architecture
- **MCU:** `ESP32-WROOM-32E-N4` running **ESP-IDF v5.4.1** (FreeRTOS dual-core)
- **CAN Transceiver:** `NXP TJA1055T/3` (ISO 11898-3 Low-Speed Fault-Tolerant CAN at 100 kbps via ESP32 TWAI) with `PESD1CAN` ESD/TVS protection
- **Main Harness Connector:** 18-pin `Molex Micro-Fit 3.0` (`J1`, `43045-1800`)
- **Haptic Drivers:** Dual `TI DRV2605LDGSR` (185 Hz LRA steering-wheel actuators on independent I2C buses: `I2C_NUM_0` & `I2C_NUM_1`, powered by isolated `3V3_HAPTIC` rail)
- **Vehicle Inputs:** 7× isolated active-LOW optocoupler inputs (`U9` / `U10` — `TLP293-4` topology) for:
  - Left & Right Turn Signals (12V)
  - Reverse Gear (12V)
  - Left & Right Yellow BSD Radar Indicators (5V switched-ground)
  - Left & Right Red BSD Critical Radar Indicators (5V switched-ground)
- **Ignition Sense (`ACC_SENSE`):** `GPIO 34` via `27 kΩ / 6.8 kΩ` voltage divider with `BAV99` clamp diode (`D14`)
- **Power Supply:** Automotive-protected 12V-to-5V buck (`TPSM53602RDAR`, TVS `SMBJ18CA`, polyfuse, `SS34` reverse-polarity diodes) + dual isolated 3.3V LDOs (`AMS1117-3.3` for `3V3_ESP` and `3V3_HAPTIC`) with diagnostic power LEDs
- **Connectivity:**
  - `UART2` (115200 baud) binary protocol link to TEYES Android head unit with `220 Ω` series resistors + `USBLC6-2SC6` ESD protection (`U12`)
  - `USB-C` (`CH340C` + `USBLC6-2SC6` ESD + dual `MMBT3904` auto-reset) for flashing and local `UART0` debug logging
  - `BLE` (NimBLE GATT) for companion app configuration, live diagnostics, and on-demand OTA trigger

## Key Features
- **Real-Time Haptic Engine (Core 1):** Independent NVS-backed haptic profiles (channel, waveform, intensity, repeat interval) for turn signals, forgotten-blinker reminders, yellow/red BSD alerts, reverse engagement, phone calls, and text messages. Automatically suppresses BSD/blinker haptics when Reverse is engaged.
- **Audi TT 8N FIS Display Bridge (Core 1):**
  - **Top Radio Zone (Area A):** Cyclic broadcast emulation (`0x439`, `0x660`–`0x664`, `0x261`, `0x263`) for track/media text with configurable truncation or marquee scrolling.
  - **Center Navigation/Alert Zone (Area B):** 8N-specific `0x6C0` / `0x6C1` TP 1.6 protocol (`0x52` region claim, `0x57` write, `0x39` commit) for turn-by-turn navigation, custom text alerts, and collision warning graphics.
  - Independent enable/disable toggles and auto-clear timeouts for both zones.
- **Android Head Unit Protocol (`UART2`, Core 0):** Framed binary protocol (`[STX=0x02] [OPCODE] [LEN] [PAYLOAD...] [CRC8] [ETX=0x03]`) supporting media text, navigation symbols, center messages, FIS release, collision warnings, and haptic triggers.
- **BLE Configuration & Diagnostics (Core 0):** Read/write settings to NVS, live health telemetry (I2C DRV2605L status, TWAI CAN state, optocoupler states, UART2 link heartbeat), and an on-demand hardware self-test routine.
- **Dual-OTA Updates (Core 0):** On-demand Wi-Fi OTA update mode (`ota_0` / `ota_1` with automatic rollback validation); Wi-Fi remains disabled during normal driving.

## Pinout Summary
| Function | ESP32 Pin / Peripheral |
| :--- | :--- |
| Left Haptic (`DRV2605L`) | `I2C_NUM_0`: SDA `GPIO 21`, SCL `GPIO 22` |
| Right Haptic (`DRV2605L`) | `I2C_NUM_1`: SDA `GPIO 18`, SCL `GPIO 19` |
| Fault-Tolerant CAN (`TJA1055T/3`) | TWAI: TX `GPIO 14`, RX `GPIO 13` |
| Head Unit Serial (`UART2`) | TX `GPIO 17`, RX `GPIO 16` |
| Left / Right Turn Signal Inputs | `GPIO 25`, `GPIO 26` |
| Reverse Gear Input | `GPIO 33` |
| Left / Right Red BSD Inputs | `GPIO 27`, `GPIO 32` |
| Left / Right Yellow BSD Inputs | `GPIO 5`, `GPIO 4` |
| Ignition Sense (`ACC_SENSE`) | `GPIO 34` (input-only) |

## Repository Structure
```text
├── docs/                                # Protocol references (AUDI_CAN_SPEC.md, DDP_TP16_PROTOCOL.md, etc.)
├── firmware/                            # ESP-IDF v5.4.1 project source & components
├── hardware/
│   └── fabrication/                     # Rev 2.2 fabrication & rendered documentation
│       ├── audi can.svg                 # Rev 2.2 full schematic (SVG)
│       ├── audi can-front.svg           # Rev 2.2 front copper (F.Cu) layout
│       └── audi can-back.svg            # Rev 2.2 back copper (B.Cu) layout
├── images/                              # Live vehicle progress & test photos
│   ├── hello_audi_tt.jpeg                # Top radio banner demo (Area A)
│   └── Full_screen_navigation.jpeg      # Full-screen navigation demo (Area B)
├── legacy_candip/                       # Initial ATmega162 + SJA1000 development board test code
├── .gitignore
├── LICENSE
└── README.md