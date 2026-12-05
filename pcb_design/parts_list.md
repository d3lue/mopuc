# Puc board parts list

Parts list for the custom puc board in this folder. The board design is still in progress and is not in the repo yet.
The pucs built so far use a ProMicro nRF52840 with a stacked sensor board instead.

## 1. Core ICs & Modules

| Ref | Component | Recommended Part Number | Package | Purpose & SlimeVR Notes |
|---|---|---|---|---|
| U1 | nRF52840 BLE/ESB Module | Raytac MDBT50Q-1MV2 (or Holyiot-18010-nRF52840) | SMD Module | Pre-certified 2.4 GHz radio + MCU. Place antenna edge flush with PCB edge. |
| U2 | 6-Axis IMU | TDK InvenSense ICM-45688-P | LGA-14 (2.5×3 mm) | Primary motion sensor. Wire via SPI + INT1 for Wake-on-Motion (WoM). |
| U3 | 3-Axis Magnetometer | QST QMC6309 | LGA-12 (2×2 mm) | Compass sensor on dedicated I²C bus. Place far from battery/charging traces. |
| U4 | Always-On 3.3V LDO | Diodes Inc. AP2112K-3.3TRG1 | SOT-23-5 | Powers U1 (nRF52840) continuously (EN tied to VBAT). |
| U5 | Switched Sensor 3.3V LDO | Diodes Inc. AP2112K-3.3TRG1 | SOT-23-5 | Powers U2 & U3. Connect EN to an nRF52840 GPIO to cut sensor power in deep sleep. |
| U6 | LiPo Battery Charger | Microchip MCP73831T-2ACI/OT | SOT-23-5 | Charges your 300 mAh LiPo from 5V dock pins. STAT pin connects to nRF52840 GPIO. |
| Q1 | Load-Sharing P-MOSFET | Diodes Inc. DMG2305UX-7 (or SI2301CDS) | SOT-23 | Lets the 5V dock power the puc directly while charging the battery cleanly. |
| D1 | Schottky Diode | ON Semi MBR120VLSFT1G | SOD-123 | Prevents battery current from back-feeding into the 5V dock pins. |

## 2. Timing & Indicators

| Ref | Component | Value / Spec | Package | Purpose |
|---|---|---|---|---|
| Y1 | 32.768 kHz Crystal | 32.768 kHz, ±20 ppm, 12.5 pF load (e.g., Epson FC-135) | SMD 3.2×1.5 mm | Required by Zephyr/SlimeVR for low-power sleep and accurate ESB radio timing. |
| LED1 | Status LED | Green or Blue SMD LED | 0603 | SlimeVR status indicator (pairing, calibration, charging, low battery). |
| SW1 | Reset Button (Optional) | Tactile Micro Switch (e.g., PTS810) | SMD 4.2×3.2 mm | Optional if you route RESET to a bottom dock pogo pad instead. |

## 3. Resistors (All 0402, 1%, 1/16W)

| Ref | Value | Qty | Purpose |
|---|---|---|---|
| R1 | 6.8 kΩ | 1 | Sets MCP73831 charge current to ~147 mA (safe 0.5C rate for a 300 mAh LiPo). |
| R2 | 806 kΩ | 1 | Top resistor of Nice!Nano battery voltage divider (VBAT -> AIN). |
| R3 | 2 MΩ | 1 | Bottom resistor of Nice!Nano battery voltage divider (AIN -> GND). |
| R4, R5 | 4.7 kΩ | 2 | I²C pull-up resistors (SDA and SCL) for the QMC6309 magnetometer. |
| R6 | 10 kΩ | 1 | Pull-down on U5 (EN pin) so sensors stay off until nRF52840 boots. |
| R7 | 100 kΩ | 1 | Pull-down on Q1 gate for the 5V dock load-sharing circuit. |
| R8 | 1 kΩ | 1 | Current-limiting resistor for LED1 (adjust higher for dimmer LED / longer battery). |

## 4. Capacitors (All 0402, X5R/X7R, ≥10V Rated)

| Ref | Value | Qty | Placement & Purpose |
|---|---|---|---|
| C1, C2 | 18 pF (C0G/NP0) | 2 | Load capacitors for the 32.768 kHz crystal Y1 (XL1 and XL2 to GND). (Verify exact value with chosen crystal datasheet). |
| C3, C4 | 4.7 µF | 2 | Input and output bulk capacitors for LiPo charger U6 (VBAT and 5V_DOCK). |
| C5, C6 | 1 µF | 2 | Input/output decoupling for always-on 3.3V LDO U4. |
| C7, C8 | 1 µF | 2 | Input/output decoupling for switched sensor 3.3V LDO U5. |
| C9 | 2.2 µF | 1 | Bulk decoupling capacitor for ICM-45688-P (VDD). |
| C10, C11, C12 | 0.1 µF (100 nF) | 3 | High-frequency bypass capacitors placed immediately next to ICM-45688-P (VDD, VDDIO) and QMC6309 (VDD). |

## 5. Connectors & PCB Finish (No BOM Part Needed)

- Battery Connection: Direct 2.0 mm gold solder pads (VBAT+ and GND) on the PCB edge for soldering your 300 mAh LiPo wires directly (saves height and space over a JST connector).
- Dock Interface: 6× circular 1.5 mm exposed copper pads on the bottom layer (5V_DOCK, GND, SWDIO, SWDCLK, 3V3, RESET) for pogo-pin charging and firmware flashing.
- PCB Spec: 4-Layer, 0.8 mm thickness, ENIG (Gold) surface finish (essential so pogo pins don't wear through the pads).
