# Pawbo V1 wiring diagram

This diagram matches the pin assignments in `PawboV1RoundEyesAlarm.ino` and `PIN-WIRING.md` for the Massmore ESP32 38-pin board.

```mermaid
flowchart LR
  E[Massmore ESP32]
  L[TFT left ST7789]
  R[TFT right ST7789]
  T[Touch 1 - Eyes]
  T2[Touch 2 - Pages]
  BL[Left button]
  BR[Right button]
  P[PCA9685 at 0x40]
  S[8 servo motors]
  SP[Separate servo supply]
  D[DFPlayer Mini]
  LS[Speaker]
  G[Common ground]

  E -->|GPIO18 SCK| L
  E -->|GPIO23 MOSI| L
  E -->|GPIO4 RST| L
  E -->|GPIO2 DC| L
  E -->|GPIO32 CS| L

  E -->|GPIO19 SCK| R
  E -->|GPIO26 MOSI| R
  E -->|GPIO16 RST| R
  E -->|GPIO17 DC| R
  E -->|GPIO33 CS| R

  T -->|OUT to GPIO35| E
  T2 -->|OUT to GPIO34| E
  E -->|GPIO25 input| BL
  E -->|GPIO27 input| BR
  BL -->|other side| G
  BR -->|other side| G

  E -->|GPIO21 SDA / GPIO22 SCL| P
  P -->|CH0 to CH7| S
  SP -->|positive to V+| P
  SP -->|negative| G
  P -->|VCC 3.3 V| E

  D -->|TX to GPIO13 RX2| E
  E -->|GPIO14 TX2 through 1 kΩ to RX| D
  D -->|SPK1 and SPK2| LS

  E ---|3.3 V| L
  E ---|3.3 V| R
  E ---|3.3 V| T
  E ---|3.3 V| T2
  E ---|5 V| D
  E --- G
  L --- G
  R --- G
  T --- G
  T2 --- G
  D --- G
  P --- G
```

## Power and wiring notes

- TFT1 and TFT2 use separate SPI signals in this V1 firmware. Do not wire them to the shared-SPI arrangement used by the touch-TFT test sketch.
- Connect both button signal wires to their assigned GPIO. Connect the other side of each normally-open button to GND; firmware enables the internal pull-ups.
- If GPIO25 is still wired to the onboard amplifier or GPIO27 to the motor circuit, disconnect that old signal before using those GPIOs for buttons.
- Connect PCA9685 `VCC` to ESP32 3.3 V for logic. Connect PCA9685 `V+` to a separate supply rated for the servos. Join that supply's negative terminal to ESP32 GND.
- Set PCA9685 `OE` LOW if the board exposes it. Use PCA9685 channels `CH0–CH7` for Servo 1–8.
- Power DFPlayer Mini from 5 V. Connect its speaker only between `SPK1` and `SPK2`, not to GND.
- TFT `BL`/`BLK` can connect to 3.3 V only when the module specifies a 3.3 V active-high backlight input.
