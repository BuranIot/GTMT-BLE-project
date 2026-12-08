# Project_1 pin map (EFR32MG21, BRD4180B)

## Boards (set `BOARD_ID` at the top of `app.c` before building each one)

| Board | BOARD_ID | Sensor 1 (`t1`,`h1`) | Sensor 2 (`t2`,`h2`) | Wiring used |
|---|---|---|---|---|
| TH1 | 1 | AHT30 (I2C) | LSM6DS3 (SPI): `t2` + ax/ay/az, `h2` = nan | EXP7, EXP9 + EXP4, EXP6, EXP8, EXP11 |
| TH2 | 2 | AHT30 (I2C) | - (nan) | EXP7, EXP9 |
| TH3 | 3 | - (nan) | DHT11 (1-wire) | EXP6 (PC01) |

The device id (name `TH<n>`) comes from `BOARD_ID`, not from NVM3.
The AHT30 uses the same driver as the AHT20 (`Driver/sensor1`).


| Function | Peripheral | EFR32 pin | EXP header |
|---|---|---|---|
| LSM6DS3 MOSI / SDI | USART2 TX | PC00 | 4 |
| LSM6DS3 MISO / SDO | USART2 RX | PC01 | 6 |
| LSM6DS3 SCK / SPC | USART2 CLK | PC02 | 8 |
| LSM6DS3 CS | GPIO (manual) | PD02 | 11 (shared with LED0; EXP10/PC03 did not respond) |
| On-board LCD SI / SCLK | USART2 TX / CLK (shared with LSM6DS3, mode 0) | PC00 / PC02 | - |
| On-board LCD CS / EXTCOMIN / enable | GPIO | PC03 / PA00 / PD04 | - |
| DHT11 DATA (TH3 only) | TIMER0 CC0 capture + GPIO | PC01 | 6 |
| AHT20/AHT30 SCL | I2C0 | PB00 | 7 (shared with BTN0) |
| AHT20/AHT30 SDA | I2C0 | PB01 | 9 (shared with BTN1) |
| UART to PC TX | USART0 | PA05 | via USB VCOM |
| UART to PC RX | USART0 | PA06 | via USB VCOM |
| VCOM enable | GPIO | PD04 | - |
| Power | - | 3V3 | 20 |
| Ground | - | GND | 1 |

## Notes

- SPI: mode 3 (CPOL=1, CPHA=1), 1 MHz, MSB first. Driver: `Driver/sensor2/sensor2.c`.
- USART2 is shared with the on-board LCD (mode 0): sensor2 sets mode 3 before every transfer, `Driver/lcd/app_lcd.c` sets mode 0 again before every redraw. Both run only in the main loop.
- LSM6DS3TR-C (WHO_AM_I 0x6A) is accepted too; its temperature uses 256 LSB/°C.
- The LSM6DS3 has no humidity sensor, so `h2` is `nan` on TH1. On TH3 the DHT11 (`Driver/dht11`) fills `t2`/`h2`.
- I2C: AHT20 at address 0x38. Driver: `Driver/i2c/i2c.c` + `Driver/sensor1/sensor1.c`.
- UART: 115200 8N1. Driver: `Driver/uart/uart.c`.
- Power both sensors from 3.3 V only; tie all grounds together.
- EXP numbers checked against the SDK board config (brd4180b_brd4001a/brd4002a). EXP 15/16 are not connected on BRD4180B; EXP 17/19 are the kit board-ID bus, not EFR32 pins.
