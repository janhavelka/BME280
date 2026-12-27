# BME280 Register and Timing Reference

Use the [Bosch BME280 datasheet](BME280_datasheet.pdf) for electrical limits,
compensation, handling and full protocol details. The cover and section 12
identify revision 1.24, February 2024 (BST-BME280-DS001-24). Some page
footers still show 1.23. This guide covers the library's I2C interface.

## 1) Bus addressing and transactions

Tie CSB to VDDIO before power-on. Pulling CSB low disables I2C until the
next power-on reset. Strap SDO to GND for the 7-bit address `0x76` or
VDDIO for `0x77`. Never leave it floating (sections 6.1 and 6.2).

A burst read uses a register pointer and a repeated START. Addresses
increment during reads. For writes, send one address/value pair per
register (sections 6.2.1 and 6.2.2).

## 2) Core registers (data + control)

The reset values below follow table 18.

| Address | Name | Access | Reset | Notes |
|---|---|---|---|---|
| 0xFE | hum_lsb | R | 0x00 |  |
| 0xFD | hum_msb | R | 0x80 |  |
| 0xFC | temp_xlsb | R | 0x00 |  |
| 0xFB | temp_lsb | R | 0x00 |  |
| 0xFA | temp_msb | R | 0x80 |  |
| 0xF9 | press_xlsb | R | 0x00 |  |
| 0xF8 | press_lsb | R | 0x00 |  |
| 0xF7 | press_msb | R | 0x80 |  |
| 0xF5 | config | R/W | 0x00 | tstandby + IIR filter; write from sleep because normal-mode writes may be ignored |
| 0xF4 | ctrl_meas | R/W | 0x00 | temp/press oversampling + mode |
| 0xF3 | status | R | 0x00 | bit3 measuring, bit0 im_update |
| 0xF2 | ctrl_hum | R/W | 0x00 | humidity oversampling; must write ctrl_meas after changing |
| 0xE0 | reset | W | 0x00 | write 0xB6 for soft reset (POR sequence) |
| 0xD0 | id | R | 0x60 | chip_id = 0x60 (BME280) |

### Notes on raw data formats
- Pressure raw is 20-bit: `press_msb[7:0]`, `press_lsb[7:0]`, `press_xlsb[7:4]`
- Temperature raw is 20-bit: `temp_msb[7:0]`, `temp_lsb[7:0]`, `temp_xlsb[7:4]`
- Humidity raw is 16-bit: `hum_msb[7:0]`, `hum_lsb[7:0]`

---

## 3) Calibration / trimming registers (must read at init)

| Address | Coefficient | Type |
|---|---|---|
| 0x88 / 0x89 | dig_T1 [7:0] ; [15:8] | unsigned short |
| 0x8A / 0x8B | dig_T2 [7:0] ; [15:8] | signed short |
| 0x8C / 0x8D | dig_T3 [7:0] ; [15:8] | signed short |
| 0x8E / 0x8F | dig_P1 [7:0] ; [15:8] | unsigned short |
| 0x90 / 0x91 | dig_P2 [7:0] ; [15:8] | signed short |
| 0x92 / 0x93 | dig_P3 [7:0] ; [15:8] | signed short |
| 0x94 / 0x95 | dig_P4 [7:0] ; [15:8] | signed short |
| 0x96 / 0x97 | dig_P5 [7:0] ; [15:8] | signed short |
| 0x98 / 0x99 | dig_P6 [7:0] ; [15:8] | signed short |
| 0x9A / 0x9B | dig_P7 [7:0] ; [15:8] | signed short |
| 0x9C / 0x9D | dig_P8 [7:0] ; [15:8] | signed short |
| 0x9E / 0x9F | dig_P9 [7:0] ; [15:8] | signed short |
| 0xA1 | dig_H1 [7:0] | unsigned char |
| 0xE1 / 0xE2 | dig_H2 [7:0] ; [15:8] | signed short |
| 0xE3 | dig_H3 [7:0] | unsigned char |
| 0xE4 / 0xE5[3:0] | dig_H4 [11:4] ; [3:0] | signed short |
| 0xE5[7:4] / 0xE6 | dig_H5 [3:0] ; [11:4] | signed short |
| 0xE7 | dig_H6 | signed char |

Read `0x88..0xA1` and `0xE1..0xE7` in two bursts after `im_update` clears.
The first burst includes the unused byte at `0xA0` and `dig_H1` at index
25. Sign-extend `dig_H4` and `dig_H5` from 12 bits after joining the
nibbles shown in table 16 (section 4.2.2).

## 4) Control and status fields

The chip accepts several equivalent bit patterns (tables 19–28). The
typed driver accepts only the named enum values. Use `101` for X16
oversampling, `100` for filter coefficient 16 and `01` for forced mode.

### Oversampling and mode

`ctrl_hum` (`0xF2`) holds `osrs_h` in bits 2–0. After changing it, write
`ctrl_meas` (`0xF4`) to latch the setting. That register holds `osrs_t`
in bits 7–5, `osrs_p` in bits 4–2 and `mode` in bits 1–0.

| Oversampling bits | Channel setting |
|---|---|
| 000 | Skipped |
| 001 | X1 |
| 010 | X2 |
| 011 | X4 |
| 100 | X8 |
| 101, 110, 111 | X16 |

Skipped temperature and pressure channels output `0x80000` and skipped
humidity outputs `0x8000`. Enabled channels can produce these same
numbers. Use the channel validity flags. The driver requires temperature
for compensation and rejects an all-skipped configuration.

| Mode bits | Chip mode |
|---|---|
| 00 | Sleep |
| 01 or 10 | Forced, then automatic return to sleep |
| 11 | Normal |

### Status (0xF3)

- Bit 3, `measuring`, clears when the result reaches the data registers.
  A clear bit alone can also mean normal-mode standby. Verify SLEEP mode
  in `ctrl_meas` before changing sleep-only settings.
- Bit 0, `im_update`, signals an NVM copy to image registers. This happens
  at power-on reset and before each conversion (table 21).

### Config (0xF5)
- Bits `[7:5]` = `t_sb` (standby time in normal mode)
- Bits `[4:2]` = `filter` (IIR filter)
- Bit `[0]` = `spi3w_en` (3-wire SPI enable; keep 0 for I2C)

| t_sb[2:0] | tstandby [ms] |
|---|---|
| 000 | 0.5 |
| 001 | 62.5 |
| 010 | 125 |
| 011 | 250 |
| 100 | 500 |
| 101 | 1000 |
| 110 | 10 |
| 111 | 20 |

| filter[2:0] | IIR filter coefficient |
|---|---|
| 000 | Filter off |
| 001 | 2 |
| 010 | 4 |
| 011 | 8 |
| 100, others | 16 |

Normal-mode writes to `config` may be ignored (section 5.4.6). The
driver requests sleep, then checks both status and mode in one
`0xF3..0xF4` read. An idle sensor still in another mode causes
`RESYNC_REQUIRED` before further settings or calibration access.

Skipping a temperature or pressure measurement preserves its IIR memory.
Writing the filter register resets that history (section 3.4.4). A full
settings apply writes `config` even for a mode-only change. The individual
mode and oversampling setters leave it untouched.

## 5) Soft reset and chip ID

### 5.1 Chip ID
- Read `0xD0` -> must be **0x60** for BME280.

### 5.2 Soft reset
- Write **0xB6** to register `0xE0` to perform a complete power-on-reset procedure.
- Writing any other value has no effect (per datasheet).

---

## 6) Measurement timing and readout

In section 9.1 the oversampling factors `T`, `P` and `H` are multipliers
(0, 1, 2, 4, 8 or 16). Omit the entire term for each skipped channel,
including its fixed overhead.

| Time in ms | Base | Temperature | Pressure | Humidity |
|---|---|---|---|---|
| Typical | 1 | 2 × T | 2 × P + 0.5 | 2 × H + 0.5 |
| Maximum | 1.25 | 2.3 × T | 2.3 × P + 0.575 | 2.3 × H + 0.575 |

`estimateMeasurementTimeUs()` gives the maximum for valid settings.
`estimateMeasurementTimeMs()` adds a 1 ms margin and rounds up.

- **Forced mode.** `requestMeasurement()` starts timing after the trigger
  write or when it detects an existing conversion. A staged forced job
  starts its wait on the first poll after the trigger. Poll promptly,
  even with zero callback budget. Once eligible, both paths check
  `measuring` before reading. With temperature and pressure X16 and
  humidity skipped, the maximum is 75.425 ms and the driver waits 77 ms.
- **Normal mode.** A chip cycle includes one conversion and one standby
  interval. To allow a full conversion after the request, the driver waits
  two conversion estimates plus the worst-case standby (nominal × 1.25,
  rounded up, table 1). The next eligible tick reads the latest completed
  result even if another conversion is running. Freshness assumes the
  sensor keeps cycling as configured.

Read pressure, temperature and humidity in one `0xF7..0xFE` burst.
Register shadowing keeps the result coherent during the burst (sections
3.3.4 and 4.1).

## 7) Calibration and reserved addresses

Table 18 labels `0xE1..0xF0` as calibration image space. Only
`0xE1..0xE7` is needed for the humidity coefficients in table 16.
Leave the remaining bytes untouched. Avoid writes to reserved or
undocumented addresses, including `0xA2..0xCF`, `0xD1..0xDF`, `0xF1`,
`0xF6` and `0xFF`. The raw diagnostic API does not enforce this rule.
