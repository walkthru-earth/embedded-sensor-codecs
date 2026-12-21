# Third-party notices

This repository contains no third-party code, so no third-party license
applies to it. All of it is Walkthru.Earth code under CC-BY-4.0, see
[`LICENSE`](LICENSE) and [`NOTICE`](NOTICE).

When a third-party file is added, list it in the first table with its
license, copyright and upstream version, keep its own license text and
headers next to it, and change `license` in `idf_component.yml` to an SPDX
expression that names both licenses.

## Third-party code

| Component | Location | License | Copyright |
| :--- | :--- | :--- | :--- |
| None | | | |

## Origin of every file

Audited on 2026-12-18. Each source file of release 1.0.0 was first written in the
[opensensor-space-firmware](https://github.com/walkthru-earth/opensensor-space-firmware)
repository by Walkthru.Earth and copied here from its commit
`d6941703c8fd32178350dc23b806dfa722454d8b`. The git history of each firmware
file shows no import from another project, and the firmware
`THIRD_PARTY_NOTICES.md` lists none of them.

| File here | Firmware source | First firmware commit | Written from |
| :--- | :--- | :--- | :--- |
| `include/embedded_sensor_codecs/pms_frame.h`, `src/pms_frame.cpp` | `firmware/common/sensors/src/pms_frame.h`, `pms_frame.cpp` | `647c9a6` (2026-09-08, in the CoreS3 sketch), moved in `b740a68` | Plantower PMSA003 and PMS5003T datasheets |
| The PMS variant table, auto detection, command encoders and answer, and `check_variant()` in `pms_frame.h`, `pms_frame.cpp` and `pms_status.h` | none, written here for 1.2.0 | | Plantower PMS5003 V2.3 and PTQ3004 V1.0, PMS5003T PTQ3007 V1.1, PMS5003S V2.2, PMS5003ST V2.6, PMSA003 V2.6, PMS7003 V2.2, PMS7003M V2.5 and PMS9103M PTQ3064 V1.2 data manuals, and the PMSX0XX V1.2 distributor manual for the 24-byte frame. The detection rule is our own. No Plantower or library code |
| The PMS command answer window (`note_command_sent()`, `answer_expected()`, `pms_command_expects_answer()`, `kAnswerWindowBytes`) in `pms_frame.h` and `pms_frame.cpp`, `tests/test_pms_answer.cpp` with its reference copy of the release 1.0.0 parser, `tests/negative/dropped_pms_answer_check.cpp` | none, written here for 1.2.0 | | Plantower PMS5003 PTQ3004-2015 V1.0 (2019-07-31) section 16 (Appendix B) items 2 and 3, and the command answer lists of the other manuals in the row above. The window bound is our own. No Plantower or library code |
| `include/embedded_sensor_codecs/pms_status.h` | `firmware/common/sensors/src/pms_status.h` | `75ab4a4` (2026-11-18) | OpenSensor row status rule, no external source |
| `include/embedded_sensor_codecs/sen6x.h` | `firmware/common/sensors/src/os_sen6x.h` | `95f69f5` (2026-11-17) | Sensirion SEN6x datasheet version 1.0, sections 4.3 to 4.8. No Sensirion driver code |
| `include/embedded_sensor_codecs/ltr553.h` | `firmware/common/sensors/src/os_ltr553.h` | `a02cb8e` (2026-09-08) | Lite-On LTR-553ALS-WA datasheet Rev 1.0 |
| `include/embedded_sensor_codecs/max17048.h` | `firmware/common/sensors/src/os_max17048.h` | `d2a840c` (2026-10-16) | Analog Devices MAX17048/MAX17049 datasheet |
| `include/embedded_sensor_codecs/module.h` | parts of `firmware/common/logger/src/os_sensor_module.h` | `9478602` (2026-10-26) | OpenSensor plugin contract, no external source |
| `include/embedded_sensor_codecs/sensirion_crc.h` | none, written here for 1.2.0. The CRC moved out of `sen6x.h` | | Sensirion SPS30 datasheet version 2.0 section 6.2 and SEN6x datasheet version 1.0 section 4.6 |
| `include/embedded_sensor_codecs/sps30.h`, `tests/test_sps30.cpp` | none, written here for 1.2.0 | | Sensirion SPS30 datasheet version 2.0 (June 2023), sections 1, 2, 4 and 6. No Sensirion driver code |
| The SEN6x family part of `sen6x.h` (`Sen6xVariant`, `Sen6xField`, `Sen6xLayout`, `kLayouts`, `identify()`, `assume_variant()`, command gating, `read_values()`, `read_raw_values()`, the SHT heater, the CO2 factory reset, `stop_after_warm_reboot()` and the per variant status masks), `tests/test_sen6x_family.cpp` | none, written here | | Sensirion SEN6x datasheet version 1.0 (October 2026), sections 1, 4.3, 4.8 and tables 27, 29, 31 to 36, 43, 45, 48, 51, 52 and 60. No Sensirion driver code |
| `include/embedded_sensor_codecs/sen5x.h`, `tests/test_sen5x.cpp` | none, written here for 1.2.0 | | Sensirion SEN5x datasheet version 2 (March 2022), sections 1 to 6, the application notes "Read Mass and Number Concentrations" and "How to read RH/T, VOC, and NOx raw signals" (dates in the Datasheets table below), and the command comments of Sensirion's embedded-i2c-sen5x driver (commit 890335056283, 2025-11-05) for the member list of each command, the unknown values and the waits. No Sensirion driver code is copied |
| `include/embedded_sensor_codecs/sensirion_0x69.h`, `tests/test_sensirion_0x69.cpp`, `tests/fake_sensirion_bus.h` | none, written here for 1.2.0 | | Sensirion SEN5x datasheet version 2 section 6 and SPS30 datasheet version 2.0 section 6, Bosch BMI270 datasheet revision 1.6 (March 2026) sections 5 and 6.5 for the address note |
| `Sps30Variant`, `sps30_capabilities()`, `Sps30Identity` and `Sps30::identify()` in `sps30.h` | none, written here for 1.2.0 | | Sensirion SPS30 datasheet version 2.0 sections 4.3, 6.3.5 and 6.3.9 |
| `include/embedded_sensor_codecs/sgp4x.h`, `tests/test_sgp4x.cpp` | none, written here for 1.2.0 | | Sensirion SGP40 datasheet version 1.2 (February 2022) and SGP41 datasheet version 1.0 (December 2021), sections 1, 3 and 4. No Sensirion driver code and no Gas Index Algorithm code |
| `include/embedded_sensor_codecs/sfa30.h`, `tests/test_sfa30.cpp` | none, written here for 1.2.0 | | Sensirion SFA30 datasheet version 1.3 (D1, January 2025), sections 2 to 4, and SFA30 I2C interface description version 1.0 (D1, July 2022), section 2. No Sensirion driver code |
| `include/embedded_sensor_codecs/ens160.h`, `tests/test_ens160.cpp` | none, written here for 1.2.0 | | ScioSense ENS160 datasheet version 1.3 (SC-001224-DS-9, 2023-03-29), sections 5 to 16. No ScioSense driver code |
| `include/embedded_sensor_codecs/scd4x.h`, `tests/test_scd4x.cpp` | none, written here for 1.2.0 | | Sensirion SCD4x datasheet version 1.7 (April 2025), sections 2 and 3. No Sensirion driver code |
| `include/embedded_sensor_codecs/scd30.h`, `tests/test_scd30.cpp` | none, written here for 1.2.0 | | Sensirion SCD30 Interface Description version 1.0 D1 (May 2020), section 1, and SCD30 datasheet version 1.0 D1 (May 2020). No Sensirion driver code |
| `include/embedded_sensor_codecs/senseair_s8.h`, `tests/test_senseair_s8.cpp` | none, written here for 1.2.0 | | Senseair TDE2067 Modbus on Senseair S8 revision 3, checked against revision 6 (2023), Senseair S8 LP product specification PSP0126 revision 17, Modbus over Serial Line V1.02 section 6.2.2 for the CRC. No Senseair or Modbus library code |
| `include/embedded_sensor_codecs/mhz19.h`, `tests/test_mhz19.cpp` | none, written here for 1.2.0 | | Winsen MH-Z19B User's Manual version 1.2 section 7, MH-Z19C User's Manual version 1.2. No Winsen or library code |
| `include/embedded_sensor_codecs/sht4x.h`, `tests/test_sht4x.cpp` | none, written here for 1.2.0 | | Sensirion SHT4x datasheet version 7.3 (June 2026), and the 10 ms wait after 0x89 in Sensirion's embedded-i2c-sht4x (commit 1b6d714) and Adafruit_SHT4x (commit 76a06ed), read as a fact only. No Sensirion or Adafruit driver code |
| `include/embedded_sensor_codecs/sht3x.h`, `tests/test_sht3x.cpp` | none, written here for 1.2.0 | | Sensirion SHT3x-DIS datasheet version 7 (December 2022) and the SHT3x Electronic Identification Code note version 3 (January 2023). No Sensirion driver code |
| `include/embedded_sensor_codecs/sht2x.h`, `tests/test_sht2x.cpp` | none, written here for 1.2.0 | | Sensirion SHT20, SHT21, SHT25 datasheets version 5, the SHT2x CRC and Electronic Identification Code notes, TE HTU21D(F) datasheets HPC199_6 and HPC199_3, Silicon Labs Si7021-A20 datasheet revision 1.2 and Si7013-A20 datasheet revisions 1.1 and 1.3. No vendor driver code |
| `include/embedded_sensor_codecs/hdc1080.h`, `tests/test_hdc1080.cpp` | none, written here for 1.2.0 | | TI HDC1080 datasheet SNAS672A and HDC1050 datasheet SNAS658C. No TI driver code |
| `include/embedded_sensor_codecs/aht2x.h`, `tests/test_aht2x.cpp` | none, written here for 1.2.0 | | Aosong AHT10 datasheet version 1.2, AHT20 data sheet version 1.0 (May 2021) and manual version 1.1, and AHT21 datasheet version 1.0. No Aosong sample code |
| `include/embedded_sensor_codecs/climate_common.h`, `climate_identify.h`, `tests/test_climate_identify.cpp`, `tests/climate_fake_bus.h` | none, written here for 1.2.0 | | The datasheets above, TI INA219 datasheet SBOS448G and the Bosch BMP581 and BMP585 datasheets for the parts that share the addresses |
| `Ltr553::identify()`, `Ltr553Identity`, `Ltr553Error::UnknownRevision`, the public id constants and `Ltr553::kAddresses` in `ltr553.h` | none, written here for 1.2.0 | | Lite-On LTR-553ALS-WA datasheet Rev 1.0 (PART_ID and MANUFAC_ID) and LTR-559ALS-01 datasheet Rev B for the shared id bytes |
| `Max17048::kAddresses` in `max17048.h` | none, written here for 1.2.0 | | Analog Devices MAX17048/MAX17049 datasheet 19-6171 Rev 7, Slave Address |
| `Rename`, the rename `resolve()` overloads and `slots_disjoint()` in `module.h` | none, written here for 1.2.0 | | OpenSensor plugin contract, no external source |
| `include/embedded_sensor_codecs/bosch_common.h`, `bme280.h`, `bme68x.h`, `bmp3xx.h`, `bmp5xx.h`, `bosch_identify.h`, `tests/bosch_fake_bus.h`, `tests/test_bme280.cpp`, `tests/test_bme68x.cpp`, `tests/test_bmp3xx.cpp`, `tests/test_bmp5xx.cpp`, `tests/test_bosch_identify.cpp` | none, written here for 1.2.0 | | The Bosch Sensortec datasheets listed below, the TI TCA9548A datasheet and the Sensirion SHT4x datasheet. Register widths, the BME68x variant id values and the Sensor API behaviours named in the Bosch section below were read from the Bosch Sensor APIs as facts, and test vectors were checked against them. No Bosch driver code and no BSEC |
| `include/embedded_sensor_codecs/i2c_scan.h`, `tests/test_i2c_scan.cpp` | none, written here for 1.2.0 | | The family headers of this library and the datasheets they cite, and the SMBus specification version 3.3 section 6.5.1 for the Quick Command note. No vendor or library code |
| `include/embedded_sensor_codecs/version.h`, `tests/`, `examples/`, build files and docs | written for this repository, tests ported from the firmware `tools/test_*.cpp` | | |

## Sensirion's own SEN63C driver

Sensirion publishes its C driver as
[Sensirion/embedded-i2c-sen63c](https://github.com/Sensirion/embedded-i2c-sen63c)
under BSD-3-Clause. Walkthru.Earth keeps an unmodified fork at
[walkthru-earth/embedded-i2c-sen63c](https://github.com/walkthru-earth/embedded-i2c-sen63c).
`sen6x.h` is a separate C++ implementation from the datasheet and takes no
code from either, so the BSD-3-Clause terms do not apply here.

`sps30.h`, `sen5x.h`, `sensirion_0x69.h` and `sensirion_crc.h` were
written from the SPS30, SEN5x and SEN6x datasheets and application notes in
the same way and take no code from any Sensirion driver.
`scd4x.h` and `scd30.h` were written the same way from the SCD4x datasheet
and the SCD30 interface description.
`sgp4x.h` and `sfa30.h` were written from their datasheets in the same way.

The temperature and humidity headers `sht4x.h`, `sht3x.h`, `sht2x.h`,
`hdc1080.h`, `aht2x.h`, `climate_common.h` and `climate_identify.h` were
written from the datasheets listed below and take no code from any vendor
driver or sample program.

## Sensirion's Gas Index Algorithm

Sensirion turns SGP40 and SGP41 raw ticks into the VOC Index and NOx Index
with its Gas Index Algorithm, which is separately licensed vendor code.
`sgp4x.h` does not contain, copy or reimplement it and outputs raw ticks
only, so its license does not apply here.

## Bosch's own drivers and BSEC

Bosch Sensortec publishes C drivers for these parts under BSD-3-Clause.
Three are cited here.

| Driver | Version read |
| :--- | :--- |
| [boschsensortec/BME280_SensorAPI](https://github.com/boschsensortec/BME280_SensorAPI) | commit `c90d419492e26dd95586598a794e65eb2760753a` (2024-11-05, 8 commits after `bme280_v3.5.1`) |
| [boschsensortec/BME68x_SensorAPI](https://github.com/boschsensortec/BME68x_SensorAPI) | v4.4.8, commit `80ea120` |
| [boschsensortec/BMP3_SensorAPI](https://github.com/boschsensortec/BMP3_SensorAPI) | `bmp3_v2.0.6`, commit `db4cf8e` |

The Bosch headers here are a separate C++ implementation written from the
datasheets and take no code from any Bosch driver, so the BSD-3-Clause terms
do not apply here. The headers cite these drivers by file and line for how
they behave, as facts. `bme280.c` and `bmp3.c` clamp temperature and
pressure to the operating range, `bme68x.c` caps the heater target at
400 °C and divides by 1000 in its integer heater formula, `bmp3.c` refuses
a normal mode period that is not longer than one conversion, and the int32
cube term of the `bme68x.c` pressure formula overflows from about
1065 hPa with the trim words of `tests/test_bme68x.cpp`. During review the
dig_H3, par_h3, PAR_P4, pressure branch and overflow vectors of the tests
were compared with these drivers outside this repository. This repository
builds no Bosch code. Two facts come from the BME68x Sensor API because
the datasheets do not state them. The signedness of each BME68x
calibration word is the type of its `bme68x_calib` member. For `variant_id` at 0xF0,
`bme68x_defs.h` names 0x00 `BME68X_VARIANT_GAS_LOW` and 0x01
`BME68X_VARIANT_GAS_HIGH`, and `bme68x.c` uses the gas high formula only
for 0x01 and the gas low formula for every other value. The API does not
name the BME680 at all, so reading 0x00 as a BME680 is this project's
inference. `bme68x.h` says so where it uses them.

BSEC, the Bosch library that computes an IAQ index from the BME68x, is
closed source. Nothing here implements or imitates it, and no header claims
an IAQ index.

## Datasheets

Datasheets are cited for facts such as register addresses, command ids,
scale factors and timings. Facts are not copied code.

| Part | Document |
| :--- | :--- |
| Plantower PMS family | PMS5003 data manual V2.3 and PTQ3004-2015 V1.0, PMS5003T PTQ3007-2015 V1.1, PMS5003S V2.2, PMS5003ST V2.6, PMSA003 V2.6, PMS7003 V2.2, PMS7003M V2.5, PMS9103M PTQ3064 V1.2, and the PMSX0XX V1.2 distributor manual (Shanghai One-xin) for the 24-byte PMS2003 and PMS3003 frame |
| Sensirion SEN6x | SEN6x datasheet, version 1.0, October 2026 |
| Sensirion SEN6x product type text | Doc comments of [embedded-i2c-sen63c](https://github.com/Sensirion/embedded-i2c-sen63c) at `dcde7ca` and [python-i2c-sen66](https://github.com/Sensirion/python-i2c-sen66) at `413f77f`, cited only for the text without `0x` they list for all six members. No code taken |
| Sensirion SPS30 | SPS30 datasheet, version 2.0 (D1), June 2023 |
| Sensirion SEN5x | SEN5x datasheet, version 2 (D1), March 2022. Application notes "Read Mass and Number Concentrations" and "How to read RH/T, VOC, and NOx raw signals". Neither page shows a date. The SEN55 product page lists them as 11/2022 and 03/2023, and their PDF metadata says 2022-02-23 and 2023-06-28. The raw note file name says v2 D1. Comments of `sen5x_i2c.h` and `sen5x_i2c.c` in github.com/Sensirion/embedded-i2c-sen5x at commit 890335056283b0efb51c921fc06a0c1626a19953 (2025-11-05), read for facts only |
| Bosch BMI270 | BMI270 datasheet, revision 1.6, March 2026 (BST-BMI270-DS000-08), cited only for its 0x69 address and register write format |
| QST QMI8658A | QMI8658A datasheet, document 13-52-25, Rev A, 20 June 2022, as published by Waveshare, https://files.waveshare.com/wiki/common/QMI8658A_Datasheet_Rev_A.pdf, cited only for its 0x6B address (section 1.6, table 3) and its register map (table 19) in the 0x6B note of `sen6x.h` |
| Sensirion SGP40 | SGP40 datasheet, version 1.2, February 2022 |
| Sensirion SGP41 | SGP41 datasheet, version 1.0, December 2021 |
| Sensirion SFA30 | SFA30 datasheet, version 1.3 (D1), January 2025, and SFA30 I2C interface description, version 1.0 (D1), July 2022 |
| ScioSense ENS160 | ENS160 datasheet, version 1.3, SC-001224-DS-9, 2023-03-29 |
| Awinic AW9523B, ST LPS22HB, ST LPS25HB, Analog Devices ADXL345 | Checked only for what a gas sensor identify transaction does to them at a shared address. AW9523B datasheet V1.1.1 (May 2016), LPS22HB DocID027083 Rev 6, LPS25HB DocID027112 Rev 4, ADXL345 datasheet Rev. G (table 19) |
| Lite-On LTR-553ALS-WA | Datasheet Rev 1.0, as published by M5Stack for the CoreS3, https://m5stack.oss-cn-shenzhen.aliyuncs.com/resource/docs/datasheet/core/K128%20CoreS3/LTR-553ALS-WA.PDF |
| Lite-On LTR-559ALS-01 | Datasheet Rev B, effective 07/09/2014, https://optoelectronics.liteon.com/upload/download/DS86-2013-0003/LTR-559ALS-01_DS_V1.pdf. Used only for the fact that its address and id bytes match the LTR-553 |
| Analog Devices MAX17048 | MAX17048/MAX17049 datasheet, 19-6171 Rev 7, 11/16, https://www.analog.com/media/en/technical-documentation/data-sheets/MAX17048-MAX17049.pdf |
| Sensirion SCD40, SCD41, SCD43 | SCD4x datasheet, version 1.7, April 2025, https://sensirion.com/resource/datasheet/scd4x |
| Sensirion SCD30 | SCD30 Interface Description, version 1.0 D1, May 2020, https://sensirion.com/resource/user_guide/scd30/interface_description, and SCD30 datasheet, version 1.0 D1, May 2020 |
| Senseair S8 | TDE2067 Modbus on Senseair S8, revision 3, and revision 6 (2023), and PSP0126 Senseair S8 LP product specification, revision 17, 2024 |
| Modbus RTU CRC | Modbus over Serial Line Specification and Implementation Guide V1.02, December 2006, section 6.2.2 |
| Winsen MH-Z19B | MH-Z19B User's Manual, version 1.2, valid from 2017-03-22, and version 1.0 for the older 0x99 layout |
| Winsen MH-Z19C | MH-Z19C User's Manual, version 1.2, issue 2021-05-14 |
| Microchip MCP4725 | Datasheet DS22039D, 2009, read only to say what the SCD4x and SCD30 identify writes do to it at a shared address |
| NXP PCA9685 | Product data sheet, Rev. 4, 16 April 2015, https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf, sections 7.1.1 and 7.2 and table 4, read only to say what the scan probes write to an 8 bit register part (`ScanHazard::ByteRegisterPart` in `i2c_scan.h`) |
| Sensirion SHT4x | SHT4x datasheet, version 7.3, June 2026, also for what the BMP5xx id reads do to an SHT4x at 0x46. The serial number wait in `sht4x_serial_number()` of github.com/Sensirion/embedded-i2c-sht4x `sht4x_i2c.c` line 436 at commit 1b6d7148a704618ff5fdedf3b13247f5cdc3f5e5 and `Adafruit_SHT4x::readSerial()` of github.com/adafruit/Adafruit_SHT4X `Adafruit_SHT4x.cpp` line 99 at commit 76a06edfa280a699da1c2f311bdeccb0bd5cee92, read for that number only |
| Sensirion SHT3x-DIS | SHT3x-DIS datasheet, version 7, December 2022, and SHT3x Electronic Identification Code application note, version 3, January 2023 |
| Sensirion SHT20, SHT21, SHT25 | SHT20, SHT21 and SHT25 datasheets, version 5, October 2022, SHT2x CRC Calculation note, and SHT2x Electronic Identification Code note, version 1.1, October 2009 |
| TE Connectivity (MEAS) HTU21D(F) | HTU21D(F) datasheets HPC199_6, October 2014, and HPC199_3, October 2013 |
| Silicon Labs Si7021-A20 | Si7021-A20 datasheet, revision 1.2, August 2016 |
| Silicon Labs Si7013-A20 | Si7013-A20 datasheet, revision 1.1, June 2015 (45 pages, section 5.6, table 20 and user register 3 for the heater), checked against revision 1.3, August 2016, pages 1 to 25 |
| Texas Instruments HDC1080, HDC1050 | HDC1080 datasheet SNAS672A, November 2015, revised January 2016, and HDC1050 datasheet SNAS658C, May 2015, revised December 2015 |
| Texas Instruments INA219 | INA219 datasheet SBOS448G, December 2015, for its addresses and pointer writes |
| Aosong (ASAIR) AHT10, AHT20, AHT21 | AHT10 datasheet (Chinese), version 1.2, AHT20 data sheet, version 1.0, May 2021 (file V1.0.03), AHT20 product manual, version 1.1, April 2020, AHT21 datasheet, version 1.0, May 2021 |
| Bosch Sensortec BMP280 | BST-BMP280-DS001-26, revision 1.26, October 2021 |
| Bosch Sensortec BME280 | BST-BME280-DS001-24, revision 1.24, February 2024 |
| Bosch Sensortec BME680 | BST-BME680-DS001-09, revision 1.9, February 2024 |
| Bosch Sensortec BME688 | BST-BME688-DS000-03, revision 1.3, February 2024 |
| Bosch Sensortec BMP388 | BST-BMP388-DS001-07, revision 1.7, November 2020 |
| Bosch Sensortec BMP390 | BST-BMP390-DS002-07, revision 1.7, March 2021 |
| Bosch Sensortec BMP581 | BST-BMP581-DS004-13, revision 1.13, April 2025 |
| Bosch Sensortec BMP585 | BST-BMP585-DS003-02, revision 1.2, March 2024 |
| SMBus | System Management Bus (SMBus) Specification, version 3.3, 12 May 2024, System Management Interface Forum, section 6.5.1 Quick Command, for the `probe` note of `i2c_scan.h` |
| Texas Instruments TCA9548A | SCPS207H, May 2012, revised September 2024, for what the Bosch id reads do to a switch at 0x76 or 0x77 |
