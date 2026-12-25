# Bosch BMI270 config file (vendor file, do not modify)

`bmi270_config.bin` is the 8192-byte `bmi270_config_file[]` array of Bosch Sensortec's BMI270 Sensor API, extracted
byte for byte. The BMI270 must receive it after every power-up before its accelerometer and gyroscope produce data.

| Item | Value |
| --- | --- |
| Source | https://github.com/boschsensortec/BMI270_SensorAPI, `bmi270.c`, branch master |
| Commit | `41129fcfe39c583ee5462d79195741945d51c1fe` (2025-06-18) |
| Downloaded | 2026-12-19 |
| SHA-256 | `2d75e68e343a13ff99be98261dfbd99d9e8c6f267da9e3c5aeb883276ad178db` |
| License | BSD-3-Clause, Copyright (c) 2023 Bosch Sensortec GmbH — see [LICENSE](LICENSE) |

Upload sequence (Bosch `bmi2.c`, `write_config_file`): PWR_CONF (0x7C) = 0, INIT_CTRL (0x59) = 0, then for each chunk
INIT_ADDR_0 (0x5B) = (index / 2) & 0x0F, INIT_ADDR_1 (0x5C) = (index / 2) >> 4, chunk → INIT_DATA (0x5E); INIT_CTRL = 1;
INTERNAL_STATUS (0x21) & 0x0F == 1 after ≥ 20 ms means initialised.
