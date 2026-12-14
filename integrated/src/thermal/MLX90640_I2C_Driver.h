/**
   @copyright (C) 2017 Melexis N.V.

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

       http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

*/
// Team 16 adapted this driver for the shared ESP32 bus and 32-byte reads.
#ifndef TEAM16_EECS300_INTEGRATED_SRC_THERMAL_MLX90640_I2C_DRIVER_H
#define TEAM16_EECS300_INTEGRATED_SRC_THERMAL_MLX90640_I2C_DRIVER_H

#include <stdint.h>

/*
 * REQUIRES: data has room for word_count words; addresses are sensor word addresses.
 * MODIFIES: data and Wire.
 * EFFECTS: Returns 0 on success, -1 on a bus error, or -3 on a short read.
 */
int MLX90640_I2CRead(uint8_t device_address, unsigned int start_address,
                     unsigned int word_count, uint16_t *data);
// EFFECTS: Returns 0 on success, or -1/-2/-3 for bus/readback/read errors.
int MLX90640_I2CWrite(uint8_t device_address, unsigned int write_address, uint16_t data);

#endif // TEAM16_EECS300_INTEGRATED_SRC_THERMAL_MLX90640_I2C_DRIVER_H
