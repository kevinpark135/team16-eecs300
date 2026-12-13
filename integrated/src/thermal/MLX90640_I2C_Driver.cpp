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

#include <Arduino.h>
#include <Wire.h>
#include <cstddef>
#include "MLX90640_I2C_Driver.h"

using namespace std;

namespace {
const unsigned int status_register = 0x8000;
const unsigned int read_bytes = 32;

// The sensor sends each 16-bit word most-significant byte first.
void write_word(uint16_t word) {
  Wire.write(static_cast<uint8_t>(word >> 8));
  Wire.write(static_cast<uint8_t>(word & 0xFF));
}
} // namespace

int MLX90640_I2CRead(uint8_t device_address, unsigned int start_address,
                     unsigned int word_count, uint16_t *data) {
  if (word_count > 0 && data == nullptr) {
    return -1;
  }
  /*
   * The camera counts addresses in two-byte words. Wire counts bytes,
   * so each 32-byte read advances the camera address by 16 words.
   */
  unsigned int words_read = 0;
  while (words_read < word_count) {
    unsigned int chunk_words = word_count - words_read;
    if (chunk_words > read_bytes / 2) {
      chunk_words = read_bytes / 2;
    }
    const size_t chunk_bytes = chunk_words * 2;
    Wire.beginTransmission(device_address);
    write_word(static_cast<uint16_t>(start_address));
    if (Wire.endTransmission(false) != 0) {
      return -1;
    }
    const size_t received = Wire.requestFrom(device_address, chunk_bytes);
    if (received != chunk_bytes || Wire.available() < static_cast<int>(chunk_bytes)) {
      return -3;
    }
    for (unsigned int i = 0; i < chunk_words; ++i) {
      const int high_byte = Wire.read();
      const int low_byte = Wire.read();
      if (high_byte < 0 || low_byte < 0) {
        return -3;
      }
      data[words_read] = static_cast<uint16_t>((high_byte << 8) | low_byte);
      ++words_read;
    }
    start_address += chunk_words;
  }
  return 0;
}

int MLX90640_I2CWrite(uint8_t device_address, unsigned int write_address, uint16_t data) {
  Wire.beginTransmission(device_address);
  write_word(static_cast<uint16_t>(write_address));
  write_word(data);
  if (Wire.endTransmission() != 0) {
    return -1;
  }
  uint16_t readback = 0;
  const int status = MLX90640_I2CRead(device_address, write_address, 1, &readback);
  if (status != 0) {
    return status;
  }
  // The sensor changes its status bits itself; only stable registers can match.
  if (write_address != status_register && readback != data) {
    return -2;
  }
  return 0;
}
