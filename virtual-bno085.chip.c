#include "wokwi-api.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

typedef struct {
  i2c_dev_t i2c;
  uint32_t counter;
} chip_state_t;

uint8_t on_i2c_read(void *user_data) {
  chip_state_t *chip = (chip_state_t *)user_data;

  chip->counter++;

  double t = chip->counter * 0.2;
double signal = 30.0 * sin(t);

  int value = 128 + (int)signal;

  printf("Virtual BNO085: Tremor Signal = %d\n", value);

  return (uint8_t)value;
}

bool on_i2c_write(void *user_data, uint8_t data) {
  printf("Virtual BNO085 received: %d\n", data);
  return true;
}

bool on_i2c_connect(void *user_data, uint32_t address, bool read) {
  printf("Virtual BNO085 I2C connected\n");
  return true;
}

void on_i2c_disconnect(void *user_data) {
  printf("Virtual BNO085 I2C disconnected\n");
}

void chip_init() {
  chip_state_t *chip = malloc(sizeof(chip_state_t));
  chip->counter = 0;

  const i2c_config_t i2c_config = {
    .address = 0x4A,
    .scl = pin_init("SCL", INPUT_PULLUP),
    .sda = pin_init("SDA", INPUT_PULLUP),
    .connect = on_i2c_connect,
    .read = on_i2c_read,
    .write = on_i2c_write,
    .disconnect = on_i2c_disconnect,
    .user_data = chip
  };

  chip->i2c = i2c_init(&i2c_config);
}