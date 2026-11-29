#pragma once
/*
 * Minimal MPU-9250 / MPU-6500 accelerometer driver over SPI (ESP-IDF 5.x).
 * Target module: GY-91 (MPU-9250 + BMP280 on a shared SPI bus).
 *
 * The accelerometer is sampled at 1 kHz into the chip's FIFO; the host
 * drains the FIFO periodically, so no tight polling loop is needed.
 * Gyro and magnetometer are not used.
 */
#include <stdint.h>
#include "esp_err.h"

/* ---- Default wiring (ESP32-S3 SPI2 / FSPI default pins) ----------------
 * GY-91 pin  ->  ESP32-S3
 *   VIN      ->  3V3
 *   GND      ->  GND
 *   SCL      ->  SCLK   (GPIO 12)
 *   SDA      ->  MOSI   (GPIO 11)
 *   SAO/SDO  ->  MISO   (GPIO 13)
 *   NCS      ->  CS     (GPIO 10)   MPU-9250 chip select
 *   CSB      ->  GPIO 14 (driven high) BMP280 chip select, keep it off the bus
 * Override any of these with -D flags or by editing below.
 * ----------------------------------------------------------------------- */
#ifndef MPU_PIN_SCLK
#define MPU_PIN_SCLK    12
#endif
#ifndef MPU_PIN_MOSI
#define MPU_PIN_MOSI    11
#endif
#ifndef MPU_PIN_MISO
#define MPU_PIN_MISO    13
#endif
#ifndef MPU_PIN_CS
#define MPU_PIN_CS      10
#endif
#ifndef MPU_PIN_BMP_CS          /* -1 to leave unconnected */
#define MPU_PIN_BMP_CS  14
#endif

#define MPU_SAMPLE_RATE_HZ  1000
#define MPU_ACCEL_RANGE_G   8           /* +/-8 g full scale */

/* WHO_AM_I values */
#define MPU_WHOAMI_9250     0x71
#define MPU_WHOAMI_9255     0x73
#define MPU_WHOAMI_6500     0x70

/* Bus actually in use. mpu_init tries SPI first; if WHO_AM_I is not valid
 * (e.g. the SDO/MISO wire is open) it falls back to I2C on the same SCL/SDA
 * wires (address 0x68, 400 kHz) with NCS held high. */
typedef enum { MPU_BUS_SPI = 0, MPU_BUS_I2C = 1 } mpu_bus_t;
mpu_bus_t mpu_bus(void);

/* Initialise SPI bus and sensor. Returns ESP_ERR_NOT_FOUND if WHO_AM_I is
 * not a known MPU-6500/9250 family value. *whoami receives the raw ID. */
esp_err_t mpu_init(uint8_t *whoami);

/* Human-readable name for a WHO_AM_I value. */
const char *mpu_chip_name(uint8_t whoami);

/* Drain up to max_samples accelerometer samples from the FIFO into
 * ax/ay/az (in g). Returns number of samples read (0 if none), or -1 if the
 * FIFO overflowed (it is reset; samples were lost). */
int mpu_read_fifo(float *ax, float *ay, float *az, int max_samples);

/* Bring-up check: drain the FIFO for `seconds`, report the measured sample
 * rate and mean axes (a still board should give |a| close to 1 g). */
typedef struct {
    long samples;
    int overflows;
    float rate_hz;
    float mean_x, mean_y, mean_z, mean_mag, std_mag;
} MpuSelftest;
void mpu_selftest(int seconds, MpuSelftest *out);
