/*
 * GY-91 wiring diagnostic (build with -DKLMS_DIAG=1).
 * 1. Idle level of every signal pin with pull-up and pull-down.
 * 2. I2C scan on SDA/SCL (NCS and CSB held high): finds MPU at 0x68/0x69 and
 *    BMP280 at 0x76/0x77 if power and the two clock/data wires are good.
 * 3. SPI WHO_AM_I tries in modes 0/3, at 100 kHz and 1 MHz, with MOSI/MISO
 *    as wired and swapped.
 */
#include <stdio.h>
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mpu9250.h"

static void pin_levels(void) {
    const int pins[] = {MPU_PIN_SCLK, MPU_PIN_MOSI, MPU_PIN_MISO, MPU_PIN_CS, MPU_PIN_BMP_CS};
    const char *names[] = {"SCL ", "SDA ", "SDO ", "NCS ", "CSB "};
    printf("[DIAG] pin idle levels (pull-up / pull-down):\n");
    for (int i = 0; i < 5; i++) {
        gpio_reset_pin(pins[i]);
        gpio_set_direction(pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
        vTaskDelay(pdMS_TO_TICKS(5));
        int up = gpio_get_level(pins[i]);
        gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
        vTaskDelay(pdMS_TO_TICKS(5));
        int dn = gpio_get_level(pins[i]);
        printf("[DIAG]   %s GPIO%-2d  %d / %d  %s\n", names[i], pins[i], up, dn,
               up == dn ? (up ? "<- held HIGH by module" : "<- held LOW by module") : "(floating)");
        gpio_set_pull_mode(pins[i], GPIO_FLOATING);
    }
}

static void i2c_scan(void) {
    gpio_set_direction(MPU_PIN_CS, GPIO_MODE_OUTPUT);     gpio_set_level(MPU_PIN_CS, 1);
    gpio_set_direction(MPU_PIN_BMP_CS, GPIO_MODE_OUTPUT); gpio_set_level(MPU_PIN_BMP_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    i2c_config_t c = {
        .mode = I2C_MODE_MASTER, .sda_io_num = MPU_PIN_MOSI, .scl_io_num = MPU_PIN_SCLK,
        .sda_pullup_en = 1, .scl_pullup_en = 1, .master.clk_speed = 100000,
    };
    i2c_param_config(I2C_NUM_0, &c);
    i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0);
    printf("[DIAG] I2C scan (SDA=GPIO%d SCL=GPIO%d):", MPU_PIN_MOSI, MPU_PIN_SCLK);
    int found = 0;
    for (int a = 0x08; a < 0x78; a++) {
        i2c_cmd_handle_t h = i2c_cmd_link_create();
        i2c_master_start(h);
        i2c_master_write_byte(h, (a << 1), true);
        i2c_master_stop(h);
        if (i2c_master_cmd_begin(I2C_NUM_0, h, pdMS_TO_TICKS(20)) == ESP_OK) {
            printf(" 0x%02X", a); found++;
            if (a == 0x68 || a == 0x69) {
                uint8_t reg = 0x75, id = 0;
                i2c_master_write_read_device(I2C_NUM_0, a, &reg, 1, &id, 1, pdMS_TO_TICKS(20));
                printf("(WHO_AM_I=0x%02X)", id);
            }
            if (a == 0x76 || a == 0x77) {
                uint8_t reg = 0xD0, id = 0;
                i2c_master_write_read_device(I2C_NUM_0, a, &reg, 1, &id, 1, pdMS_TO_TICKS(20));
                printf("(BMP id=0x%02X)", id);
            }
        }
        i2c_cmd_link_delete(h);
    }
    printf(found ? "\n" : " nothing found\n");
    i2c_driver_delete(I2C_NUM_0);
    gpio_reset_pin(MPU_PIN_MOSI); gpio_reset_pin(MPU_PIN_SCLK);
}

static uint8_t spi_whoami(int mosi, int miso, int mode, int hz) {
    spi_bus_config_t bus = { .sclk_io_num = MPU_PIN_SCLK, .mosi_io_num = mosi,
        .miso_io_num = miso, .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 16 };
    spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
    spi_device_interface_config_t dev = { .clock_speed_hz = hz, .mode = mode,
        .spics_io_num = MPU_PIN_CS, .queue_size = 1 };
    spi_device_handle_t d;
    spi_bus_add_device(SPI2_HOST, &dev, &d);
    spi_transaction_t w = { .length = 16, .flags = SPI_TRANS_USE_TXDATA, .tx_data = {0x6A, 0x10} };
    spi_device_polling_transmit(d, &w);          /* I2C_IF_DIS */
    spi_transaction_t t = { .length = 16, .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .tx_data = {0x75 | 0x80, 0} };
    spi_device_polling_transmit(d, &t);
    spi_bus_remove_device(d);
    spi_bus_free(SPI2_HOST);
    return t.rx_data[1];
}

void run_diag(void) {
    gpio_set_direction(MPU_PIN_BMP_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(MPU_PIN_BMP_CS, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    pin_levels();
    /* SPI DEVICE_RESET write: if MOSI/SCLK/NCS work, this clears a sticky
     * I2C_IF_DIS left by earlier SPI runs, so the chip shows up on I2C. */
    {
        spi_bus_config_t bus = { .sclk_io_num = MPU_PIN_SCLK, .mosi_io_num = MPU_PIN_MOSI,
            .miso_io_num = MPU_PIN_MISO, .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 16 };
        spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED);
        spi_device_interface_config_t dev = { .clock_speed_hz = 100000, .mode = 3,
            .spics_io_num = MPU_PIN_CS, .queue_size = 1 };
        spi_device_handle_t d;
        spi_bus_add_device(SPI2_HOST, &dev, &d);
        spi_transaction_t w = { .length = 16, .flags = SPI_TRANS_USE_TXDATA, .tx_data = {0x6B, 0x80} };
        spi_device_polling_transmit(d, &w);
        spi_bus_remove_device(d);
        spi_bus_free(SPI2_HOST);
        gpio_reset_pin(MPU_PIN_SCLK); gpio_reset_pin(MPU_PIN_MOSI);
        gpio_reset_pin(MPU_PIN_MISO); gpio_reset_pin(MPU_PIN_CS);
        vTaskDelay(pdMS_TO_TICKS(150));
        printf("[DIAG] sent SPI device reset\n");
    }
    i2c_scan();
    gpio_set_direction(MPU_PIN_BMP_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(MPU_PIN_BMP_CS, 1);
    const int modes[] = {0, 3}, hzs[] = {100000, 1000000};
    for (int sw = 0; sw < 2; sw++)
        for (int m = 0; m < 2; m++)
            for (int h = 0; h < 2; h++) {
                int mosi = sw ? MPU_PIN_MISO : MPU_PIN_MOSI, miso = sw ? MPU_PIN_MOSI : MPU_PIN_MISO;
                uint8_t id = spi_whoami(mosi, miso, modes[m], hzs[h]);
                printf("[DIAG] SPI %s mode %d %4d kHz: WHO_AM_I=0x%02X\n",
                       sw ? "MOSI/MISO swapped" : "as wired         ", modes[m], hzs[h] / 1000, id);
            }
    printf("[DIAG] done\n");
}
