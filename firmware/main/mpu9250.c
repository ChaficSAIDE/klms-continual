#include "mpu9250.h"
#include <string.h>
#include "driver/spi_master.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>

static const char *TAG = "MPU";

/* Registers */
#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_FIFO_EN         0x23
#define REG_INT_ENABLE      0x38
#define REG_INT_STATUS      0x3A
#define REG_USER_CTRL       0x6A
#define REG_PWR_MGMT_1      0x6B
#define REG_PWR_MGMT_2      0x6C
#define REG_FIFO_COUNTH     0x72
#define REG_FIFO_R_W        0x74
#define REG_WHO_AM_I        0x75

#define READ_FLAG           0x80
#define FIFO_SIZE           512
#define BYTES_PER_SAMPLE    6           /* accel X,Y,Z, 16-bit each */
#define FIFO_OFLOW_BIT      0x10

/* SPI clock: the datasheet allows 1 MHz for all registers (20 MHz only for
 * sensor/FIFO reads). 1 MHz is ample for 1 kHz x 6 bytes. */
#define SPI_CLOCK_HZ        (1 * 1000 * 1000)

#define I2C_ADDR            0x68        /* AD0/SDO pulled low on the GY-91 */
#define I2C_PORT            I2C_NUM_0
#define I2C_CLOCK_HZ        400000

static spi_device_handle_t s_dev;
static float s_lsb_per_g;
static mpu_bus_t s_bus = MPU_BUS_SPI;

static esp_err_t reg_write(uint8_t reg, uint8_t val) {
    if (s_bus == MPU_BUS_I2C) {
        uint8_t b[2] = { reg, val };
        return i2c_master_write_to_device(I2C_PORT, I2C_ADDR, b, 2, pdMS_TO_TICKS(20));
    }
    spi_transaction_t t = {
        .length = 16,
        .flags = SPI_TRANS_USE_TXDATA,
        .tx_data = { reg & 0x7F, val },
    };
    return spi_device_polling_transmit(s_dev, &t);
}

/* Burst read, len <= FIFO_SIZE. */
static esp_err_t reg_read(uint8_t reg, uint8_t *out, size_t len) {
    if (len > FIFO_SIZE) return ESP_ERR_INVALID_SIZE;
    if (s_bus == MPU_BUS_I2C)
        return i2c_master_write_read_device(I2C_PORT, I2C_ADDR, &reg, 1, out, len,
                                            pdMS_TO_TICKS(50));
    static uint8_t tx[FIFO_SIZE + 1];
    static uint8_t rx[FIFO_SIZE + 1];
    memset(tx, 0, len + 1);
    tx[0] = reg | READ_FLAG;
    spi_transaction_t t = {
        .length = (len + 1) * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    esp_err_t err = spi_device_polling_transmit(s_dev, &t);
    if (err == ESP_OK) memcpy(out, rx + 1, len);
    return err;
}

const char *mpu_chip_name(uint8_t id) {
    switch (id) {
        case MPU_WHOAMI_9250: return "MPU-9250";
        case MPU_WHOAMI_9255: return "MPU-9255";
        case MPU_WHOAMI_6500: return "MPU-6500 (no magnetometer)";
        default:              return "unknown";
    }
}

mpu_bus_t mpu_bus(void) { return s_bus; }

static uint8_t uctl_base(void) { return s_bus == MPU_BUS_SPI ? 0x10 : 0x00; } /* I2C_IF_DIS */

static void fifo_reset(void) {
    reg_write(REG_USER_CTRL, uctl_base() | 0x04);  /* FIFO_RST */
    vTaskDelay(pdMS_TO_TICKS(1));
    reg_write(REG_USER_CTRL, uctl_base() | 0x40);  /* FIFO_EN  */
}

static int id_ok(uint8_t id) {
    return id == MPU_WHOAMI_9250 || id == MPU_WHOAMI_9255 || id == MPU_WHOAMI_6500;
}

static uint8_t spi_probe(void) {
    spi_bus_config_t bus = {
        .sclk_io_num = MPU_PIN_SCLK,
        .mosi_io_num = MPU_PIN_MOSI,
        .miso_io_num = MPU_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FIFO_SIZE + 1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 3,                      /* CPOL=1, CPHA=1 */
        .spics_io_num = MPU_PIN_CS,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &s_dev));
    s_bus = MPU_BUS_SPI;

    reg_write(REG_PWR_MGMT_1, 0x80);    /* device reset */
    vTaskDelay(pdMS_TO_TICKS(100));
    reg_write(REG_USER_CTRL, 0x10);     /* SPI only: disable I2C interface */
    reg_write(REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t id = 0;
    reg_read(REG_WHO_AM_I, &id, 1);
    if (id_ok(id)) return id;

    /* No valid answer (e.g. the SDO/MISO line is open). Reset the chip so
     * the sticky I2C_IF_DIS bit is cleared, then release the bus. */
    reg_write(REG_PWR_MGMT_1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(100));
    spi_bus_remove_device(s_dev);
    spi_bus_free(SPI2_HOST);
    gpio_reset_pin(MPU_PIN_SCLK); gpio_reset_pin(MPU_PIN_MOSI);
    gpio_reset_pin(MPU_PIN_MISO); gpio_reset_pin(MPU_PIN_CS);
    return id;
}

static uint8_t i2c_probe(void) {
    /* NCS high selects the I2C interface */
    gpio_set_direction(MPU_PIN_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(MPU_PIN_CS, 1);
    i2c_config_t c = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = MPU_PIN_MOSI,     /* GY-91 "SDA" */
        .scl_io_num = MPU_PIN_SCLK,     /* GY-91 "SCL" */
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_CLOCK_HZ,
    };
    i2c_param_config(I2C_PORT, &c);
    i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0);
    s_bus = MPU_BUS_I2C;
    vTaskDelay(pdMS_TO_TICKS(10));
    reg_write(REG_PWR_MGMT_1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t id = 0;
    reg_read(REG_WHO_AM_I, &id, 1);
    return id;
}

esp_err_t mpu_init(uint8_t *whoami) {
    /* Keep the BMP280 deselected so it never drives SDO */
    if (MPU_PIN_BMP_CS >= 0) {
        gpio_set_direction(MPU_PIN_BMP_CS, GPIO_MODE_OUTPUT);
        gpio_set_level(MPU_PIN_BMP_CS, 1);
    }

    uint8_t id = spi_probe();
    if (!id_ok(id)) {
        ESP_LOGW(TAG, "SPI WHO_AM_I = 0x%02X, trying I2C on the same SDA/SCL wires", id);
        id = i2c_probe();
    }
    if (whoami) *whoami = id;
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (%s) over %s", id, mpu_chip_name(id),
             s_bus == MPU_BUS_SPI ? "SPI" : "I2C");
    if (!id_ok(id)) return ESP_ERR_NOT_FOUND;

    reg_write(REG_PWR_MGMT_2, 0x07);    /* accel on, gyro off */
    reg_write(REG_CONFIG, 0x01);        /* FIFO overwrites when full; gyro DLPF */
    reg_write(REG_SMPLRT_DIV, (1000 / MPU_SAMPLE_RATE_HZ) - 1);
    reg_write(REG_ACCEL_CONFIG, 0x10);  /* +/-8 g */
    reg_write(REG_ACCEL_CONFIG2, 0x01); /* accel DLPF 218 Hz BW, 1 kHz rate */
    s_lsb_per_g = 4096.0f;

    reg_write(REG_INT_ENABLE, FIFO_OFLOW_BIT); /* latch overflow in INT_STATUS */

    fifo_reset();
    reg_write(REG_FIFO_EN, 0x08);       /* accel X/Y/Z into FIFO */
    return ESP_OK;
}

void mpu_selftest(int seconds, MpuSelftest *out) {
    static float ax[85], ay[85], az[85];
    double sx = 0, sy = 0, sz = 0, sm = 0, sm2 = 0;
    long n = 0;
    int overflows = 0;
    fifo_reset();
    int64_t t0 = esp_timer_get_time();
    int64_t t_end = t0 + (int64_t)seconds * 1000000;
    while (esp_timer_get_time() < t_end) {
        vTaskDelay(pdMS_TO_TICKS(20));
        int k = mpu_read_fifo(ax, ay, az, 85);
        if (k < 0) { overflows++; continue; }
        for (int i = 0; i < k; i++) {
            double m = sqrt((double)ax[i]*ax[i] + (double)ay[i]*ay[i] + (double)az[i]*az[i]);
            sx += ax[i]; sy += ay[i]; sz += az[i]; sm += m; sm2 += m * m;
        }
        n += k;
    }
    double dt = (esp_timer_get_time() - t0) / 1e6;
    out->samples = n;
    out->overflows = overflows;
    out->rate_hz = (float)(n / dt);
    if (n > 0) {
        out->mean_x = (float)(sx / n);
        out->mean_y = (float)(sy / n);
        out->mean_z = (float)(sz / n);
        out->mean_mag = (float)(sm / n);
        double var = sm2 / n - (sm / n) * (sm / n);
        out->std_mag = (float)sqrt(var > 0 ? var : 0);
    }
}

int mpu_read_fifo(float *ax, float *ay, float *az, int max_samples) {
    uint8_t st = 0;
    reg_read(REG_INT_STATUS, &st, 1);
    if (st & FIFO_OFLOW_BIT) {
        fifo_reset();
        return -1;
    }

    uint8_t c[2];
    reg_read(REG_FIFO_COUNTH, c, 2);
    int count = ((c[0] & 0x1F) << 8) | c[1];
    int n = count / BYTES_PER_SAMPLE;
    if (n > max_samples) n = max_samples;
    if (n == 0) return 0;

    static uint8_t buf[FIFO_SIZE];
    int read = 0;
    while (read < n) {
        int chunk = n - read;
        if (chunk > FIFO_SIZE / BYTES_PER_SAMPLE) chunk = FIFO_SIZE / BYTES_PER_SAMPLE;
        if (reg_read(REG_FIFO_R_W, buf, chunk * BYTES_PER_SAMPLE) != ESP_OK) break;
        for (int i = 0; i < chunk; i++) {
            const uint8_t *p = buf + i * BYTES_PER_SAMPLE;
            ax[read + i] = (int16_t)((p[0] << 8) | p[1]) / s_lsb_per_g;
            ay[read + i] = (int16_t)((p[2] << 8) | p[3]) / s_lsb_per_g;
            az[read + i] = (int16_t)((p[4] << 8) | p[5]) / s_lsb_per_g;
        }
        read += chunk;
    }
    return read;
}
