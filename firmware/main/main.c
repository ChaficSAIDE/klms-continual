/*
 * KLMS-Continual ESP32-S3 Firmware
 *
 * Inputs (INPUT_MODE):
 *   INPUT_SERIAL (default) - over UART0 at 115200 baud, either
 *       text:   "f0,f1,f2,f3,f4,f5,label\n"   (experiments/send_cwru.py)
 *       binary: A5 5A <label:int8> <512 x float32 LE> raw signal window;
 *               features are computed on the board (send_cwru_raw.py)
 *     Commands: RESET, STATS, "WARMUP n"
 *   INPUT_SENSOR - GY-91 (MPU-9250) accelerometer over SPI, see mpu9250.h
 *
 * Detection pipeline (identical for every input):
 *   warmup, first half : collect features, estimate per-feature mean/std
 *   warmup, second half: normalised features train the model; residuals
 *                        set threshold = 3.5 x mean residual
 *   operation          : alarm if residual > threshold; with GATE_UPDATES
 *                        flagged samples are not learned
 *
 * Chef / Paper 7 --- ESP32-S3
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "klms_continual.h"
#include "features.h"
#include "mpu9250.h"

/* ---- Configuration ---------------------------------------------------- */
#define INPUT_SERIAL    0
#define INPUT_SENSOR    1
#ifndef INPUT_MODE
#define INPUT_MODE      INPUT_SERIAL
#endif
#ifndef SENSOR_AXIS
#define SENSOR_AXIS     3   /* 0=X 1=Y 2=Z 3=magnitude (orientation-free) */
#endif
#ifndef DEFAULT_WARMUP
#define DEFAULT_WARMUP  (INPUT_MODE == INPUT_SENSOR ? 100 : 500)
#endif
#ifndef GATE_UPDATES
#define GATE_UPDATES    1   /* skip klms_update on samples above threshold */
#endif
#ifndef NORMALISE
#define NORMALISE       1   /* z-score features with warmup statistics */
#endif
#define THRESH_MULT     3.5f
/* Re-learn: after this many seconds of signal flagged without a break, the
 * new state is taken as normal. Updates resume ungated for RELEARN_ADAPT
 * windows (first half adapt only, second half also sets a new threshold).
 * The dictionary and normalisation are kept, so earlier concepts survive. */
#ifndef RELEARN_SEC
#define RELEARN_SEC     60.0f
#endif
#define RELEARN_ADAPT   50
#define SIGNAL_FS       (INPUT_MODE == INPUT_SENSOR ? 1000.0f : 12000.0f)
static int s_relearn_run = 0;   /* windows; set in app_main, RELEARN cmd */
#define NORM_MAX        256 /* max warmup samples stored for normalisation */

#define UART_NUM        UART_NUM_0
#define UART_BAUD       115200
#define BUF_SIZE        512
#define MAX_LINE        128
#define RAW_SYNC0       0xA5
#define RAW_SYNC1       0x5A

/* ---- UART ------------------------------------------------------------- */
static void uart_init(void) {
    uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM, &cfg);
    uart_driver_install(UART_NUM, BUF_SIZE * 2, 0, 0, NULL, 0);
}

/* Read the rest of a line (blocking, newline-terminated) into buf. */
static int uart_readline(char *buf, int maxlen) {
    int pos = 0;
    uint8_t c;
    while (pos < maxlen - 1) {
        int n = uart_read_bytes(UART_NUM, &c, 1, portMAX_DELAY);
        if (n <= 0) continue;
        if (c == '\n' || c == '\r') break;
        buf[pos++] = (char)c;
    }
    buf[pos] = '\0';
    return pos;
}

/* Parse "f0,f1,f2,f3,f4,f5,label". Returns 1 on success. */
static int parse_line(const char *line, float *feat, int *label) {
    char tmp[MAX_LINE];
    strncpy(tmp, line, MAX_LINE - 1);
    tmp[MAX_LINE - 1] = '\0';
    char *tok = strtok(tmp, ",");
    for (int i = 0; i < FEAT_DIM; i++) {
        if (!tok) return 0;
        feat[i] = strtof(tok, NULL);
        tok = strtok(NULL, ",");
    }
    if (!tok) return 0;
    *label = atoi(tok);
    return 1;
}

/* One-class regression target: predict ||x|| under the normal manifold */
static float target(const float *feat) {
    float s = 0.0f;
    for (int i = 0; i < FEAT_DIM; i++) s += feat[i] * feat[i];
    return sqrtf(s);
}

/* ---- Detector: warmup, normalisation, threshold, gated update ---------- */
typedef struct {
    int   warmup;               /* total warmup samples                  */
    int   n_norm;               /* first part: statistics only           */
    int   t;                    /* samples seen                          */
    float mu[FEAT_DIM], sd[FEAT_DIM];
    float store[NORM_MAX][FEAT_DIM];
    float res_sum;
    int   res_cnt;
    float threshold;            /* < 0 until set                         */
    int   run;                  /* consecutive alarms                    */
    int   adapt;                /* >0: re-learn windows remaining        */
    int   relearns;
} Detector;

static void det_init(Detector *d, int warmup) {
    memset(d, 0, sizeof(*d));
    d->warmup = warmup < 4 ? 4 : warmup;
    d->n_norm = NORMALISE ? d->warmup / 2 : 0;
    if (d->n_norm > NORM_MAX) d->n_norm = NORM_MAX;
    for (int i = 0; i < FEAT_DIM; i++) d->sd[i] = 1.0f;
    d->threshold = -1.0f;
}

static void det_normalise(const Detector *d, float *x) {
    for (int i = 0; i < FEAT_DIM; i++) x[i] = (x[i] - d->mu[i]) / d->sd[i];
}

/* Feed one raw feature vector. Returns -1 during warmup, else the
 * prediction (0 normal / 1 fault). *res_out receives the residual. */
static int det_step(Detector *d, KLMSContinual *m, const float *raw, float *res_out) {
    float x[FEAT_DIM];
    memcpy(x, raw, sizeof(x));
    int t = d->t++;
    *res_out = 0.0f;

    /* Phase A: collect statistics only */
    if (t < d->n_norm) {
        memcpy(d->store[t], x, sizeof(x));
        if (t == d->n_norm - 1) {
            for (int i = 0; i < FEAT_DIM; i++) {
                float s = 0.0f, s2 = 0.0f;
                for (int j = 0; j < d->n_norm; j++) s += d->store[j][i];
                float mean = s / d->n_norm;
                for (int j = 0; j < d->n_norm; j++) {
                    float e = d->store[j][i] - mean;
                    s2 += e * e;
                }
                d->mu[i] = mean;
                d->sd[i] = sqrtf(s2 / d->n_norm) + 1e-6f;
            }
            printf("[NORM] mu=%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                   d->mu[0], d->mu[1], d->mu[2], d->mu[3], d->mu[4], d->mu[5]);
            printf("[NORM] sd=%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                   d->sd[0], d->sd[1], d->sd[2], d->sd[3], d->sd[4], d->sd[5]);
            /* Train on the stored warmup samples, now normalised */
            for (int j = 0; j < d->n_norm; j++) {
                det_normalise(d, d->store[j]);
                klms_update(m, d->store[j], target(d->store[j]));
            }
        }
        return -1;
    }

    det_normalise(d, x);
    float y   = target(x);
    float res = fabsf(y - klms_predict(m, x));
    *res_out  = res;

    /* Phase B: second half of warmup sets the threshold */
    if (t < d->warmup) {
        d->res_sum += res;
        d->res_cnt++;
        klms_update(m, x, y);
        if (t == d->warmup - 1) {
            d->threshold = THRESH_MULT * d->res_sum / (float)d->res_cnt;
            printf("[THRESHOLD] Set at t=%d: %.6f (from %d samples)\n",
                   t, d->threshold, d->res_cnt);
        }
        return -1;
    }

    /* Re-learn after a persistent shift: adapt, then reset the threshold */
    if (d->adapt > 0) {
        klms_update(m, x, y);
        if (d->adapt <= RELEARN_ADAPT / 2) { d->res_sum += res; d->res_cnt++; }
        if (--d->adapt == 0) {
            d->threshold = THRESH_MULT * d->res_sum / (float)d->res_cnt;
            printf("[RELEARN] done at t=%d: new threshold %.6f\n", t, d->threshold);
        }
        return 0;
    }

    /* Operation */
    int pred = res > d->threshold ? 1 : 0;
    d->run = pred ? d->run + 1 : 0;
    if (s_relearn_run > 0 && d->run >= s_relearn_run) {
        d->relearns++;
        d->run = 0;
        d->adapt = RELEARN_ADAPT;
        d->res_sum = 0.0f;
        d->res_cnt = 0;
        printf("[RELEARN] #%d at t=%d after %d consecutive alarms\n",
               d->relearns, t, s_relearn_run);
    }
    if (!(GATE_UPDATES && pred))
        klms_update(m, x, y);
    return pred;
}

/* ---- Sensor mode ------------------------------------------------------- */
static void sensor_loop(KLMSContinual *model, Detector *det) {
    uint8_t id = 0;
    if (mpu_init(&id) != ESP_OK) {
        printf("[SENSOR] MPU not found (WHO_AM_I=0x%02X). Check wiring; restarting in 2 s\n", id);
        vTaskDelay(pdMS_TO_TICKS(2000));
        esp_restart();
    }
    printf("[SENSOR] %s detected (WHO_AM_I=0x%02X) over %s, %d Hz, +/-%d g, axis=%d\n",
           mpu_chip_name(id), id, mpu_bus() == MPU_BUS_SPI ? "SPI" : "I2C",
           MPU_SAMPLE_RATE_HZ, MPU_ACCEL_RANGE_G, SENSOR_AXIS);
    MpuSelftest st = {0};
    mpu_selftest(5, &st);
    printf("[SELFTEST] %ld samples in 5 s -> %.1f Hz, overflows=%d\n",
           st.samples, st.rate_hz, st.overflows);
    printf("[SELFTEST] mean x=%+.4f y=%+.4f z=%+.4f g | |a| mean=%.4f std=%.4f g\n",
           st.mean_x, st.mean_y, st.mean_z, st.mean_mag, st.std_mag);
    printf("[SENSOR] window=%d samples, warmup=%d windows (keep machine in normal state)\n",
           FEAT_WINDOW_SIZE, det->warmup);

    static float win[FEAT_WINDOW_SIZE];
    static float ax[FEAT_WINDOW_SIZE], ay[FEAT_WINDOW_SIZE], az[FEAT_WINDOW_SIZE];
    int fill = 0, w = 0;
    unsigned long alarms = 0, lost = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(20));
        int n = mpu_read_fifo(ax, ay, az, FEAT_WINDOW_SIZE - fill);
        if (n < 0) { lost++; printf("[SENSOR] FIFO overflow (%lu)\n", lost); fill = 0; continue; }

        for (int i = 0; i < n; i++) {
            float s;
            if (SENSOR_AXIS == 0)      s = ax[i];
            else if (SENSOR_AXIS == 1) s = ay[i];
            else if (SENSOR_AXIS == 2) s = az[i];
            else s = sqrtf(ax[i]*ax[i] + ay[i]*ay[i] + az[i]*az[i]);
            win[fill++] = s;
        }
        if (fill < FEAT_WINDOW_SIZE) continue;
        fill = 0;

        float feat[FEAT_DIM], res;
        int64_t t0 = esp_timer_get_time();
        features_extract(win, FEAT_WINDOW_SIZE, feat);
        int64_t t1 = esp_timer_get_time();
        int pred = det_step(det, model, feat, &res);
        int64_t t2 = esp_timer_get_time();
        if (pred > 0) alarms++;

        printf("FEAT,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
               w, feat[0], feat[1], feat[2], feat[3], feat[4], feat[5]);
        printf("w=%5d | dict=%3d (c=%d b=%d) | drift=%lu | res=%.4f | %s | alarms=%lu | us feat=%d model=%d | lost=%lu\n",
               w, klms_dict_size(model), model->core_size, model->buf_size,
               model->drift_count, res,
               pred < 0 ? "WARMUP" : det->adapt > 0 ? "ADAPT " : (pred ? "FAULT " : "normal"), alarms,
               (int)(t1 - t0), (int)(t2 - t1), lost);
        w++;
    }
}

/* ---- Main -------------------------------------------------------------- */
void app_main(void) {
    /* static: model (~7 KB) and detector are too large for app_main's stack */
    static KLMSContinual model;
    static Detector det;
    klms_init(&model);
    det_init(&det, DEFAULT_WARMUP);
    s_relearn_run = (int)(RELEARN_SEC * SIGNAL_FS / FEAT_WINDOW_SIZE + 0.5f);
    printf("[RELEARN] after %d consecutive alarms (%.0f s of signal)\n",
           s_relearn_run, RELEARN_SEC);

#ifdef KLMS_DIAG
    {
        extern void run_diag(void);
        while (1) { run_diag(); vTaskDelay(pdMS_TO_TICKS(5000)); }
    }
#endif
    if (INPUT_MODE == INPUT_SENSOR) {
        printf("\n  KLMS-Continual ESP32-S3: SENSOR mode (GY-91 over SPI)\n\n");
        sensor_loop(&model, &det);   /* never returns */
    }

    uart_init();
    printf("\n========================================\n");
    printf("  KLMS-Continual ESP32-S3\n");
    printf("  D_MAX=%d (Core=%d + Buffer=%d)\n", D_MAX, C_MAX, B_MAX);
    printf("  Serial input at 115200 baud: text features or raw windows\n");
    printf("  Format: f0,f1,f2,f3,f4,f5,label\n");
    printf("  warmup=%d normalise=%d gate=%d\n", det.warmup, NORMALISE, GATE_UPDATES);
    printf("========================================\n\n");

    static float raw[FEAT_WINDOW_SIZE];
    char line[MAX_LINE];
    int correct = 0, total = 0, t = 0;

    while (1) {
        float feat[FEAT_DIM];
        int   truth;
        int   feat_us = 0;

        /* First byte decides: 0xA5 = binary raw-signal window, else text */
        uint8_t c0;
        if (uart_read_bytes(UART_NUM, &c0, 1, portMAX_DELAY) <= 0) continue;

        if (c0 == RAW_SYNC0) {
            uint8_t hdr[2];
            if (uart_read_bytes(UART_NUM, hdr, 2, pdMS_TO_TICKS(500)) != 2
                || hdr[0] != RAW_SYNC1) {
                printf("[WARN] Bad raw header\n");
                continue;
            }
            int want = FEAT_WINDOW_SIZE * (int)sizeof(float);
            if (uart_read_bytes(UART_NUM, (uint8_t *)raw, want,
                                pdMS_TO_TICKS(2000)) != want) {
                printf("[WARN] Raw window timeout\n");
                continue;
            }
            int64_t t0 = esp_timer_get_time();
            features_extract(raw, FEAT_WINDOW_SIZE, feat);
            feat_us = (int)(esp_timer_get_time() - t0);
            truth = (int8_t)hdr[1];
        } else {
            if (c0 == '\n' || c0 == '\r') continue;
            line[0] = (char)c0;
            uart_readline(line + 1, MAX_LINE - 1);

            if (strncmp(line, "WARMUP ", 7) == 0) {
                det_init(&det, atoi(line + 7));
                klms_init(&model);
                correct = total = t = 0;
                printf("[WARMUP] %d samples (model reset)\n", det.warmup);
                continue;
            }
            if (strncmp(line, "RELEARN ", 8) == 0) {
                s_relearn_run = atoi(line + 8);
                printf("[RELEARN] after %d consecutive alarms (0 = off)\n", s_relearn_run);
                continue;
            }
            if (strcmp(line, "RESET") == 0) {
                klms_init(&model);
                det_init(&det, det.warmup);
                correct = total = t = 0;
                printf("[RESET] Model reset.\n");
                continue;
            }
            if (strcmp(line, "STATS") == 0) {
                klms_print_stats(&model);
                if (total > 0)
                    printf("[STATS] Accuracy: %.4f (%d/%d)\n",
                           (float)correct / (float)total, correct, total);
                printf("[STATS] Memory: model %d bytes (%.1f KB), detector %d bytes\n",
                       (int)sizeof(KLMSContinual), sizeof(KLMSContinual) / 1024.0f,
                       (int)sizeof(Detector));
                continue;
            }
            if (!parse_line(line, feat, &truth)) {
                printf("[WARN] Bad line: %s\n", line);
                continue;
            }
        }

        int64_t t1 = esp_timer_get_time();
        float res;
        int pred = det_step(&det, &model, feat, &res);
        int model_us = (int)(esp_timer_get_time() - t1);

        if (feat_us > 0)
            printf("FEAT,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f | us feat=%d model=%d\n",
                   t, feat[0], feat[1], feat[2], feat[3], feat[4], feat[5],
                   feat_us, model_us);

        if (pred >= 0) {
            if (pred == truth) correct++;
            total++;
            printf("t=%4d | dict=%3d (c=%d b=%d) | drift=%lu | "
                   "res=%.4f | pred=%d truth=%d | acc=%.4f\n",
                   t, klms_dict_size(&model), model.core_size, model.buf_size,
                   model.drift_count, res, pred, truth,
                   (float)correct / (float)total);
        } else {
            printf("t=%4d | dict=%3d (c=%d b=%d) | WARMUP res=%.4f\n",
                   t, klms_dict_size(&model), model.core_size, model.buf_size, res);
        }
        t++;
    }
}
