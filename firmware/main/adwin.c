#include "adwin.h"
#include <math.h>
#include <string.h>

void adwin_init(ADWIN *a, float delta) {
    memset(a, 0, sizeof(ADWIN));
    a->delta = delta;
    a->drift_detected = false;
}

void adwin_update(ADWIN *a, float value) {
    a->drift_detected = false;

    /* Add to circular window */
    a->window[a->head] = value;
    a->head = (a->head + 1) % ADWIN_MAX_BUCKETS;
    if (a->count < ADWIN_MAX_BUCKETS) a->count++;
    a->sum += value;

    if (a->count < 8) return; /* need minimum samples */

    /* Compute overall mean */
    float n  = (float)a->count;
    float mu = a->sum / n;

    /* Scan all split points: prefix [0..k] vs suffix [k+1..n-1] */
    float prefix_sum = 0.0f;
    for (int k = 0; k < a->count - 1; k++) {
        int   idx = (a->head - a->count + k + ADWIN_MAX_BUCKETS) % ADWIN_MAX_BUCKETS;
        prefix_sum += a->window[idx];

        float n0  = (float)(k + 1);
        float n1  = n - n0;
        float mu0 = prefix_sum / n0;
        float mu1 = (a->sum - prefix_sum) / n1;

        /* Hoeffding bound — values assumed in [0,1] after normalisation */
        float m_inv = 1.0f / n0 + 1.0f / n1;
        float eps   = sqrtf(0.5f * m_inv * logf(4.0f * n / a->delta));

        if (fabsf(mu0 - mu1) > eps) {
            /* Drift detected — shrink window to suffix only */
            int suffix_len = (int)n1;
            float suffix_sum = a->sum - prefix_sum;

            /* Rebuild window with suffix */
            float tmp[ADWIN_MAX_BUCKETS];
            for (int j = 0; j < suffix_len; j++) {
                int sidx = (a->head - (int)n1 + j + ADWIN_MAX_BUCKETS * 2)
                           % ADWIN_MAX_BUCKETS;
                tmp[j] = a->window[sidx];
            }
            memcpy(a->window, tmp, suffix_len * sizeof(float));
            a->count = suffix_len;
            a->head  = suffix_len % ADWIN_MAX_BUCKETS;
            a->sum   = suffix_sum;
            a->drift_detected = true;
            return;
        }
    }
}

void adwin_reset(ADWIN *a) {
    float delta = a->delta;
    adwin_init(a, delta);
}
