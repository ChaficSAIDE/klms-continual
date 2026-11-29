#include "features.h"
#include <math.h>
#include <string.h>

void features_extract(const float *samples, int n, float *feat) {
    if (n <= 0) { memset(feat, 0, 6 * sizeof(float)); return; }

    float fn = (float)n;

    /* Mean */
    float mean = 0.0f;
    for (int i = 0; i < n; i++) mean += samples[i];
    mean /= fn;

    /* Variance, RMS, peak */
    float var = 0.0f, rms = 0.0f;
    float peak = 0.0f, min_v = samples[0], max_v = samples[0];
    for (int i = 0; i < n; i++) {
        float d = samples[i] - mean;
        var += d * d;
        rms += samples[i] * samples[i];
        float ab = fabsf(samples[i]);
        if (ab > peak) peak = ab;
        if (samples[i] < min_v) min_v = samples[i];
        if (samples[i] > max_v) max_v = samples[i];
    }
    var /= fn;
    float std  = sqrtf(var + 1e-12f);
    rms        = sqrtf(rms / fn);

    /* Kurtosis */
    float kurt = 0.0f;
    for (int i = 0; i < n; i++) {
        float d = (samples[i] - mean) / (std + 1e-9f);
        kurt += d * d * d * d;
    }
    kurt /= fn;

    /* Crest factor */
    float crest = peak / (rms + 1e-9f);

    /* Peak-to-peak */
    float p2p = max_v - min_v;

    feat[0] = mean;
    feat[1] = std;
    feat[2] = rms;
    feat[3] = kurt;
    feat[4] = crest;
    feat[5] = p2p;
}

void features_normalise(float *feat, const float *mu, const float *sigma) {
    for (int i = 0; i < 6; i++)
        feat[i] = (feat[i] - mu[i]) / (sigma[i] + 1e-9f);
}
