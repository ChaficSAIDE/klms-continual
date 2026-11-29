#pragma once

/* 6D time-domain feature extraction from a window of raw samples.
 * Features: mean, std, RMS, kurtosis, crest factor, peak-to-peak
 * Input: raw accelerometer samples (float, any axis)
 * Output: feat[6] normalised features
 */

#define FEAT_WINDOW_SIZE 512

void features_extract(const float *samples, int n, float *feat);
void features_normalise(float *feat, const float *mu, const float *sigma);
