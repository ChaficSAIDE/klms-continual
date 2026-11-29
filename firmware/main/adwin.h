#pragma once
#include <stdbool.h>

/* Lightweight ADWIN drift detector.
 * Monitors a stream of non-negative values and fires when
 * the mean of a recent suffix differs significantly from
 * the earlier prefix under a Hoeffding bound.
 */

#define ADWIN_MAX_BUCKETS 128

typedef struct {
    float   window[ADWIN_MAX_BUCKETS];
    int     head;
    int     count;
    float   sum;
    float   delta;          /* confidence parameter (e.g. 0.002) */
    bool    drift_detected;
} ADWIN;

void  adwin_init(ADWIN *a, float delta);
void  adwin_update(ADWIN *a, float value);
void  adwin_reset(ADWIN *a);
