#pragma once
#include <stdbool.h>
#include "adwin.h"

/* ---------------------------------------------------------------
 * KLMS-Continual: Dual-buffer kernel adaptive filter with
 * drift-triggered atom promotion and selective core pruning.
 *
 * Memory layout (all static — no heap after init):
 *   Stable Core C: up to C_MAX atoms  (long-term knowledge)
 *   Active Buffer B: up to B_MAX atoms (recent experience)
 *   Total D_MAX = C_MAX + B_MAX atoms
 *
 * Chef / Paper 7 — ESP32-S3 N16R8
 * --------------------------------------------------------------- */

#define FEAT_DIM    6       /* feature vector dimension            */
#define C_MAX       90      /* stable core capacity                */
#define B_MAX       60      /* active buffer capacity              */
#define D_MAX       (C_MAX + B_MAX)
#define WINDOW_L    50      /* rolling buffer for relevance scores */

/* Hyperparameters (can be overridden before klms_init) */
#define KLMS_MU         0.05f   /* step size                       */
#define KLMS_SIGMA      1.0f    /* RBF kernel bandwidth            */
#define KLMS_DELTA      0.65f   /* coherence threshold             */
#define KLMS_ALPHA      0.5f    /* recency-relevance balance       */
#define KLMS_PRUNE_P    0.4f    /* fraction of B to prune on drift */
#define KLMS_PROMOTE_K  5       /* atoms promoted to core on drift */
#define ADWIN_DELTA     0.002f  /* ADWIN confidence parameter      */

typedef struct {
    float feat[FEAT_DIM];   /* atom centre                        */
    float weight;           /* KLMS coefficient                   */
    int   age;              /* steps since insertion              */
    float relevance;        /* rolling relevance score            */
} Atom;

typedef struct {
    /* Stable core */
    Atom  core[C_MAX];
    int   core_size;

    /* Active buffer */
    Atom  buf[B_MAX];
    int   buf_size;
    int   buf_head;         /* FIFO eviction pointer              */

    /* Rolling input buffer for relevance scoring */
    float win[WINDOW_L][FEAT_DIM];
    int   win_head;
    int   win_count;

    /* ADWIN detector */
    ADWIN adwin;

    /* Hyperparameters */
    float mu;
    float sigma;
    float delta_coh;
    float alpha;
    float prune_p;
    int   promote_k;

    /* Stats */
    unsigned long drift_count;
    unsigned long sample_count;
} KLMSContinual;

/* API */
void  klms_init   (KLMSContinual *m);
float klms_predict(KLMSContinual *m, const float *x);
void  klms_update (KLMSContinual *m, const float *x, float y);
int   klms_dict_size(const KLMSContinual *m);
void  klms_print_stats(const KLMSContinual *m);
