#include "klms_continual.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* ---------------------------------------------------------------
 * Internal helpers
 * --------------------------------------------------------------- */

static float rbf(const float *a, const float *b, float sigma) {
    float d2 = 0.0f;
    for (int i = 0; i < FEAT_DIM; i++) {
        float diff = a[i] - b[i];
        d2 += diff * diff;
    }
    return expf(-d2 / (2.0f * sigma * sigma));
}

/* Max kernel similarity between x and all atoms in an array */
static float max_sim(const float *x, const Atom *atoms, int n, float sigma) {
    float best = 0.0f;
    for (int i = 0; i < n; i++) {
        float k = rbf(x, atoms[i].feat, sigma);
        if (k > best) best = k;
    }
    return best;
}

/* Predict from one pool of atoms */
static float predict_pool(const float *x, const Atom *atoms, int n, float sigma) {
    float y = 0.0f;
    for (int i = 0; i < n; i++)
        y += atoms[i].weight * rbf(x, atoms[i].feat, sigma);
    return y;
}

/* Update weights for one pool */
static void update_pool(float *x, float err, float mu,
                        Atom *atoms, int n, float sigma) {
    for (int i = 0; i < n; i++)
        atoms[i].weight += mu * err * rbf(x, atoms[i].feat, sigma);
}

/* Compute relevance score for one atom over the rolling window */
static float atom_relevance(const KLMSContinual *m, const Atom *a) {
    if (m->win_count == 0) return 0.0f;
    float v = 0.0f;
    for (int j = 0; j < m->win_count; j++) {
        int idx = (m->win_head - m->win_count + j + WINDOW_L) % WINDOW_L;
        v += fabsf(a->weight) * rbf(m->win[idx], a->feat, m->sigma);
    }
    return v / (float)m->win_count;
}

/* Normalise an array of floats to [0,1] in place */
static void normalise(float *arr, int n) {
    float mn = arr[0], mx = arr[0];
    for (int i = 1; i < n; i++) {
        if (arr[i] < mn) mn = arr[i];
        if (arr[i] > mx) mx = arr[i];
    }
    float range = mx - mn + 1e-9f;
    for (int i = 0; i < n; i++)
        arr[i] = (arr[i] - mn) / range;
}

/* ---------------------------------------------------------------
 * Drift event: score buffer atoms, promote top-k to core,
 * prune stale core atoms, clear low-scoring buffer atoms.
 * --------------------------------------------------------------- */
static void handle_drift(KLMSContinual *m) {
    m->drift_count++;

    int nb = m->buf_size;
    if (nb == 0) { adwin_reset(&m->adwin); return; }

    /* --- Score all buffer atoms --- */
    float rec[B_MAX], rel[B_MAX], score[B_MAX];
    float max_age = 0.0f;
    for (int i = 0; i < nb; i++)
        if ((float)m->buf[i].age > max_age) max_age = (float)m->buf[i].age;

    for (int i = 0; i < nb; i++) {
        rec[i] = 1.0f - (float)m->buf[i].age / (max_age + 1e-9f);
        rel[i] = atom_relevance(m, &m->buf[i]);
    }
    normalise(rec, nb);
    normalise(rel, nb);
    for (int i = 0; i < nb; i++)
        score[i] = m->alpha * rec[i] + (1.0f - m->alpha) * rel[i];

    /* --- Promote top-k buffer atoms to core --- */
    int k = m->promote_k;
    if (k > nb) k = nb;

    for (int p = 0; p < k; p++) {
        /* Find highest scoring remaining buffer atom */
        int best = 0;
        for (int i = 1; i < nb; i++)
            if (score[i] > score[best]) best = i;

        if (m->core_size < C_MAX) {
            m->core[m->core_size++] = m->buf[best];
        } else {
            /* Core full — find lowest-scoring core atom to replace */
            float core_score[C_MAX];
            float core_max_age = 0.0f;
            for (int i = 0; i < m->core_size; i++)
                if ((float)m->core[i].age > core_max_age)
                    core_max_age = (float)m->core[i].age;
            for (int i = 0; i < m->core_size; i++) {
                float cr = 1.0f - m->core[i].age / (core_max_age + 1e-9f);
                float cv = atom_relevance(m, &m->core[i]);
                core_score[i] = m->alpha * cr + (1.0f - m->alpha) * cv;
            }
            int worst = 0;
            for (int i = 1; i < m->core_size; i++)
                if (core_score[i] < core_score[worst]) worst = i;
            /* Only replace if promoted atom scores better */
            if (score[best] > core_score[worst])
                m->core[worst] = m->buf[best];
        }
        score[best] = -1.0f; /* mark as used */
    }

    /* --- Prune low-scoring buffer atoms --- */
    int n_prune = (int)(m->prune_p * (float)nb);
    if (n_prune < 1) n_prune = 1;

    /* Rebuild buffer keeping only atoms with score >= threshold */
    /* Sort by score descending — keep top (nb - n_prune) */
    /* Simple selection: mark bottom n_prune as removed */
    bool remove[B_MAX] = {false};
    for (int p = 0; p < n_prune; p++) {
        int worst = -1;
        for (int i = 0; i < nb; i++) {
            if (!remove[i]) {
                if (worst < 0 || score[i] < score[worst]) worst = i;
            }
        }
        if (worst >= 0) remove[worst] = true;
    }

    /* Compact buffer */
    int new_size = 0;
    for (int i = 0; i < nb; i++) {
        if (!remove[i])
            m->buf[new_size++] = m->buf[i];
    }
    m->buf_size = new_size;
    m->buf_head = new_size % B_MAX;

    adwin_reset(&m->adwin);
}

/* ---------------------------------------------------------------
 * Public API
 * --------------------------------------------------------------- */

void klms_init(KLMSContinual *m) {
    memset(m, 0, sizeof(KLMSContinual));
    m->mu        = KLMS_MU;
    m->sigma     = KLMS_SIGMA;
    m->delta_coh = KLMS_DELTA;
    m->alpha     = KLMS_ALPHA;
    m->prune_p   = KLMS_PRUNE_P;
    m->promote_k = KLMS_PROMOTE_K;
    adwin_init(&m->adwin, ADWIN_DELTA);
}

float klms_predict(KLMSContinual *m, const float *x) {
    float y  = predict_pool(x, m->core, m->core_size, m->sigma);
         y += predict_pool(x, m->buf,  m->buf_size,  m->sigma);
    return y;
}

void klms_update(KLMSContinual *m, const float *x, float y) {
    m->sample_count++;

    /* Age all atoms */
    for (int i = 0; i < m->core_size; i++) m->core[i].age++;
    for (int i = 0; i < m->buf_size;  i++) m->buf[i].age++;

    /* Update rolling window */
    memcpy(m->win[m->win_head], x, FEAT_DIM * sizeof(float));
    m->win_head = (m->win_head + 1) % WINDOW_L;
    if (m->win_count < WINDOW_L) m->win_count++;

    /* Predict and compute error */
    float y_hat = klms_predict(m, x);
    float err   = y - y_hat;

    /* Update ADWIN with normalised absolute error */
    float err_norm = fabsf(err) / (fabsf(y) + 1e-9f);
    adwin_update(&m->adwin, err_norm);

    if (m->adwin.drift_detected)
        handle_drift(m);

    /* Coherence test — admit x to buffer if novel */
    float sim_core = max_sim(x, m->core, m->core_size, m->sigma);
    float sim_buf  = max_sim(x, m->buf,  m->buf_size,  m->sigma);
    float sim_max  = sim_core > sim_buf ? sim_core : sim_buf;

    if (sim_max < m->delta_coh) {
        if (m->buf_size < B_MAX) {
            /* Buffer has space */
            Atom *a = &m->buf[m->buf_size++];
            memcpy(a->feat, x, FEAT_DIM * sizeof(float));
            a->weight = 0.0f;
            a->age    = 0;
        } else {
            /* FIFO eviction from buffer */
            Atom *a = &m->buf[m->buf_head];
            memcpy(a->feat, x, FEAT_DIM * sizeof(float));
            a->weight = 0.0f;
            a->age    = 0;
            m->buf_head = (m->buf_head + 1) % B_MAX;
        }
    }

    /* Weight update for all atoms */
    update_pool((float*)x, err, m->mu, m->core, m->core_size, m->sigma);
    update_pool((float*)x, err, m->mu, m->buf,  m->buf_size,  m->sigma);
}

int klms_dict_size(const KLMSContinual *m) {
    return m->core_size + m->buf_size;
}

void klms_print_stats(const KLMSContinual *m) {
    printf("[KLMS-Continual] samples=%lu drift=%lu core=%d buf=%d total=%d\n",
           m->sample_count, m->drift_count,
           m->core_size, m->buf_size,
           m->core_size + m->buf_size);
}
