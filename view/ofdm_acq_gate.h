/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef OFDM_ACQ_GATE_H
#define OFDM_ACQ_GATE_H

/* A lock is taken when the pilots agree and few carriers are holes. n3: the N3's rule (pilots 0.55 or more and holes
 * under 0.45); else the Goggles 3's as flown (holes under 0.25 alone, or pilots 0.45 and holes under 0.45) */
static inline int ofdm_frontend_acq_accept(float pilot_coherence, float hole_ratio, int n3) {
    if (n3) return pilot_coherence >= 0.55f && hole_ratio < 0.45f;
    return hole_ratio < 0.25f || (pilot_coherence >= 0.45f && hole_ratio < 0.45f);
}

#endif
