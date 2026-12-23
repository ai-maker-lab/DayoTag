/*
 * Declarations of the RNNoise functions this firmware calls.
 *
 * The functions are provided by src/rnnoise/librnnoise.a, a prebuilt static
 * library of RNNoise v0.1.1. RNNoise is BSD-3-Clause: see src/rnnoise/COPYING
 * and THIRD-PARTY-NOTICES.txt. The library's own header, rnnoise.h, is not
 * kept in this tree; src/rnnoise/README.md says where to get it.
 */
#ifndef MICBAND_DENOISE_API_H
#define MICBAND_DENOISE_API_H

#ifdef __cplusplus
extern "C" {
#endif

/* Both types are opaque to this firmware. */
typedef struct DenoiseState DenoiseState;
typedef struct RNNModel RNNModel;

/* Allocates a denoiser. A null model selects the model built into the library. */
DenoiseState *rnnoise_create(RNNModel *model);

/* Releases a denoiser returned by rnnoise_create. */
void rnnoise_destroy(DenoiseState *st);

/* Processes one 10 ms frame (480 samples at 48 kHz, 16-bit range as float).
 * Returns the probability that the frame contains speech. */
float rnnoise_process_frame(DenoiseState *st, float *out, const float *in);

#ifdef __cplusplus
}
#endif

#endif /* MICBAND_DENOISE_API_H */
