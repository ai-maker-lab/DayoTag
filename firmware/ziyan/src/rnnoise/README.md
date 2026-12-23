# RNNoise prebuilt library

`librnnoise.a` is a prebuilt static library for the SF32LB52 target.

- Project: RNNoise v0.1.1 (modified), Xiph.Org Foundation
- Source: https://github.com/xiph/rnnoise/tree/v0.1.1
- Reference commit: `6cbfd53eb348a8d394e0757b4025c6ded34eb2b6`
- License: BSD-3-Clause, see [COPYING](COPYING) and
  [`../../THIRD-PARTY-NOTICES.txt`](../../THIRD-PARTY-NOTICES.txt)
- Public API header: `include/rnnoise.h` in the source above. It is not kept in
  this tree. The three functions the firmware calls are declared in
  [`../micband_denoise_api.h`](../micband_denoise_api.h).
- Built with: GNU Arm Embedded Toolchain 14.2.1, `FIXED_POINT` disabled
- Object members: `celt_lpc.o`, `denoise.o`, `kiss_fft.o`, `pitch.o`,
  `rnn.o`, `rnn_data.o` (debug information stripped)
- SHA-256: `df0ce6bcd41e66877d95dfd97d9b5228d3cb6c592be42b6aa05cfaed22d1cd73`

The library is linked by `src/SConscript` as `-lrnnoise` with
`LIBPATH=src/rnnoise`. Source files are not included in this tree.
