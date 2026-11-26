# Vendored: FSVR engine

Source: [musicastudio/FSVR](https://github.com/musicastudio/FSVR), branch `main`, v0.5.1 era
(downloaded 2026-10-01): `src/fs1r.h`, `src/fs1r/`, `src/fsvr/` (the engine library `fs1rLib`).
`../data/` holds FSVR's `plugin/generated/fs1r_presets.syx`, `fs1r_performances.syx`,
`fs1r_fseqs.syx` and `fs1r_presets.csv`, the factory banks its own plugin embeds.
License: GPL-3.0 (see `../LICENSE`); the tables and factory data are Yamaha's, see `NOTICE.md`.

Not used: FSVR's plug-in layer (`plugin/`, `hollow/`, JUCE, clap-wrapper) and the console.

**One local change**, in `fsvr/fastmath.h` (`FSVR_MATH == 1`, the lookup-table backend), marked
`mpc-vst-fsvr`: `sin_turns()` and `exp2()` read one element past their tables when the input sits
a rounding error below an integer (found by AddressSanitizer in `vst/test.sh`, reached through the
variation effect's `tanh`). Both now clamp to the last table segment. Worth reporting upstream;
drop the change once FSVR has its own fix.

**Two more local changes for the MPC's CPU**, also marked `mpc-vst-fsvr`:
- `fsvr/device.cpp`: at a host rate other than 48 kHz the engine rendered ahead in blocks of 256
  samples, so one host block in two did all the work and the other none - a load spike that
  crackled on the Force. It now renders 32 at a time: the same samples, an even load.
- `fs1r.h`, `fsvr/device.cpp`, `fs1r/internal.h`, `fs1r/chips/ymp706.cpp`: `Device::setEffects(false)`
  skips the insertion, variation and reverb blocks (every part goes out dry, the master EQ stays).
- `fs1r.h`, `fsvr/device.cpp`, `fs1r/internal.h`, `fs1r/firmware/notes.cpp`: `Device::setMaxChannels(n)`
  makes the allocator use only the first n of the 32 channels; a note beyond takes one over the way
  the unit does when all 32 are busy (damped). Release tails can no longer pile up.

**Three more for the MPC's CPU** (0.5.0), also marked `mpc-vst-fsvr`. The output is the same, bit for
bit (checked on x86 against all 384 factory performances):
- `fsvr/fastmath.h`: `ffloor()` replaces `std::floor` in `sin_turns()` and `exp2()`, and
  `fs1r/chips/ymp706.cpp` uses it in `op_sample()`. ARMv7 has no rounding instruction, so `floor` was
  a libm call, some 260 per output sample with a 4-note chord on A025. Same value for every input
  (integers, -0.0 and NaN included; beyond 2^31 it falls back to `std::floor`).
- `fs1r/chips/ymp706.cpp`, `fs1r/internal.h`: the per-sample divides by `SR` in `op_sample()` and the
  noise path (some 270 double divides per output sample on A025, 30 cycles each on a Cortex-A17) are
  worked out by `refresh_ctl()` and at a grain's start instead, by the same expressions. They are used
  only while the frequency EG is idle and the form is the one they were made for; otherwise the
  divide runs as before.
- `fs1r/chips/ymp706.cpp`: `refresh_ctl()` works out the noise band (`noise_band`, resonance, `pow`,
  `sqrt`) again only when its register, skirt or resonance moved.

Re-vendor by copying the same files from a newer FSVR commit and re-applying the fix if needed.
