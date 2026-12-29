# Audio on davinci (Xiaomi Mi 9T, SM7150)

## Path

- **Speaker**: TFA9874 on PRIMARY_MI2S_RX (AFE port `0x1000`). The kernel feeds the
  amplifier from `drivers/board/sound.c`/`speaker.c`; Darwin's `HakiosAudio.driver`
  (`components/audio/audio_plugin.c`) presents the virtual output device and applies Darwin's
  volume to the samples (the TFA gain stays at the Android level).
- **Microphone**: capture through `drivers/board/mic.c` and the ADSP APR services.
- **Call audio**: Q6Voice/IMS through `drivers/board/adsp.c`, `drivers/board/umi_ims.inc` and
  `drivers/iokit/BoardBaseband.cpp`; sound/route helpers are in `include/board/umi_voice_*.h`
  and `umi_voice_route.h` (included into `sound.c`/`mic.c`). `voice_audio=3` enables the full
  call sound path; `voice_mic=0` runs downlink-only.
- **ADSP**: booted and linked by `drivers/board/adsp.c`; the loader leaves its firmware in the
  system image's `/fw`.

## Boot arguments

`adsp=1 sound=4 sound_pause=200 mic=4 haptic=5` is the working set. Call-audio tuning
arguments are documented in the `voice_*`, `mdm_voice`, `umi_ims`, `umi_modem_ims` and
`umi_rtpok` rows of [boot-args.md](boot-args.md).

## Verified

Playback, microphone capture, VoLTE call audio in both directions and haptic feedback have been
exercised on the phone. Never write the TFA9874 at address `0x52` (reserved/protection).
