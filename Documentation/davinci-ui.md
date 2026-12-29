# Display, UI and GPU on davinci (SM7150)

- Display: 1080×2340 AMOLED at 60 Hz (`fb_hz=60`); brightness/backlight through `backlight=2`.
- GPU: Adreno 618 through Arcturus Engine (`gpu=1 metal=1`), with `metal_gmem_binning=1` and
  `arcturus_hud=0` in the working boot line.
- Touch: Goodix touchscreen (`touchscreen=1`); buttons and sensors through `buttons=1` and
  `sensors=1`.
- iOS 27.2 boots to SpringBoard; Settings, Control Center, Status Bar injection and the
  standard system apps work.

## Known rendering issue: icon baking

GPU icon baking produces incorrect icons on this Adreno 618/Arcturus configuration. The
supported workaround is the CPU icon service: keep `iconservicesagent` out of GPU baking (or
let the CPU icon service run it) so icons are generated on the CPU. The rest of the SpringBoard
UI renders through the GPU. This is a known limitation of the port, not a broken install.

## UI boot arguments

See [boot-args.md](boot-args.md) for the display/GPU/touch/power-related keys, including
`gpu=1`, `metal=1`, `fb_hz=60`, `backlight=2`, `touchscreen=1`, `buttons=1`, `sensors=1`,
`thermal=2`, `cpufreq=1`, `launchd_unsecure_cache=1` and `setup=1` (when testing Setup
Assistant).
