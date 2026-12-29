# Modem, calls, SMS and mobile data on davinci (SM7150)

The modem is integrated in SM7150; the kernel brings it up through Sahara/QMI/QRTR
(`drivers/board/mpss.c`, `drivers/board/cell.c`, `drivers/board/ipa.c`) and bridges Darwin's
telephony stack through `drivers/iokit/BoardBaseband.cpp` and `drivers/board/umi_ims.inc`.
`components/modem_fix/` builds `libhakios-modem.dylib` for CommCenter (ABM fake-boot /
HardReset handling); `init/init.c` exposes the system image's `Mav20` baseband firmware
directory under `/private/preboot`.

## Status

- Network registration, SMS, mobile data and **bidirectional VoLTE calls** work.
- **VoWiFi** is not implemented yet.
- Boot arguments: `modem=1` (required for the modem and also for `wifi=1` QRTR/WLFW). IMS/voice
  bring-up knobs (`mdm_voice`, `umi_ims`, `umi_modem_ims`, `umi_rtpok`, `umi_vops`,
  `voice_audio`) are documented in [boot-args.md](boot-args.md).
- Do not replace the vendor `wlanmdsp.mbn` with a linux-firmware build; it breaks WLAN power
  domain bring-up.
