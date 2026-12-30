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

## Known open issue: incoming calls failing with “user busy”

Observed on a 23-minute run with mobile data working (Yandex loads normally):

- an incoming call (`<redacted>`) was reported twice by telephony, with two different call
  UUIDs (`0C3E516E-…` and `C84E7B05-…`), both `Ringing`;
- at the same time the modem moved from LTE to UMTS (`mpss: nas: REGISTERED … UMTS`), IMS
  preference became `None` and `notifyCallCapabilities` reported `IMS Voice registered: false`;
- answering the call made one entry `Active` and left the other `Ringing`; about 0.8 s later
  both became `Disconnected` with `kBBCallDisconnectCause = 146` and network cause code 0,
  which the UI presented as “user busy”;
- no `voice-audio:` call logs and no QMI VOICE all-call-status indication (`svc 0x9 msg 0x2e`)
  were emitted for that call, and `ims: private svc 0xe1 msg 0x2a` was answered `NOT_SUPPORTED`
  at answer time.

The exact trigger is still open; it is an IMS/VoLTE, CS-fallback or duplicate-call-state issue,
not a general mobile-data failure.
