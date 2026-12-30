# iOS 27.2 on the Xiaomi Mi 9T (davinci)

A HakiOS port of iOS 27.2 (Darwin 27.2, build **24B119**) to the Xiaomi Mi 9T (`davinci`,
Qualcomm SM7150 / Snapdragon 730G, Adreno 618, 6 GB RAM). The boot chain is
**Mu-Silicium UEFI → xnuloader → XNU**, with the loader, kernel and Darwin image built from
this tree.

The port has everything working **except the cameras**; location is still flaky and GPU icon
baking has a known rendering defect with a CPU icon-service workaround (see below).

## Hardware support

What this port actually enables today. Hardware details that are not verified on the phone
are marked as open rather than claimed as working.

| Feature | Notes | Status |
| --- | --- | --- |
| 🔊 Audio | TFA9874 speaker on PRIMARY_MI2S_RX (AFE port `0x1000`), SM7150 ADSP audio services, speaker volume applied in `HakiosAudio.driver`, microphone capture and call audio through Q6Voice/IMS. Boot arguments: `adsp=1 sound=4 sound_pause=200 mic=4 haptic=5` | ✅ |
| ♋ Cellular | Integrated SM7150 baseband via Sahara/QMI/QRTR and IPA: network registration, mobile data, SMS and bidirectional VoLTE calls work. `modem=1`; `libhakios-modem` / `BoardBaseband` provide the CommCenter/IMS bridge. VoWiFi is not implemented | ⚠️ VoWiFi open |
| 🛜 Wi-Fi | WCN3998 over SNOC with Linux ath10k on the LinuxKPI layer: firmware/WLFW load, `en0`, station scan and auto-join on 2.4 and 5 GHz, WPA2-PSK (CCMP) and WPA3-SAE with PMF, DHCP/IPv4 and data traffic work (`wifi=1` **requires** `modem=1` and a cold boot for the WLAN power domain; TLMM GPIO73 is driven by `drivers/board/wifi.c`). WEP, WPA-PSK (TKIP), OWE and WPA-Enterprise are not implemented yet; see [davinci-wifi.md](davinci-wifi.md) | ✅ (WPA2/WPA3) |
| 🔵 Bluetooth | WCN3998 on UART, controller identification and HCI flow to `bluetoothd` (`bt=2 bl_auto=1`). BLE Extended Advertising works with the stock iOS 27 HCI path (`0x2036/0x2037/0x2039`); no vendor F38/F47 bridge is needed | ✅ |
| 📡 AWDL / AirDrop | Software AWDL interface `awdl0` published as an `IO80211P2PInterface` (role `AirLink`) with `HakiosAwdlClient`; `wifip2pd` creates its `AWDLInterface` and `sharingd` emits the genuine Apple Type 5 AirDrop BLE advertisement (`ff 4c 00 05 12 …`) with AirDrop set to **Everyone**. Boot arguments: `awdl=1 awdl_chan=149 awdl_dwell_ms=80 awdl_dwell_interval_ms=2000`; see [davinci-awdl.md](davinci-awdl.md) | ⚠️ broadcast Action RX open |
| 🌏 Location | SM7150 GNSS through the modem's QRTR LOC service; XTRA/network time helpers and `locationd` plumbing are present, but fixes are still flaky and not reliable indoors. See [davinci-location.md](davinci-location.md) | ⚠️ flaky |
| 🎆 GPU / Metal | Adreno 618 through Arcturus Engine (`gpu=1 metal=1`, `fb_hz=60`), home screen and apps render. **Icon baking on the GPU is incorrect**; the workaround is the CPU icon service (`iconservicesagent`), see [davinci-ui.md](davinci-ui.md) | ⚠️ known defect |
| 🖥️ Display & brightness | 1080×2340 AMOLED panel driven at 60 Hz (`fb_hz=60`), backlight through `backlight=2`; software/hardware composition as configured by `metal=1` | ✅ |
| 👆 Touch, buttons & sensors | Goodix touch (`touchscreen=1`), PMIC buttons (`buttons=1`), SSC sensors (`sensors=1`) | ✅ |
| 🔋 Battery & charging | PM6150-family charger and fuel gauge via `battery=1`; the loader negotiates 9 V QC on D+/D− and passes battery/charging state to Darwin; see [davinci-charging.md](davinci-charging.md) | ✅ |
| 📳 Haptics | PM6150 haptics (`haptic=5`) | ✅ |
| 🔦 Torch | PM6150L flash/torch (`torch=3`) | ✅ |
| 🏷️ NFC | NFC controller and CoreNFC stand-in (`nfc=2`) | ✅ |
| 📸 Camera | All four camera sensors work in the mainline/pmOS kernel, but the XNU camera path is blocked: `cam=3` test-pattern DMA hangs core 0 on SM7150; Camera.app does not work on XNU yet. The front pop-up motor driver is present (`cammotor=1`). See [davinci-camera.md](davinci-camera.md) | ❌ blocked |
| 💾 UFS / Data volume | UFS boot and read/write access (`ufs=2 ufs_native=1 ufs_write=1`), writable APFS data volume (`var_apfs=1`); see [davinci-data-volume.md](davinci-data-volume.md) | ✅ |
| 🪵 USB | Loader/fastboot/xnuloader USB works with Mu-Silicium; kernel-side USB for Darwin is not ported. Flashing over USB can occasionally fail to re-enumerate after `oem flashboot`; reconnecting or rebooting the phone into fastboot recovers it | ⚠️ loader only |
| 🧩 UI / SpringBoard | iOS 27.2 boots to SpringBoard with status bar, Settings, touch and apps; see [davinci-ui.md](davinci-ui.md) | ⚠️ icon-baking workaround |

## Known limitations and workarounds

- **Cameras**: `cam=3` (CSID/IFE test pattern into DDR) hangs core 0 on SM7150 when the WM0
  write master starts. Never read CAMNOC `0x42000`/`0xac42000` through `/dev/mem` while a camera
  stream is active. The sensor/power tables and pop-up motor are in place for when the DMA hang
  is solved.
- **Location**: driver and GNSS helpers exist, but fixes are flaky; keep `modem=1` and test
  outdoors before treating location as reliable.
- **GPU icon baking**: icons baked on the Adreno 618 come out wrong; use the CPU icon service
  (`iconservicesagent`) instead of GPU baking until the Adreno/Arcturus path is fixed.
- **Wi-Fi security**: WPA2-PSK (CCMP) and WPA3-SAE (H2E, PMF) work on both bands; WEP,
  WPA-PSK (TKIP), OWE and WPA/WPA2/WPA3-Enterprise are not implemented yet.
- **AWDL**: unicast RX and AirDrop BLE advertising work; broadcast Action RX without the
  unstable monitor vdev and the `_airdrop._tcp` presence tables are still open. A monitor vdev on
  this WCN3998 firmware crashes after roughly 77–116 seconds, so do not rely on it.
- **VoWiFi**: not implemented yet; VoLTE, SMS and mobile data work.
- **Incoming calls (intermittent)**: an incoming call during an LTE→UMTS transition can be
  reported twice and disconnect immediately after answering, with the UI showing “user busy”;
  mobile data itself still works. See [davinci-modem.md](davinci-modem.md#known-open-issue-incoming-calls-failing-with-user-busy).
- **USB flakiness**: after a loader `oem flashboot`, Linux occasionally logs `usb 1-3: USB
  disconnect` / `Cannot enable. Maybe the USB cable is bad?` and fastboot disappears. PCI/XHCI
  bind-unbind or resets do not restore it; reboot the phone to fastboot and continue.
- **Restrictions**: never replace `wlanmdsp.mbn` with a linux-firmware build (it breaks WLAN PD
  bring-up), and never write TFA9874 address `0x52`. No Apple/vendor firmware, IPSW files,
  images or run logs are committed here.

## Boot arguments used by this port

The full list of kernel arguments and their descriptions is in
[boot-args.md](boot-args.md). A representative davinci boot line:

```
rd=md0 gpu=1 metal=1 root_apfs=ufs_darwin ufs=2 ufs_native=1 var_apfs=1 ufs_write=1
bootcpu=7 cpus=8 gic_timer_irq=19 fb_hz=60 metal_gmem_binning=1 thermal=2
cpufreq=1 touchscreen=1 buttons=1 battery=1 launchd_unsecure_cache=1 hv_wdt_pet=1
nointr_consio=1 arcturus_hud=0 backlight=2 torch=3 adsp=1 sensors=1 sound=4 sound_pause=200 mic=4 haptic=5 nfc=2
modem=1 wifi=1 bt=2 bl_auto=1 awdl=1 awdl_chan=149 awdl_dwell_ms=80
awdl_dwell_interval_ms=2000 wifi_mac=02:71:50:00:00:01
```

(Use `sound_pause=200`; the line above is wrapped for readability. Device-specific identity
arguments such as `identity=` are supplied by the loader/board package and are not secrets.)

## Building and booting

Kernel, loader and Darwin images are built with the repository scripts
(`kernel/build.sh`, `arch/arm64/boot/build.sh`, `darwin/userland/inj26.sh`,
`darwin/userland/root26-darwin.sh`, `darwin/tools/mkimage26.py`); the board package
(`board.dts`, `soc.dtsi`, firmware placement) lives on the `devices` branch and is brought in
with `tools/device.py add davinci`. See [building.md](building.md) and
[images.md](images.md).

The boot chain is:

1. Mu-Silicium UEFI loads the resident loader/ramdisk and xnuloader.
2. xnuloader stages the kernel payload and Darwin images.
3. The kernel boots the Darwin 27 system image with the boot arguments above; the small
   `/hakios` image supplies the injected libraries and launchd jobs.

Feature notes: [audio](davinci-audio.md), [camera](davinci-camera.md),
[charging](davinci-charging.md), [data volume](davinci-data-volume.md),
[modem](davinci-modem.md), [Bluetooth](davinci-bt.md), [Wi-Fi](davinci-wifi.md),
[AWDL/AirDrop](davinci-awdl.md), [location](davinci-location.md), [USB](davinci-usb.md),
[UI](davinci-ui.md).

## Repository layout

- `drivers/board/` — SM7150 drivers (display/GPU glue, touch, power, audio, Wi-Fi, modem,
  AWDL, location, NFC, torch, sensors, camera)
- `drivers/iokit/` — IOKit stand-ins (`BoardWLAN`, `BoardBaseband`, `BoardGPU`, …)
- `kernel/lx/` — LinuxKPI layer and the ath10k patch for WCN3998 AWDL
- `include/board/` — board/shared headers; `arch/arm64/boot/` — loader and UEFI chain
- `components/` and `darwin/` — Darwin-side libraries, launchd jobs and image builders
- `Documentation/` — this file and the feature notes
