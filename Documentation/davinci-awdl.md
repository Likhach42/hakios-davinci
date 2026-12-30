# AWDL and AirDrop on davinci (SM7150 / WCN3998)

## What works

- `drivers/board/awdl.c` implements a software AWDL interface `awdl0` on top of the Linux
  ath10k radio and the LinuxKPI layer (`kernel/lx/src/lx_80211.c`). Boot arguments:
  `awdl=1` (or `wifi_awdl=1`), `awdl_chan=149`, `awdl_dwell_ms=80`,
  `awdl_dwell_interval_ms=2000`.
- `awdl0`'s MAC is derived from the station MAC, and `awdl0` is published as an
  `IO80211P2PInterface` with role `AirLink` and `HakiosAwdlClient` IOUC
  (`drivers/iokit/BoardWLAN.cpp`). `wifip2pd` creates its `AWDLInterface`, and
  `apple80211` reports the 21-byte capability block with the AWDL bit when `awdl0` is up.
- `userland/userland/mkjobs.py` gives `sharingd` the `*-idswake` Mach services (removing
  `nearby-idswake` from `rapportd`) and keeps `mDNSResponder` alive, so `sharingd` starts its
  AirDrop advertiser. With Wi-Fi and Bluetooth up and AirDrop set to **Everyone**, iOS 27
  emits a genuine Apple Type 5 BLE advertisement (`ff 4c 00 05 12 …`) through standard LE
  Extended Advertising.
- Without an Apple ID, AirDrop automatically disables `Contacts Only`; select **Everyone**
  manually for testing.
- Unicast AWDL RX/TX and on-air AWDL management frames are verified; `_airdrop._tcp` service
  handling is not complete yet (`apple80211` sets 120/415 are accepted stubs).

## Open issues

- Broadcast Action frame RX without the monitor vdev is still not delivered by this WCN3998
  firmware.
- A monitor vdev crashes the WCN3998 firmware after about 77–116 seconds (`QMI WLAN_MODE_REQ`
  mode 4); `ath10k_core_start_recovery` is a stub in `lx_80211.c`. Treat the monitor vdev as
  a last-resort experiment only.
- AWDL and station mode coexist: `lx_awdl_release()` pauses AWDL for a station join or scan,
  and `lx_awdl_resume()` restores it after the radio is free (patch 0002).
