# Wi-Fi on davinci (SM7150 / WCN3998)

- The WCN3998 radio is driven by Linux ath10k compiled against the LinuxKPI layer
  (`kernel/lx/`, `drivers/board/wifi.c`, `drivers/board/apple80211.c`,
  `drivers/iokit/BoardWLAN.cpp`).
- Bring-up needs `modem=1` and `wifi=1`, a cold boot for the WLAN power domain, and TLMM GPIO73
  (`WLAN_SW_CTRL`) driven high by `wifi.c`; without GPIO73 the modem never starts the WLAN PD
  and WLFW never answers.
- The ath10k changes for AWDL (`RX filter`, NDI start, promisc/monitor hooks) are kept as a
  patch in `kernel/lx/patches-ath10k/0001-awdl-rx-filter-and-ndi-start.patch` and applied by
  `kernel/lx/build.sh` to the pinned Linux source; no firmware is committed.
- `en0` data traffic works (DHCP and network stack), but Darwin's `wifid` station
  scanning/association is not complete yet: Settings shows “Searching” and the kernel answers
  `CURRENT_NETWORK` with error 6. AirDrop works through AWDL without an associated AP.
- `awdl0` is published as an AirLink `IO80211P2PInterface`; see [davinci-awdl.md](davinci-awdl.md)
  and the `wifi=`, `wifi_mac=`, `awdl=` rows in [boot-args.md](boot-args.md).
