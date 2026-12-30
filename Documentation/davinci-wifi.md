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
  `kernel/lx/patches-ath10k/0002-awdl-yield-station-coexist.patch` releases the radio from
  AWDL before a station join or scan and resumes it afterwards.
- Station mode works end to end through Darwin's `wifid`/`apple80211` path:
  - `apple80211` implements the iOS 27 station getters/setters and the 2280-byte Darwin 26/27
    scan record (with timestamp at `0x8d0` and PHY mode at `0x8e0`), plus the MFP capability
    bit so `wifid` selects PMF for WPA3;
  - scans, auto-join, SAE authentication, association, 4-way handshake, DHCP/IPv4 and network
    traffic work on both 2.4 GHz and 5 GHz;
  - WPA2-PSK (CCMP) and WPA3-SAE (H2E, PMF, BIP-CMAC-128) are supported. The SAE exchange runs
    in the host (`kernel/lx/src/lx_wpa.c`, `kernel/lx/sae/` using hostap's SAE code and
    Mbed TLS); the firmware leaves SAE to the host.
  - Implementation details fixed during bring-up: full RSN/RSNXE length in message 2, IGTK
    KDE length 28 and trailing padding in key data, SAE AES-CMAC MIC over a zeroed MIC field,
    management frames sent in clear, broadcast/multicast data using the group key, station
    `supp_rates` indexed by channel band, and idempotent TrustZone MSA assignment so firmware
    never restarts on a repeated join.
- Not implemented yet: WEP, WPA-PSK (TKIP), OWE and WPA/WPA2/WPA3-Enterprise (802.1X/EAP).
- `awdl0` is published as an AirLink `IO80211P2PInterface`; see [davinci-awdl.md](davinci-awdl.md)
  and the `wifi=`, `wifi_mac=`, `awdl=` rows in [boot-args.md](boot-args.md).
