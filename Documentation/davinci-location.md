# Location / GNSS on davinci (SM7150)

- `drivers/board/loc.c` and `drivers/board/mpss.c` bring up the modem's QRTR LOC service,
  parse position/SV indications, and expose GNSS state through `kern.hakios.gnss*`.
- XTRA assistance and network time are handled by `darwin/userland/xtra_fetch.m`,
  `components/location/gnss_kick.c` and `gnss_watch.c`; `gnss_feed.m` feeds modem fixes to
  CoreLocation's simulation manager as on alioth, and `loc_enable.m` turns on Location
  Services' switch for the system apps. These helpers are built by
  `darwin/userland/root26-darwin.sh`; `XTRA3=FILE` can bundle a pre-fetched XTRA file for
  `gnss_kick`.
- Location works at the protocol/daemon level (satellites in view, XTRA, network time), but
  fixes are **flaky** and no reliable indoor fix has been demonstrated; treat location as
  bring-up quality and test outdoors.
- Boot arguments: `modem=1`; `loc_xtra_msg=0x35|0xa7` forces the XTRA message ID for
  diagnostics. See [boot-args.md](boot-args.md).
