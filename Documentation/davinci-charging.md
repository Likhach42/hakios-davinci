# Battery and charging on davinci (SM7150)

- The loader runs the Mu-Silicium UEFI charger/fuel-gauge firmware and passes battery state
  (SOC, voltage, current, temperature, charging) to the kernel; `battery=1` maps it into
  Darwin's battery service (`drivers/board/battery.c`, `drivers/iokit/BoardBattery.cpp`).
- Quick Charge 9 V is negotiated by the loader by releasing the D+/D− line after detection
  (`arch/arm64/boot` battery/QC code); the passive QC profile avoids APSD interference.
- Boot argument `battery=1` is part of the working davinci boot line. Charger/battery sysctls
  and status-bar/lock-screen display are covered by the battery driver and host tests.

Known caveat: the charging policy is tuned for the UEFI charger; do not expect arbitrary USB-PD
PPS negotiation from Darwin.
