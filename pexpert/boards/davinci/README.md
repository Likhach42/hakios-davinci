# Xiaomi Mi 9T (davinci, SM7150)

HXNU port of the davinci board (branch `davinci-hxnu`).

## Status

- [x] Device package scaffold (`board.dts`, `soc.dtsi`) accepted by `tools/boards.py check`.
- [ ] A618 gen1 support in `hxnu-metal-engine` / `gpu` (port from the old `graphics/arcturus` diff).
- [ ] davinci peripherals from the old port: Goodix GT9886 I2C touch, PM6150 haptic, TFA9874 speaker,
      WCD937x mic, AW/PM6150L torch, NXP NFC, WCN3998 Wi-Fi/BT, SM7150 modem, camera sensors,
      PM6150 QG battery, audio ADSP/D53p overlay.
- [ ] Legacy `davinci` branch stays the working reference until this port covers boot + display + touch + GPU.

The full legacy board data is on branch `davinci` (`workbench/devices/davinci/`).
