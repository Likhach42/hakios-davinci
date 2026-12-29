# USB on davinci (SM7150)

- USB in the **loader/UEFI** path works: Mu-Silicium UEFI provides fastboot and xnuloader
  command transport, and the Linux host flasher scripts use it to stage the kernel and images.
- **Kernel USB** for Darwin (host/device stack) is not ported on this port; do not expect
  gadget or host USB in iOS.
- Flashing caveat: after a loader `oem flashboot`, the device occasionally drops off Linux USB
  (`usb 1-3: USB disconnect`, `Cannot enable. Maybe the USB cable is bad?`, descriptor
  `-71`). PCI/XHCI unbind-bind or resets did not recover it; reboot the phone to fastboot with
  the cable connected and retry.
- The boot chain is Mu-Silicium UEFI → xnuloader → XNU; build/flash commands are in
  [davinci.md](davinci.md) and [images.md](images.md).
