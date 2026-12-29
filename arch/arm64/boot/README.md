# Loader

A UEFI application that plays iBoot's part for the kernel: it finds the payload (kernel, images, boot
arguments) in RAM, picks XNU's memory window, builds the Apple-format device tree and `boot_args`,
and jumps to the kernel. It stays resident: when the kernel is done it returns here with its log, and
the loader takes commands over USB (the fastboot protocol) for the next run. On a phone it also brings
the USB channel up before a one-shot payload's kernel starts, so the run can be followed, stopped and
fetched over fastboot without a host command having to start it (the emulator leaves USB out).

| File | What it is |
| --- | --- |
| `loader.c` | The loader: its entry point, and the list of its parts. One compilation unit. |
| `src/` | The parts, by topic (below). `src/platform.h` has `struct platform`, which says what the loader needs to know of a machine. |
| `platforms.h` | The boards it knows. **Generated** at build time, not in the repository: `build.sh` runs `tools/boards.py gen`, which writes it into `build/boards/` from the device packages that are present (`loader { }` of `arch/arm64/boot/dts/NAME/board.dts`, `platform { }` of the `soc.dtsi` beside it). |
| `efi.h` | The parts of UEFI it uses. |
| `identity.h`, `mkidentity.py` | Which iPhone Darwin is told it runs on, taken from that iPhone's own device tree: `build.sh` makes `identity.h` from the `DeviceTree.bin` that `darwin/tools/unpack.sh` leaves beside the IPSW (`IDENTITY=FILE` for another). It is Apple's data and is never in the repository; without it the loader is built with a placeholder, and iOS does not start. |
| `mkpayload.py` | Packs the "XNUP" payload: kernel + images + boot arguments (and `identity=FILE`, the identity made from your own IPSW). |
| `mkboot.py` | Packs a phone's UEFI and a payload into the Android boot image `fastboot boot` takes. The board's `[uefi]` section says where the UEFI runs; its build (`SILICIUM_UEFI.fd`, `BootShim.bin`, `device-tree.dtb`) is in `firmware/NAME/uefi/`, which is never published. |
| `build.sh` | Makes `platforms.h`, then builds `loader.efi` with clang and lld. No EDK2. The build is reproducible. |

The Redwood board package and its U-Boot/Mu-Silicium port are maintained outside the kernel in the sibling
`poco-x5-pro-device` and `poco-x5-pro-uefi` repositories. Set `HAKIOS_DEVICES` to the device repository when
building the shared loader. The UEFI repository boots this same generic `loader.efi` through U-Boot's `bootefi`
service; it holds the board-specific menu, USB fastboot and UEFI integration.

At EFI entry, the loader clears the text screen and shows the colored HakiOS banner before its hardware and recovery status lines.

## The parts

`loader.c` includes them in this order; a part may use what the parts before it define. They are not
compiled alone: one unit keeps every function local to it, and the binary is the same byte for byte
as when it was one file.

| Part | What it is |
| --- | --- |
| `src/conventions.h` | What the boot shim, the packer and the kernel agree on with the loader. |
| `src/xnu.h` | The kernel's own structures the loader fills in or reads. |
| `src/base.c` | The loader's globals, memory and strings. |
| `src/console.c` | What the loader says, on the screen and into its log; the caches. |
| `src/logstore.c` | The log kept across runs: a raw write to a partition (phone only). |
| `src/devicetree.c` | The writer of the Apple-format device tree. |
| `src/identity_given.c` | Which iPhone Darwin is told it runs on: the one built in (`identity.h`), or the payload's `identity` entry (`mkidentity.py --blob`), so that a loader built with the placeholder -- one that is passed around -- carries no Apple data and is given it at boot. |
| `src/platform.h` | `struct platform`: what the loader needs to know of a machine; includes the generated `platforms.h`. |
| `src/return.c` | The reset, the way back from the kernel, the jump into it. |
| `src/othercore.c` | The kernel on another core: the stub it starts in, its log read while it runs. |
| `src/charger.c` | The battery, read through the firmware's charger protocols. |
| `src/charger_mode.c` | Offline charging animation on a cold boot from a charger plug (`PmicPon` `USB_CHG`/`DC_CHG` with no `HARD_RESET`/`KPDPWR`/`RTC`/`PON1`/`CBLPWR` bits and no PMIC warm reset, so an ordinary reboot with a cable attached does not enter it), or `charger_anim=1` to force once (`charger_anim=0` disables); exits to normal boot after `charger_anim_sec` seconds (default 30 s auto, 12 s forced) or on cable unplug (never shuts down, no `ConIn`). |
| `src/ufs_survey.c` | `ufs=1`: what the phone's storage holds, read only. |
| `src/block_page.h` | The page through which the kernel asks for the storage's blocks, as both sides lay it out. |
| `src/ufs_block.c` | `ufs=2`: the kernel reads the phone's storage through the loader: the page's place, the controller, the firmware's tables. |
| `src/own_partition.c` | The one partition a write may reach: is this it? |
| `src/partition_named.c` | A partition of the phone's storage, by its name. |
| `src/dsu_extents.c` | Where the DSU image lies in userdata: Android's `lp_metadata`, read. |
| `src/dsu_place.c` | The DSU image found on the phone, and read through its extents. |
| `src/ufs_service.c` | `ufs=2`, the service itself: the storage's units and partitions listed, the kernel's requests answered. |
| `src/charger_start.c` | The firmware's charger protocols found, the first reading (`charger.c` reads). |
| `src/othercore_start.c` | The kernel on another core: started through the firmware's power interface, watched. |
| `src/watchdog.c` | The hypervisor's watchdog. |
| `src/exception.c` | A fault of the loader into the log instead of onto the screen; when no kernel is running (`running_live == NULL`) it saves the log and reboots into ABL bootloader fastboot (`reason 2`) instead of hanging forever, and a second fault inside the handler itself triggers an immediate hardware reset. |
| `src/payload.c` | The payload: kernel, images and boot arguments, found and taken apart. |
| `src/nvram.c` | The NVRAM image the kernel is given. |
| `src/unit.c` | This unit's identity: serial number, MLB serial, ECID, the Wi-Fi and Bluetooth addresses, the boot manifest's hash, all from one seed (`identity=` among the boot arguments, which `tools/identity.py` keeps per phone; a random one without it). |
| `src/window.c` | The kernel's memory: the firmware's map and the block chosen from it. |
| `src/pac.c` | Pointer authentication of the kernel image: keys, and the image's pointers signed. |
| `src/run.c` | The kernel loaded, given its device tree and boot arguments, and run. |
| `src/usb_dwc3.c` | Polled DWC3 USB device controller for the Qualcomm UEFI fallback path. |
| `src/usb.c` | The USB command channel: a small server of the fastboot protocol. A transfer that neither completes nor reports a state change within its timeout (4 s while a kernel runs, 10 s in the pre-kernel command loop) is given up instead of hanging forever, and the gadget is restarted (`stop` -> 80 ms VBUS drop with `block_poll`/watchdog feeding -> `start_ex` on the same transfer buffers), throttled to once per 5 s after working transfers and once per 30 s while failing. |
| `src/dsu_write.c` | The system image written through its extents, and nowhere else. |
| `src/dsu.c` | The Darwin system image as an Android DSU image ("oem dsu"). |
| `src/download.c` | Where a download over USB goes, and how much of it fits. |
| `src/commands.c` | The commands taken over USB. |
| `src/ramfb.c` | QEMU's display in the shape of the phone's screen. |

`workbench/loader_test.c` runs the parts that are plain C (`base.c`, `devicetree.c`, `identity_given.c`, `nvram.c`,
`payload.c`, `unit.c`) on the host, and `workbench/loader_window_test.c`, `loader_download_test.c`, `loader_dsu_test.c` and
`loader_own_partition_test.c` the choice of the kernel's memory, the bounds of a download, the finding of the
system image and the one partition a write may reach; the whole loader is compiled without a warning and linked by `make check`
where clang and lld are installed.

Where to look for a change:

- a new board needs none of them: `loader { }` in its board file and `platform { }` in its SoC file;
- something the kernel is to be told of the machine: `src/platform.h` for the value, `src/run.c` where the
  device tree and the boot arguments are made, `tools/boards.py` for the key;
- a new command over USB: `src/commands.c`;
- how the kernel's memory is chosen: `src/window.c`.

## How it knows the board

The UEFI reports a framebuffer; the loader compares its base with `fb-base` of each board and takes the
one that matches. A display that matches none is QEMU's. The board's name then goes to the kernel as
`/chosen/darwin-board`, where the kernel finds its own row (`drivers/board/board.c`).

The storage controller the loader and the kernel may use directly (`ufs_native=`) is where
`ufs` of `platform { }` says; without that key it is not touched.

So a new device needs no code here: its `loader { }` section and its SoC's `platform { }` section, then
`build.sh`. [Documentation/porting.md](../../../Documentation/porting.md) says where each value comes from.

The loader knows the boards whose packages were present when it was built. The repository describes
no phone: `tools/device.py add NAME` brings a phone's package in from the `devices` branch. Built with
none, the loader knows only the emulator's board.

No phone is named in the loader's code, and no phone's numbers are in it: the partition a write may
reach is the board file's `storage { }` as well (below). What differs between boards beyond the framebuffer is in `loader { }`
as well: `uefi-charger = true` says the firmware has Qualcomm's charger protocols, and the loader then
reads the battery through them.

## Where it runs

Under a UEFI started with `fastboot boot`: [Mu-Silicium](https://github.com/Project-Silicium/Mu-Silicium)
on the phones (the `hakios-uefi` repository has the two changes the UEFI needs, and a phone's device repository its own
port), stock firmware under QEMU.

## What it writes to the phone's storage

On a phone as it comes: nothing. The loader has four places where it writes, and each exists only
when one of its explicit commands asks for it:

| Where | When | The code |
| --- | --- | --- |
| A partition named `logdump` | After a run, its log and the kernel's, so that a run that ends in a reset leaves something. A phone without such a partition keeps the log in RAM only. | `src/logstore.c` |
| The Darwin system image stored as an Android DSU image (`system_gsi`) | Only on `fastboot oem dsu patch OFFSET` followed by a download: into the image's own extents, read back. | `src/dsu_write.c` |
| The port's own partition `darwin` | Only for a kernel started with `ufs_write=1`, only past what the build wrote there, and only if the partition's GPT entry is in every field the one the board file's `storage { }` gives. A board without `storage { }` has no such partition. | `src/ufs_service.c`, `src/own_partition.c` |
| The `misc` and `boot` partitions | Only through the explicit `fastboot oem flashboot` / fastbootd commands, which write a downloaded boot image and verify it; they are never run by a plain boot. | `src/commands.c` |

Nothing else calls the firmware's `write_blocks`, and `make check` fails if a fifth place appears
without a row here. No partition table is touched unless one of those explicit commands is run.

Renoir is currently started by a resident USB loader from the team's working tree, which is not in this
repository; it passes the same board name.
