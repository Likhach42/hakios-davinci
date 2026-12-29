# UFS and data volume on davinci (SM7150)

- The kernel's UFS driver (`drivers/board/ufs.c`) boots from the Darwin APFS system image and
  supports reads and writes (`ufs=2 ufs_native=1 ufs_write=1`).
- `/private/var` is RAM-backed by default when no writable data volume is mounted. With
  `var_apfs=1` (and the data volume/partition described by the board package) the kernel
  mounts a writable APFS data volume; `var_store` in the small image can save/restore the
  skeleton across boots.
- The kernel's `init/init.c` mounts the system and app cryptexes and sets up `/private/preboot`
  paths, including the baseband `Mav20` firmware directory.
- The `ufs`/`ufs_write`/`var_apfs` boot arguments are listed in [boot-args.md](boot-args.md).
