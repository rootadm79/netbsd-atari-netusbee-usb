# Testing record

## Tested setup

- Atari Falcon with CT60/MC68060 and 512 MiB RAM.
- NetBSD 10.1_STABLE, m68k, kernel build `FALCON` #18.
- NetUSBee with EtherNEC in the ROM cartridge slot.
- PNY USB flash drive containing a Windows installer.
- Dell MS116 USB optical mouse.

## Results

- Kernel built natively on the Falcon with `-Werror` and booted successfully.
- Root hub enumerated both physical ports.
- A 65,536-byte mass-storage read spanning 128 sectors succeeded, including a
  range that had failed before the 32-bit transfer-progress fix.
- Read-only MSDOS/FAT mounting, root-directory listing, and normal unmount
  succeeded twice.
- An explicitly authorized read/write check created a temporary file, synced
  it, compared its contents, removed it, synced again, and unmounted cleanly.
  The Windows installer files were not modified.
- Removing the flash drive detached `sd`, `scsibus`, and `umass` without a
  kernel panic or a stuck mount.
- The Dell mouse enumerated through `uhidev` and `ums`, creating `wsmouse0`.
  Xorg pointer operation and simultaneous mouse/storage use were not validated
  as part of the host-controller test.

## Limits of these results

These results cover one Falcon, one NetUSBee, and the listed USB devices. They
are not a substitute for testing on NetBSD-current or other NetUSBee board
revisions. No automated regression suite or continuous integration job is
provided. Isochronous transfers and suspend/resume remain unsupported.

PTD submission is synchronous and polled. Arbitration when another endpoint
starts while the controller is busy, and cancellation during an in-flight
PTD, still need dedicated review and testing.

## Xorg R7 Atari DDX (not yet run on the display)

- Both DDX sources compiled natively on the Falcon with `-fPIC -Wall -Werror`
  against its NetBSD 10.1/Xorg headers and linked into a temporary m68k module.
- After removing redundant direct view-display ioctls, both module objects
  were rebuilt against the same updated header and relinked in `/tmp`; the
  resulting NetBSD/m68k module exports `atariModuleData`. It was not loaded,
  and no display-changing ioctl was issued.
- The ordered public-ABI patches apply to a temporary copy of the exact
  Falcon NetBSD 10.1 headers. Native compile-time assertions passed for the
  structure sizes, pointer offsets, and VIO ioctl request values.
- The working kernel source still lacks patch 0003's clearing of
  `bmap_t.vga_address` on userland `VIOCGBMAP` copyout. Do not load the module
  or issue that ioctl until a kernel with the fix is installed. No kernel
  rebuild, installation, or restart was done during this preparation.
- Mode readback, planar rendering, palette changes, VT switching, and
  restoration of the 640×400×1 console remain hardware acceptance tests.
