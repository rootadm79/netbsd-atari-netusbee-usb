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
- The project owner reports using the Falcon's USB and audio support for
  several days with very stable operation. This reflects experience on this
  machine; the specific ongoing USB workloads are not documented here.

## Limits of these results

These results cover one Falcon, one NetUSBee, and the listed USB devices. They
are not a substitute for testing on NetBSD-current or other NetUSBee board
revisions. No automated regression suite or continuous integration job is
provided. Isochronous transfers and suspend/resume remain unsupported.

PTD submission is synchronous and polled. Arbitration when another endpoint
starts while the controller is busy, and cancellation during an in-flight
PTD, still need dedicated review and testing.
