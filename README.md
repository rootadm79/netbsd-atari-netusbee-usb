# NetUSBee for NetBSD/atari

An experimental USB 1.1 host-controller driver for the ISP1160-based NetUSBee
cartridge on Atari systems. The current prototype targets NetBSD 10.1 on an
Atari Falcon with EtherNEC present in the ROM cartridge slot.

This project adds USB host-controller support to the NetUSBee cartridge.
Ethernet support is provided by NetBSD's existing EtherNEC/`ne` driver and is
not implemented by this project.

The ISP1160's register and FIFO windows overlap the EtherNEC cartridge
mapping. The integration patch shares those mappings through the existing
`ne_mb` attachment and registers NetUSBee as a child of `ne`.

## Current scope

The driver exposes the ISP1160 as a two-port USB root hub and transfers
Philips Transfer Descriptors through the controller's ATL FIFO using PIO.
Control, bulk, and interrupt transfers are implemented. The tested kernel was
built natively on an Atari Falcon with an MC68060/CT60.

Isochronous transfers, suspend/resume, and detaching the host-controller
device are not implemented. Peripheral hot-unplug has been exercised. USB
audio and simultaneous USB mouse plus mass-storage operation have not been
validated.

PTDs are submitted synchronously and polled through the ROM port. The current
implementation does not queue competing transfers while the controller is
busy, and abort/timeout behavior while a PTD is in flight needs further review.
Treat this as a hardware-tested prototype, not production-ready code.

## Source layout

- `sys/arch/atari/dev/netusbee.c` — ISP1160 host-controller implementation.
- `sys/arch/atari/dev/netusbeevar.h` — arguments shared with the EtherNEC
  cartridge attachment.
- `patches/0001-netusbee-integration.patch` — changes to the existing NetBSD
  source files that register the driver and share the cartridge mappings.
- `patches/0002-ethernec-poll-before-init.patch` — independent guard for the
  EtherNEC poller before its receive ring is initialized.
- `TESTING.md` — hardware, build, and functional results.

## Integrating into a NetBSD source tree

This snapshot was developed against NetBSD 10.1. From the root of a matching
NetBSD source tree, apply the integration patch from this repository and copy
the driver files into the source tree:

```sh
patch -p1 < /path/to/netbsd-atari-netusbee-usb/patches/0001-netusbee-integration.patch
cp /path/to/netbsd-atari-netusbee-usb/sys/arch/atari/dev/netusbee.c sys/arch/atari/dev/
cp /path/to/netbsd-atari-netusbee-usb/sys/arch/atari/dev/netusbeevar.h sys/arch/atari/dev/
```

The Atari kernel configuration needs the existing EtherNEC attachment and
these USB attachment entries:

```text
ne0 at mainbus0
netusbee0 at ne0
usb* at netusbee?
uhub* at usb?
uhub* at uhub? port ? configuration ? interface ?
uhidev* at uhub? port ? configuration ? interface ?
ums* at uhidev? reportid ?
ukbd* at uhidev? reportid ?
uhid* at uhidev? reportid ?
umass* at uhub? port ? configuration ? interface ?
```

Add the USB child drivers required by the devices you intend to use. For a
wscons mouse, the kernel also needs the `wsmux` pseudo-device; that is separate
from the host-controller driver.

Build the configured kernel with the normal NetBSD kernel build process. The
patch is not yet part of NetBSD and should be treated as experimental.

## Licensing and provenance

The new driver files are attributed to Michal Pavlis under a two-clause BSD
license. FreeMiNT's GPL-licensed NetUSBee implementation was consulted as a
hardware-behavior reference; this is a separate NetBSD driver, not a FreeMiNT
port. Review source provenance and license compatibility before proposing it
upstream.
