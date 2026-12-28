.. SPDX-License-Identifier: GPL-2.0-only

=====================================
Samsung Exynos Modem 5300/5400 driver
=====================================

The s5xxx_modem driver boots the Samsung Exynos Modem 5300 and 5400 over
PCIe. User space handles the control protocols.

The device tree describes the shared memory as reserved memory. The host
controller sends its MSIs to the same region that has the boot status of
the modem. On the Google Tensor SoCs, the ``memory-region`` of the host and
the ``msi`` entry of the modem have to point to one page of 4 KiB. It has
to be aligned to 4 KiB and below 4 GiB.

The kernel needs REGULATOR on boards that switch the supplies of the modem
or of the GNSS receiver. Crash reports need ALLOW_DEV_COREDUMP, which is on
unless it was turned off with EXPERT.

The host controller must support PCI power control and runtime suspend.
Connect the root port to the modem PMU through the device tree graph.
Enable PCI_PWRCTRL_GENERIC for the root port and provide the PMU supply and
reset. The modem 5400 also needs its clock buffer, or it does not turn on.
The modem 5300 works without it, but then the buffer keeps drawing power
after a shutdown. The modem must be the only device below its root port, as
the driver resets the whole bus.

The bootloader needs the host link to go down within a second. Other users
of the same host can prevent this. The PMU must stay on meanwhile, as the
modem keeps running and asks for the link again.

Firmware
========

Provide the uncompressed files before the driver binds, and keep them, as
the driver reads them again after a crash. A copy in the initramfs alone
is not enough. The driver reads the main image and the settings in several
parts, so do not change the files while the modem boots, which also happens
after a crash. Most of them are specific to the board or device. Their names
are fixed and start with ``samsung/s5300/`` or ``samsung/s5400/``, so there
can only be one modem of each kind.

An older device tree can have the property ``firmware-name`` with files in
another directory. The driver ignores it, so make the files available under
the names above. The settings still have to be those of the same phone.

If the boot fails or the modem crashes, the driver resets the modem and
boots it again at once. If this happens again before the modem was online
for a minute, the driver waits 30 seconds, and then twice as long each
time, up to 16 minutes. The system can sleep while the driver waits.

Main image (``modem/images/default/modem.bin``)
  firmware of the modem, with a table of contents

Handover block (``handover.bin``)
  The driver copies the first 161 bytes of the file as supplied. Numeric
  fields are little endian 32 bit values::

    offset  size
    0       4     version of the format, 1
    4       4     project
    8       4     hardware revision
    12      8     major and minor version of the board
    20      8     modem SKU and modem hardware
    28      12    flags, 0
    40      8     RF sub ID and RF configuration
    48      16    product, stage and variant of the board, and 0
    64      32    IMEIs for both SIM cards, each a string in 16 bytes
    96      65    signature of the IMEIs, a string with 64 hexadecimal digits

  Strings end with a zero byte, and the rest of their field is zero.

Normal and protected settings (``efs/nv_normal.bin``, ``efs/nv_protected.bin``)
  two files with settings and calibration of the device

Leave out optional files that the device does not have, but do not make
them empty.

Replay region (``replay_region.bin``, optional)
  State of the firmware from an earlier boot, 512 KiB. This is a GNU tar
  archive with the member ``replay/dds.bin``, padded with zeros. The mode
  is 0666, the owner ``radio`` (1001) and the group ``system`` (1000).
  The firmware wrote ``replay/dds.bin`` to the partition
  ``modem_userdata``. Set the time of the member to the current time.

GNSS firmware (``kepler.bin``)
  Required only to start the receiver. The image must fit in the 4 MiB
  shared memory region reserved for GNSS.

GNSS configuration (``kepler_config.bin``, optional)
  This replaces the configuration in the image. Its size must match the
  original, including the four bytes that hold the size.

RF configuration (``rf_cfg.bin``, 5400 only)
  configuration of the RF part

Control ports
=============

For modem ``wwan0`` the port names and sysfs types are as follows.

============================  =========  =============================
Port                          Type       Use
============================  =========  =============================
wwan0at0                      AT         AT commands
wwan0sit0 and wwan0sit1       SIT        Control for the two SIM cards
wwan0rfs0                     RFS        File requests from the modem
wwan0oemipc0 to wwan0oemipc7  OEM-IPC    Vendor requests
wwan0oemipc8                  OEM-IPC    Test of the vendor requests
wwan0dm0                      DM         Diagnostic log
wwan0loopback0                LOOPBACK   Loopback test
wwan0rcs0 and wwan0rcs1       RCS        Rich Communication Services
wwan0wfc0 and wwan0wfc1       WFC        Wi-Fi calling
wwan0gnssdump0                GNSS-DUMP  Dump of the GNSS receiver
============================  =========  =============================

Each read returns at most one message. A short read leaves the rest for the
next read, but only use one reader per port. With several of them, another
one can get the next message in between. The driver keeps complete messages
until they use 16 MiB of memory for ``wwan0dm0`` or 8 MiB for any other
port, and at most 64 of them for a closed port. It drops newer ones, as the
modem cannot be told to wait. The memory includes the overhead of the
buffers, so fewer bytes of payload fit, above all with short messages.

These limits are not for all memory that the driver uses. A message that
comes in fragments is only counted once it is complete. The buffer for it
depends on the number of fragments, which usually have 2036 bytes, and
there can be several such messages at a time.

Each write queues one message. Transmission can still time out after the
write returns. A write can fail with EAGAIN and can then be repeated. This
happens with O_NONBLOCK while 16 messages wait to be sent, or if several
applications write to the same port. The maximum write size is 521216 bytes
for ``wwan0sit*``, ``wwan0oemipc0`` to ``wwan0oemipc7`` and ``wwan0wfc0``,
4096 for ``wwan0rfs0`` and 2036 for the others.

Data of the GNSS receiver does not come from ``wwan0gnssdump0``, but from
the GNSS device of its own driver. If the receiver ran before a crash of
the modem, the driver starts it again afterwards, even if no application
has the device open any more. It tries this up to five times, and waits ten
seconds after each failed attempt. If all of them fail, there is no more
data, but reads do not return an error. Close the device and open it again
to try once more. If the driver of the modem is unbound, the GNSS device
goes away and comes back with it.

Only the AT port takes AT commands. Applications that probe ports must
skip the types they do not know, as the firmware of the modem 5400
crashes some seconds after it got an AT command on ``wwan0wfc1``.

The modem asks for its configuration once. The driver waits up to two
seconds for an application to open ``wwan0rfs0`` before continuing boot.

Network interfaces
==================

There can be up to 31 interfaces carrying raw IP packets. The link ID
is the PDP context number minus one. The WWAN core tries to create
link 0 by default. Use ip to add a link for the second context::

  ip link add dev wwan0.1 parentdev wwan0 type wwan linkid 1

Crash reports
=============

If the device tree describes the ``dump`` reset, the driver asks the
bootloader for a report before it boots a crashed modem again. The report
is text with the cause of the crash, the call stack and registers. It is
in ``/sys/class/devcoredump/devcd*/data`` for five minutes, or until
something is written to that file.

There is no report if the link is down when the driver tries to get it, or
if the modem crashed before the driver had finished the boot. While an
earlier report of this modem is still there, the new one is dropped. The
driver only notices this at the end, so the boot takes just as long.

To throw the reports of all devices away until the next boot of the
system, use the following command. The driver still gets the report from
the bootloader, which takes up to a few seconds::

  echo 1 > /sys/class/devcoredump/disabled

Message tracing
===============

The ``s5xxx:s5xxx_tx`` and ``s5xxx:s5xxx_rx`` events record the channel,
flags, payload length and up to 256 payload bytes per frame. RX tracing
runs before channel selection. Payloads can include file data, receiver
traffic and IP packets on the RAW ring. TX tracing records a queued
frame before notification. It excludes bootloader transfers.
