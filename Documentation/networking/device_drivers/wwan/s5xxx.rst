.. SPDX-License-Identifier: GPL-2.0-only

=====================================
Samsung Exynos Modem 5300/5400 driver
=====================================

The s5xxx_modem driver supports the Samsung Exynos Modem 5300 and 5400, which
are connected over PCIe in phones with the Google Tensor SoCs. It boots the
modem, and boots it again after a crash. It does not implement any of the
control protocols, which is the job of a user space application like
ModemManager.

Firmware
========
The modem has no storage, and the driver loads all its files. The property
``firmware-name`` of the devicetree has their names, in this order. Most of the
files depend on the board or on the device, so user space has to provide them,
and only the main image can come from a package.

The driver reads the files in parts, so they must not be compressed.

Main image
  firmware of the modem, with a table of contents

Handover block
  161 bytes that tell the firmware which device it runs on. All numbers are 32-bit
  little endian::

    offset  size
    0       4     version of the format, 1
    4       4     project
    8       4     hardware revision
    12      8     major and minor version of the board
    20      8     modem SKU and modem hardware
    28      12    flags, 0
    40      8     RF sub-ID and RF configuration
    48      16    product, stage and variant of the board, and 0
    64      32    IMEIs for both SIM cards, each padded with zeros to 16 bytes
    96      65    signature of the IMEIs, a string with 64 hexadecimal digits

Normal and protected settings
  two files with settings and calibration of the device

Replay region (optional)
  state of the firmware from an earlier boot

GNSS firmware (optional)
  firmware of the GNSS receiver

GNSS configuration (optional)
  configuration of the GNSS receiver, which replaces the one in its firmware

RF configuration (5400 only)
  configuration of the RF part

Control ports
=============
The driver creates these WWAN ports:

- ``at0``: AT commands
- ``sit0`` and ``sit1``: the main control protocol, for each of the SIM cards
- ``rfs0``: the modem reads and writes files of the host
- ``oemipc0`` to ``oemipc3``: requests to the vendor of the device

A read returns one message, and a write sends one.

The modem asks for its configuration only once, through ``rfs0``. The driver
waits up to two seconds for an application to open that port before it lets the
modem continue to boot.

Network interfaces
==================
There can be up to 30 network interfaces with raw IP packets. The link ID is the
number of the PDP context minus one. The interface with link ID 0 always exists.
Others can be created with the ip tool::

  ip link add dev wwan0.1 parentdev wwan0 type wwan linkid 1

Tracing
=======
The trace events ``s5xxx:s5xxx_tx`` and ``s5xxx:s5xxx_rx`` have the messages of all
control ports.
