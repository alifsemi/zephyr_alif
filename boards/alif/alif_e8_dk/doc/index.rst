.. _alif_e8_dk:

Alif E8 Development Kit
#######################

Overview
********

The Alif E8 Development Kit is the primary development platform for the Ensemble
E4, E6, and E8 SoC family, featuring dual Arm Cortex-M55 processors, one Ethos-U85 NPU
for Generative AI, and dual Ethos-U55 NPUs.

.. note::
   This development kit supports the full E4/E6/E8 SoC family. The E4 and E6 are
   cost-optimized variants with reduced features compared to the E8.

   The E8 supports both RTSS-HE (High-Efficiency) and RTSS-HP (High-Performance)
   Cortex-M55 core targets.

Board Identifiers
*****************

The following board qualifiers are supported:

+----------------------------------------------+----------+------------------+
| Board Identifier                             | SoC      | Core             |
+==============================================+==========+==================+
| ``alif_e8_dk/ae822fa0e5597xx0/rtss_he``      | E8       | RTSS-HE          |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae822fa0e5597xx0/rtss_he/ns``   | E8       | RTSS-HE          |
|                                              |          | (non-secure)     |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae822fa0e5597xx0/rtss_hp``      | E8       | RTSS-HP          |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae822fa0e5597xx0/rtss_hp/ns``   | E8       | RTSS-HP          |
|                                              |          | (non-secure)     |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae822fa0e5597xx0/apss``         | E8       | APSS             |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae402fa0e5597xx0/rtss_he``      | E4       | RTSS-HE          |
+----------------------------------------------+----------+------------------+
| ``alif_e8_dk/ae402fa0e5597xx0/rtss_hp``      | E4       | RTSS-HP          |
+----------------------------------------------+----------+------------------+

Hardware
********

- Alif Ensemble E8 SoC
- Dual Arm Cortex-M55 processors (High-Performance + High-Efficiency)
- 1× Arm Ethos-U85 NPU for Generative AI (256 MAC/cycle, up to 204 GOPS)
- 2× Arm Ethos-U55 NPUs (256 MAC/cycle + 128 MAC/cycle)
- Integrated MRAM (on-chip non-volatile memory)
- USB connectivity
- Multiple GPIO, I2C, SPI, UART interfaces

Serial Port
***********

The default console UART varies by core:

- RTSS-HE (High-Efficiency): UART2 at 115200 baud, 8N1
- RTSS-HP (High-Performance): UART4 at 115200 baud, 8N1

Supported Features
==================

The alif_e8_dk board configuration supports the following hardware features:

+-----------+------------+-------------------------------------+
| Interface | Controller | Driver/Component                    |
+===========+============+=====================================+
| NVIC      | on-chip    | nested vector interrupt controller  |
+-----------+------------+-------------------------------------+
| SYSTICK   | on-chip    | systick                             |
+-----------+------------+-------------------------------------+
| UART      | on-chip    | serial port                         |
+-----------+------------+-------------------------------------+
| GPIO      | on-chip    | gpio                                |
+-----------+------------+-------------------------------------+

Programming and Debugging
*************************

.. note::
   Alif Security Toolkit is required for ``west flash`` support.

Flashing
========

The Alif E8 DK supports flashing via JTAG/SWD using external debug probes.

Build and flash applications using any of the board identifiers listed above,
except the non-secure ``/ns`` ones, see `Building with Trusted Firmware-M`_.
For example:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: alif_e8_dk/ae822fa0e5597xx0/rtss_he
   :goals: build flash

For the High-Performance core:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: alif_e8_dk/ae822fa0e5597xx0/rtss_hp
   :goals: build flash

Debugging
=========

Debug using J-Link debugger via JTAG/SWD interface.

Building with Trusted Firmware-M
================================

The ``alif_e8_dk/ae822fa0e5597xx0/rtss_he/ns`` and
``alif_e8_dk/ae822fa0e5597xx0/rtss_hp/ns`` targets build the application as the
non-secure image of the RTSS-HE and RTSS-HP core respectively. The build also
produces the secure image, built with `Trusted Firmware-M`_ (TF-M), and the
MCUboot bootloader (BL2) that verifies both images.

The TF-M Platform, Internal Trusted Storage, Crypto, Protected Storage and
Initial Attestation partitions are supported, at isolation level 1. The
Initial Attestation partition needs the QCBOR library, which is not part of
the workspace: enable it with
:kconfig:option:`CONFIG_TFM_PARTITION_INITIAL_ATTESTATION` and set
:kconfig:option:`CONFIG_TFM_QCBOR_PATH` to ``DOWNLOAD``. The TF-M build then
fetches QCBOR, so it needs network access.

.. warning::
   This configuration is for development only. The images are signed with the
   TF-M development keys, the TF-M one-time programmable (OTP) memory is
   emulated in MRAM and provisioned with dummy data on first boot, including
   the initial attestation key, and the entropy comes from a seed stored in
   MRAM.

The Secure Enclave services are not available from the non-secure image.
Random numbers come from the TF-M Crypto partition.

Build the application as usual:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: alif_e8_dk/ae822fa0e5597xx0/rtss_he/ns
   :goals: build

Each core uses its own 2 MB region of MRAM, at 0x80000000 for the RTSS-HE core
and at 0x80200000 for the RTSS-HP core. Both regions have the same layout:

+-------------------------+-------+--------------------------------------+
| Offset                  | Size  | Content                              |
+=========================+=======+======================================+
| 0x000000                | 128K  | MCUboot (BL2)                        |
+-------------------------+-------+--------------------------------------+
| 0x020000                | 320K  | TF-M secure image                    |
+-------------------------+-------+--------------------------------------+
| 0x070000                | 512K  | Zephyr non-secure image              |
+-------------------------+-------+--------------------------------------+
| 0x0F0000                | 64K   | Zephyr storage partition             |
+-------------------------+-------+--------------------------------------+
| 0x100000                | 320K  | TF-M secure image update slot        |
+-------------------------+-------+--------------------------------------+
| 0x150000                | 512K  | Zephyr non-secure image update slot  |
+-------------------------+-------+--------------------------------------+
| 0x1D0000                | 64K   | MCUboot scratch area (reserved)      |
+-------------------------+-------+--------------------------------------+
| 0x1E0000                | 64K   | TF-M Protected Storage               |
+-------------------------+-------+--------------------------------------+
| 0x1F0000                | 48K   | TF-M Internal Trusted Storage        |
+-------------------------+-------+--------------------------------------+
| 0x1FC000                | 16K   | TF-M OTP emulation and NV counters   |
+-------------------------+-------+--------------------------------------+

The storage partition, ``storage_partition`` in the devicetree, is the only
part of MRAM that the non-secure image can write, for example with the
settings or ZMS subsystems. The scratch area is not used by the
overwrite-only upgrade strategy of MCUboot, it is reserved so that the layout
does not change if a swap strategy is used.

``west flash`` does not support these targets. Program the following images
with the Alif Security Toolkit at these offsets in the MRAM region of the core,
with MCUboot as the boot image of the core:

- ``build/tfm/bin/bl2.bin`` at offset 0x000000
- ``build/tfm/bin/tfm_s_signed.bin`` at offset 0x020000
- ``build/zephyr/zephyr_ns_signed.bin`` at offset 0x070000

MCUboot uses the overwrite-only upgrade strategy. An update image programmed in
an update slot must be signed with ``imgtool`` using ``--align 16 --pad
--erased-val 0 --overwrite-only``, as the MRAM is written 16 bytes at a time
and the erased value of the slots is zero.

MCUboot provisions its public key, and TF-M its OTP data, on first boot only.
To provision a core again, for example after changing the signing keys,
write zeros to its 16K OTP emulation area at offset 0x1FC000.

References
**********

- `Alif Semiconductor Website <https://alifsemi.com/>`_

.. _Trusted Firmware-M: https://www.trustedfirmware.org/projects/tf-m/
