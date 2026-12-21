.. zephyr:code-sample:: usb-host-msc
   :name: USB host Mass Storage

   Enumerate a USB flash drive in host mode and mount a FAT filesystem on it.

Overview
********

This sample operates the on-chip Synopsys DWC3 USB controller in **host** mode
and uses the host Mass Storage (Bulk-Only Transport / SCSI transparent command
set) class driver to talk to an ordinary USB flash drive.

On startup it:

#. Waits for a mass storage device to be attached.
#. Enumerates it and runs the SCSI discovery sequence
   (TEST UNIT READY / INQUIRY / READ CAPACITY(10)).
#. Prints the device identity (VID/PID, vendor/product strings) and geometry.
#. Registers a disk-access device (``CONFIG_USBH_MSC_DISK_NAME``, default
   ``USB``), mounts the FAT filesystem at ``/USB:``, writes a small demo
   file (``HOSTMSC.TXT``), and lists the root directory.

Requirements
************

* A board whose DWC3 USB controller can run in host mode. A devicetree node
  with compatible ``snps,dwc3-host`` must be enabled (see the board overlay).
* A USB-A host cable/adapter and a FAT-formatted USB flash drive.

Building and Running
********************

This sample ships with a host-mode overlay for the Alif Ensemble E8 DevKit
(RTSS-HP):

.. code-block:: console

   west build -b alif_e8_dk/ae822fa0e5597xx0/rtss_hp \
       samples/subsys/usb/host_msc
   west flash

Insert a FAT-formatted flash drive; the console prints the device information,
creates ``HOSTMSC.TXT`` on the stick, and lists the root directory.

Notes
*****

The Mass Storage class driver currently uses the DWC3 host controller's
synchronous transfer helpers, hence the dependency on ``CONFIG_UHC_DWC3``.
The filesystem is mounted writable so the sample can create ``HOSTMSC.TXT``,
but ``FS_MOUNT_FLAG_NO_FORMAT`` prevents it from reformatting the medium.

Use a FAT32 or exFAT stick (``CONFIG_FS_FATFS_EXFAT`` is enabled). NTFS is
not supported; a mount failure of ``-30`` (``-EROFS``) usually means FatFs
did not recognise the on-disk filesystem.
