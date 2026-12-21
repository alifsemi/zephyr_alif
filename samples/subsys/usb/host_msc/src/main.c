/*
 * Copyright (c) 2025 Alif Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * USB host Mass Storage sample.
 *
 * Waits for a USB flash drive to be attached to the DWC3 host controller,
 * enumerates it through the host Mass Storage (Bulk-Only Transport / SCSI)
 * class driver, prints its identity and geometry, then mounts the FAT
 * filesystem on the medium, writes a small demo file, and lists the root
 * directory.
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/usb/uhc.h>
#include <zephyr/fs/fs.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/usb/host/msc.h>

#include <ff.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(host_msc, LOG_LEVEL_INF);

#define USB_HOST_NODE DT_NODELABEL(usb)
BUILD_ASSERT(DT_NODE_HAS_STATUS(USB_HOST_NODE, okay),
	     "USB host controller node (snps,dwc3-host) is not enabled; "
	     "add a board overlay for this sample.");

/* The MSC driver registers the medium under CONFIG_USBH_MSC_DISK_NAME, so the
 * FAT volume/mount point is "/<name>:", e.g. "/USB:".
 */
#define DISK_MOUNT_PT "/" CONFIG_USBH_MSC_DISK_NAME ":"

static const struct device *const uhc_dev = DEVICE_DT_GET(USB_HOST_NODE);

static struct usbh_msc_dev msc;

static FATFS fat_fs;
static struct fs_mount_t mp = {
	.type = FS_FATFS,
	.fs_data = &fat_fs,
	.mnt_point = DISK_MOUNT_PT,
	/* Writable mount; NO_FORMAT keeps the sample from reformatting the stick. */
	.flags = FS_MOUNT_FLAG_NO_FORMAT,
};

#define DEMO_FILE_NAME "Demo.txt"
#define DEMO_FILE_PATH DISK_MOUNT_PT "/" DEMO_FILE_NAME
#define DEMO_FILE_MSG  "hello from USB host MSC\n"

/* Required by uhc_init(); MSC uses the DWC3 sync helpers, so events are unused. */
static int uhc_event_cb(const struct device *dev,
			const struct uhc_event *const event)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(event);
	return 0;
}

static void list_dir(const char *path)
{
	struct fs_dir_t dir;
	struct fs_dirent ent;
	int ret;

	fs_dir_t_init(&dir);

	ret = fs_opendir(&dir, path);
	if (ret) {
		LOG_ERR("opendir %s failed (%d)", path, ret);
		return;
	}

	LOG_INF("Contents of %s:", path);
	while (1) {
		ret = fs_readdir(&dir, &ent);
		if (ret || ent.name[0] == '\0') {
			break;
		}

		LOG_INF("  %-4s %s (%zu bytes)",
			ent.type == FS_DIR_ENTRY_DIR ? "DIR" : "FILE",
			ent.name, ent.size);
	}

	fs_closedir(&dir);
}

/* Create/overwrite a small file so the host→device write path is exercised. */
static void write_demo_file(void)
{
	struct fs_file_t file;
	char readback[64];
	ssize_t n;
	int ret;

	fs_file_t_init(&file);

	ret = fs_open(&file, DEMO_FILE_PATH, FS_O_CREATE | FS_O_WRITE);
	if (ret) {
		LOG_ERR("fs_open %s failed (%d)", DEMO_FILE_PATH, ret);
		return;
	}

	n = fs_write(&file, DEMO_FILE_MSG, sizeof(DEMO_FILE_MSG) - 1);
	if (n < 0) {
		LOG_ERR("fs_write failed (%d)", (int)n);
		fs_close(&file);
		return;
	}

	ret = fs_close(&file);
	if (ret) {
		LOG_ERR("fs_close after write failed (%d)", ret);
		return;
	}

	LOG_INF("Wrote %d bytes to %s", (int)n, DEMO_FILE_PATH);

	/* Read back to confirm the SCSI WRITE path landed on the medium. */
	fs_file_t_init(&file);
	ret = fs_open(&file, DEMO_FILE_PATH, FS_O_READ);
	if (ret) {
		LOG_ERR("fs_open for readback failed (%d)", ret);
		return;
	}

	memset(readback, 0, sizeof(readback));
	n = fs_read(&file, readback, sizeof(readback) - 1);
	fs_close(&file);

	if (n < 0) {
		LOG_ERR("fs_read readback failed (%d)", (int)n);
		return;
	}

	LOG_INF("Read back %d bytes: \"%s\"", (int)n, readback);
}

/* Identify the on-disk layout so mount failures are actionable. */
static void dump_sector0(struct usbh_msc_dev *msc_dev)
{
	uint8_t sector[512];
	char oem[9];
	int ret;

	if (msc_dev->block_size != 512) {
		LOG_WRN("Skip sector dump: unsupported block size %u",
			msc_dev->block_size);
		return;
	}

	ret = usbh_msc_read(msc_dev, 0, 1, sector);
	if (ret < 0) {
		LOG_ERR("Failed to read LBA 0 (%d)", ret);
		return;
	}

	LOG_INF("LBA0: %02x %02x %02x %02x %02x %02x %02x %02x "
		"%02x %02x %02x %02x 55aa=%02x%02x",
		sector[0], sector[1], sector[2], sector[3],
		sector[4], sector[5], sector[6], sector[7],
		sector[8], sector[9], sector[10], sector[11],
		sector[510], sector[511]);

	memcpy(oem, &sector[3], 8);
	oem[8] = '\0';

	if (sector[510] == 0x55 && sector[511] == 0xAA) {
		/* Protective/legacy MBR, or boot sector */
		if (memcmp(&sector[82], "FAT32", 5) == 0 ||
		    memcmp(&sector[54], "FAT", 3) == 0) {
			LOG_INF("LBA0 looks like a FAT boot sector (OEM '%s')",
				oem);
		} else if (memcmp(&sector[3], "EXFAT   ", 8) == 0) {
			LOG_INF("LBA0 looks like an exFAT boot sector");
		} else if (memcmp(&sector[3], "NTFS    ", 8) == 0) {
			LOG_INF("LBA0 looks like NTFS (not supported by FatFs)");
		} else if (sector[450] == 0xEE) {
			LOG_INF("LBA0 is a protective MBR (GPT disk)");
		} else {
			uint8_t ptype = sector[450];
			uint32_t start = sys_get_le32(&sector[454]);

			LOG_INF("LBA0 is an MBR; part0 type=0x%02x start_lba=%u",
				ptype, start);
			if (start != 0 && start < msc_dev->block_count) {
				ret = usbh_msc_read(msc_dev, start, 1, sector);
				if (ret < 0) {
					LOG_ERR("Failed to read partition LBA %u (%d)",
						start, ret);
					return;
				}
				LOG_INF("Part0 LBA%u: OEM '%.8s' 55aa=%02x%02x",
					start, &sector[3],
					sector[510], sector[511]);
			}
		}
	} else if (memcmp(&sector[0], "EFI PART", 8) == 0) {
		LOG_INF("LBA0 looks like a GPT header (unexpected at LBA0)");
	} else {
		LOG_WRN("LBA0 has no 0x55AA signature; media may be blank");
	}
}

int main(void)
{
	int ret;

	LOG_INF("USB host Mass Storage sample");

	if (!device_is_ready(uhc_dev)) {
		LOG_ERR("USB host controller %s not ready", uhc_dev->name);
		return 0;
	}

	/* device_is_ready() only means the driver probed; the DWC3/xHCI
	 * controller itself still needs uhc_init()/uhc_enable() before
	 * usbh_msc_probe() can enumerate a device.
	 */
	ret = uhc_init(uhc_dev, uhc_event_cb, NULL);
	if (ret) {
		LOG_ERR("uhc_init failed (%d)", ret);
		return 0;
	}

	ret = uhc_enable(uhc_dev);
	if (ret) {
		LOG_ERR("uhc_enable failed (%d)", ret);
		return 0;
	}

	LOG_INF("Waiting for a USB mass storage device on %s ...",
		uhc_dev->name);

	while (1) {
		ret = usbh_msc_probe(uhc_dev, &msc);
		if (ret == 0) {
			break;
		}

		LOG_WRN("probe failed (%d), retrying", ret);
		k_sleep(K_MSEC(500));
	}

	LOG_INF("Attached %04x:%04x '%s %s' rev '%s'",
		msc.vid, msc.pid, msc.vendor, msc.product, msc.revision);
	LOG_INF("Capacity: %u blocks x %u bytes (%llu MiB)",
		msc.block_count, msc.block_size,
		((uint64_t)msc.block_count * msc.block_size) >> 20);

	dump_sector0(&msc);

	ret = fs_mount(&mp);
	if (ret) {
		LOG_ERR("Failed to mount FAT/exFAT filesystem at %s (%d)",
			DISK_MOUNT_PT, ret);
		LOG_ERR("Format the stick as FAT32 or exFAT (not NTFS); "
			"sample will not format the medium.");
		return 0;
	}

	LOG_INF("Mounted FAT filesystem at %s", DISK_MOUNT_PT);
	write_demo_file();
	list_dir(DISK_MOUNT_PT);

	LOG_INF("Sample complete");
	return 0;
}
