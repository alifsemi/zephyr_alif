/*
 * Copyright (c) 2026 Alif Semiconductor
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_FLASH_ALIF_FLASH_API_EXTENSIONS_H_
#define ZEPHYR_INCLUDE_DRIVERS_FLASH_ALIF_FLASH_API_EXTENSIONS_H_

#include <zephyr/drivers/flash.h>

enum flash_alif_ex_op {
	/**
	 * Acquire exclusive access and enable mapped reads on this device.
	 * Pair each successful enable with a disable before enabling again.
	 * Coordinate access from other cores separately.
	 */
	FLASH_ALIF_EX_OP_XIP_ENABLE = FLASH_EX_OP_VENDOR_BASE,

	/**
	 * Disable XiP after all mapped accesses finish and release exclusive access.
	 * If disabling XiP fails, exclusive access is retained so the caller can retry.
	 */
	FLASH_ALIF_EX_OP_XIP_DISABLE,
};

#endif /* ZEPHYR_INCLUDE_DRIVERS_FLASH_ALIF_FLASH_API_EXTENSIONS_H_ */
