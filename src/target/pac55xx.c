/*
 * This file is part of the Black Magic Debug project.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * This file implements support for the Qorvo (formerly Active-Semi) PAC55xx series (Cortex-M4F), providing Flash
 * programming.
 *
 * References:
 * PAC55xx support in libopencm3: https://github.com/libopencm3/libopencm3 (include/libopencm3/pac55xx/memctl.h)
 * PAC55xx Flash driver of OpenOCD: https://github.com/openocd-org/openocd (src/flash/nor/pac55xx.c)
 * Qorvo's Flash algorithm for Keil, and pac5xxx_memory.h of their SDK
 *
 * The Flash is erased in pages of 1KiB, and written in blocks of 16 bytes. Apart from the one for the firmware, there
 * are three more pages ("INFO") with calibration data, security settings, and a fuse which disables SWD permanently.
 * These are not made available here on purpose. This is also the reason for not using mass erase, some of its variants
 * include them.
 */

#include "general.h"
#include "target.h"
#include "target_internal.h"
#include "cortexm.h"

#define PAC55XX_FLASH_BASE       0x00000000U
#define PAC55XX_FLASH_SIZE       0x00020000U
#define PAC55XX_FLASH_PAGE_SIZE  0x400U
#define PAC55XX_FLASH_BLOCK_SIZE 16U
/* An erase takes no more than 2ms, and a write much less */
#define PAC55XX_FLASH_TIMEOUT_MS 100U

#define PAC55XX_SRAM_BASE 0x20000000U
#define PAC55XX_SRAM_SIZE 0x00008000U

/* This is in the INFO-2 page, and has the digits of the part number: 0x5524 for a PAC5524 */
#define PAC55XX_DEVICE_ID 0x00100408U

#define PAC55XX_MEMCTL_BASE                0x400d0000U
#define PAC55XX_MEMCTL_CTRL                (PAC55XX_MEMCTL_BASE + 0x00U)
#define PAC55XX_MEMCTL_CTRL_WRITE_COUNT    (3U << 8U) /* Words written to the block so far */
#define PAC55XX_MEMCTL_STATUS              (PAC55XX_MEMCTL_BASE + 0x04U)
#define PAC55XX_MEMCTL_STATUS_WRITE_BUSY   (1U << 0U)
#define PAC55XX_MEMCTL_STATUS_ERASE_BUSY   (1U << 1U)
#define PAC55XX_MEMCTL_FLASH_LOCK          (PAC55XX_MEMCTL_BASE + 0x08U)
#define PAC55XX_MEMCTL_FLASH_LOCK_LOCKED   0x00000000U
#define PAC55XX_MEMCTL_FLASH_LOCK_KEY_CTRL 0xd513b490U /* Allows for writing to PAC55XX_MEMCTL_CTRL */
#define PAC55XX_MEMCTL_FLASH_LOCK_KEY      0x43df140aU /* Allows for erasing and writing the Flash */
#define PAC55XX_MEMCTL_FLASH_PAGE          (PAC55XX_MEMCTL_BASE + 0x0cU)
#define PAC55XX_MEMCTL_FLASH_ERASE         (PAC55XX_MEMCTL_BASE + 0x20U)
#define PAC55XX_MEMCTL_FLASH_ERASE_PAGE    0x8c799ca7U /* Erases the page selected by PAC55XX_MEMCTL_FLASH_PAGE */

static bool pac55xx_flash_prepare(target_flash_s *flash);
static bool pac55xx_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len);
static bool pac55xx_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len);
static bool pac55xx_flash_done(target_flash_s *flash);

static void pac55xx_add_flash(target_s *const target)
{
	target_flash_s *const flash = calloc(1, sizeof(*flash));
	if (!flash) { /* calloc failed: heap exhaustion */
		DEBUG_ERROR("calloc: failed in %s\n", __func__);
		return;
	}

	flash->start = PAC55XX_FLASH_BASE;
	flash->length = PAC55XX_FLASH_SIZE;
	flash->blocksize = PAC55XX_FLASH_PAGE_SIZE;
	flash->writesize = PAC55XX_FLASH_BLOCK_SIZE;
	flash->erased = 0xffU;
	flash->prepare = pac55xx_flash_prepare;
	flash->erase = pac55xx_flash_erase;
	flash->write = pac55xx_flash_write;
	flash->done = pac55xx_flash_done;
	target_add_flash(target, flash);
}

bool pac55xx_probe(target_s *const target)
{
	/* The ROM table only has the generic numbers of a Cortex-M4, so go by the device ID */
	switch (target_mem32_read16(target, PAC55XX_DEVICE_ID)) {
	case 0x5523U:
		target->driver = "PAC5523";
		break;
	case 0x5524U:
		target->driver = "PAC5524";
		break;
	case 0x5526U:
		target->driver = "PAC5526";
		break;
	case 0x5527U:
		target->driver = "PAC5527";
		break;
	case 0x5532U:
		target->driver = "PAC5532";
		break;
	case 0x5556U:
		target->driver = "PAC5556";
		break;
	default:
		return false;
	}

	target_add_ram32(target, PAC55XX_SRAM_BASE, PAC55XX_SRAM_SIZE);
	pac55xx_add_flash(target);
	return true;
}

static bool pac55xx_flash_wait_complete(target_s *const target)
{
	platform_timeout_s timeout;
	platform_timeout_set(&timeout, PAC55XX_FLASH_TIMEOUT_MS);
	while (target_mem32_read32(target, PAC55XX_MEMCTL_STATUS) &
		(PAC55XX_MEMCTL_STATUS_WRITE_BUSY | PAC55XX_MEMCTL_STATUS_ERASE_BUSY)) {
		if (target_check_error(target))
			return false;
		if (platform_timeout_is_expired(&timeout)) {
			DEBUG_ERROR("%s: timed out\n", __func__);
			return false;
		}
	}
	return !target_check_error(target);
}

static bool pac55xx_flash_prepare(target_flash_s *const flash)
{
	target_s *const target = flash->t;
	/* Start from the beginning of a block, whatever happened before */
	target_mem32_write32(target, PAC55XX_MEMCTL_FLASH_LOCK, PAC55XX_MEMCTL_FLASH_LOCK_KEY_CTRL);
	const uint32_t ctrl = target_mem32_read32(target, PAC55XX_MEMCTL_CTRL);
	target_mem32_write32(target, PAC55XX_MEMCTL_CTRL, ctrl & ~PAC55XX_MEMCTL_CTRL_WRITE_COUNT);
	/* And unlock the Flash */
	target_mem32_write32(target, PAC55XX_MEMCTL_FLASH_LOCK, PAC55XX_MEMCTL_FLASH_LOCK_KEY);
	return !target_check_error(target);
}

static bool pac55xx_flash_erase(target_flash_s *const flash, const target_addr_t addr, const size_t len)
{
	(void)len;
	const uint32_t page = (addr - PAC55XX_FLASH_BASE) / PAC55XX_FLASH_PAGE_SIZE;
	target_mem32_write32(flash->t, PAC55XX_MEMCTL_FLASH_PAGE, page);
	target_mem32_write32(flash->t, PAC55XX_MEMCTL_FLASH_ERASE, PAC55XX_MEMCTL_FLASH_ERASE_PAGE);
	return pac55xx_flash_wait_complete(flash->t);
}

static bool pac55xx_flash_write(
	target_flash_s *const flash, const target_addr_t dest, const void *const src, const size_t len)
{
	for (size_t offset = 0U; offset < len; offset += PAC55XX_FLASH_BLOCK_SIZE) {
		target_mem32_write(flash->t, dest + offset, (const uint8_t *)src + offset, PAC55XX_FLASH_BLOCK_SIZE);
		if (!pac55xx_flash_wait_complete(flash->t))
			return false;
	}
	return true;
}

static bool pac55xx_flash_done(target_flash_s *const flash)
{
	target_mem32_write32(flash->t, PAC55XX_MEMCTL_FLASH_LOCK, PAC55XX_MEMCTL_FLASH_LOCK_LOCKED);
	return !target_check_error(flash->t);
}
