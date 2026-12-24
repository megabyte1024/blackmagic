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
 * This file implements support for the Infineon XMC1000 series (Cortex-M0), providing resets and Flash programming.
 *
 * References:
 * XMC1000 parts of Infineon's XMCLib: https://github.com/Infineon/mtb-xmclib-cat3 (xmc1_flash.c and xmc1_flash.h)
 *
 * A reset takes the SWD pins away, and it's the startup software in the boot ROM which brings them back. Catching the
 * reset vector stops the core ahead of that, and nothing but a power cycle gets the part to respond again. So let the
 * startup software run, and stop at the first instruction of the firmware instead.
 *
 * The Flash is erased in pages of 256 bytes, and written in blocks of 16 bytes. Once told what to do, the controller
 * gets going by writing to the Flash itself. Everything below XMC1000_FLASH_BASE is off limits here: that's where the
 * boot mode is configured, and the wrong one makes the part inaccessible for good.
 */

#include "general.h"
#include "exception.h"
#include "target.h"
#include "target_internal.h"
#include "cortexm.h"
#include "adiv5.h"

/* The part number in the ROM table, which is the same for all of the series */
#define ID_XMC1000 0x1edU

#define XMC1000_SRAM_BASE 0x20000000U

/* Memory sizes: that of the Flash is in 4KiB, and includes the part which is not for the firmware. SRAM is in 1KiB. */
#define XMC1000_PAU_FLSIZE          0x40000404U
#define XMC1000_PAU_FLSIZE_SHIFT    12U
#define XMC1000_PAU_FLSIZE_MASK     0x3fU
#define XMC1000_PAU_RAM0SIZE        0x40000410U
#define XMC1000_PAU_RAM0SIZE_SHIFT  8U
#define XMC1000_PAU_RAM0SIZE_MASK   0x1fU

/* Flash controller, the registers are 16 bits wide */
#define XMC1000_NVM_BASE           0x40050000U
#define XMC1000_NVM_STATUS         (XMC1000_NVM_BASE + 0x0U)
#define XMC1000_NVM_STATUS_BUSY    (1U << 0U)
#define XMC1000_NVM_STATUS_VERR    (3U << 2U) /* What was written does not read back right */
#define XMC1000_NVM_STATUS_WRPERR  (1U << 6U) /* The block was written in the wrong way, or is protected */
#define XMC1000_NVM_PROG           (XMC1000_NVM_BASE + 0x4U)
#define XMC1000_NVM_PROG_IDLE      0x0U
#define XMC1000_NVM_PROG_WRITE     0x61U /* Write and verify blocks until told otherwise */
#define XMC1000_NVM_PROG_ERASE     0xa2U /* Erase pages until told otherwise */
#define XMC1000_NVM_PROG_RST_VERR  (1U << 12U)
#define XMC1000_NVM_PROG_RST_ECC   (1U << 13U)

#define XMC1000_FLASH_PAGE_SIZE  256U
#define XMC1000_FLASH_BLOCK_SIZE 16U
/* Much longer than any of these take */
#define XMC1000_FLASH_TIMEOUT_MS 250U

/* Flash for the firmware, which starts with the initial stack pointer and the entry point. The largest has 200KiB. */
#define XMC1000_FLASH_BASE  0x10001000U
#define XMC1000_FLASH_END   0x10033000U
#define XMC1000_ENTRY_POINT (XMC1000_FLASH_BASE + 4U)

/* Getting to the firmware takes about 20ms, but it might also be that there is none */
#define XMC1000_STARTUP_TIMEOUT_MS 500U

static void xmc1000_reset(target_s *target);
static bool xmc1000_flash_prepare(target_flash_s *flash);
static bool xmc1000_flash_erase(target_flash_s *flash, target_addr_t addr, size_t len);
static bool xmc1000_flash_write(target_flash_s *flash, target_addr_t dest, const void *src, size_t len);
static bool xmc1000_flash_done(target_flash_s *flash);

static void xmc1000_add_flash(target_s *const target, const size_t length)
{
	target_flash_s *const flash = calloc(1, sizeof(*flash));
	if (!flash) { /* calloc failed: heap exhaustion */
		DEBUG_ERROR("calloc: failed in %s\n", __func__);
		return;
	}

	flash->start = XMC1000_FLASH_BASE;
	flash->length = length;
	flash->blocksize = XMC1000_FLASH_PAGE_SIZE;
	flash->writesize = XMC1000_FLASH_BLOCK_SIZE;
	flash->erased = 0xffU;
	flash->prepare = xmc1000_flash_prepare;
	flash->erase = xmc1000_flash_erase;
	flash->write = xmc1000_flash_write;
	flash->done = xmc1000_flash_done;
	target_add_flash(target, flash);
}

bool xmc1000_probe(target_s *const target)
{
	if (target->part_id != ID_XMC1000)
		return false;

	target->driver = "XMC1000";
	target->reset = xmc1000_reset;
	/* Do not catch the reset vector when it's the firmware that resets the part, either */
	cortexm_demcr_write(target, cortexm_demcr_read(target) & ~CORTEXM_DEMCR_VC_CORERESET);

	const uint32_t flash_size =
		(target_mem32_read32(target, XMC1000_PAU_FLSIZE) >> XMC1000_PAU_FLSIZE_SHIFT) & XMC1000_PAU_FLSIZE_MASK;
	const uint32_t sram_size =
		(target_mem32_read32(target, XMC1000_PAU_RAM0SIZE) >> XMC1000_PAU_RAM0SIZE_SHIFT) & XMC1000_PAU_RAM0SIZE_MASK;
	if (sram_size)
		target_add_ram32(target, XMC1000_SRAM_BASE, sram_size * 1024U);
	if (flash_size > 1U)
		xmc1000_add_flash(target, (flash_size - 1U) * 4096U);
	return true;
}

/* Get DHCSR from a part that might not respond yet, or 0 if it doesn't */
static uint32_t xmc1000_dhcsr_read(target_s *const target)
{
	adiv5_debug_port_s *const dp = cortex_ap(target)->dp;
	volatile uint32_t dhcsr = 0U;
	TRY (EXCEPTION_ALL) {
		/* Get back in sync first, the part knows nothing of what went over the wires in the meantime */
		dp->error(dp, true);
		const uint32_t value = target_mem32_read32(target, CORTEXM_DHCSR);
		if (!target_check_error(target))
			dhcsr = value;
	}
	CATCH () {
	default:
		return 0U;
	}
	return dhcsr;
}

static void xmc1000_reset(target_s *const target)
{
	const uint32_t demcr = cortexm_demcr_read(target);
	cortexm_demcr_write(target, demcr & ~CORTEXM_DEMCR_VC_CORERESET);

	/* Have the core stop at the firmware's entry point, borrowing a breakpoint unit that might be in use already */
	const uint32_t breakpoint = target_mem32_read32(target, CORTEXM_FPB_COMP(0U));
	const uint32_t entry_point = target_mem32_read32(target, XMC1000_ENTRY_POINT) & ~1U;
	if (entry_point >= XMC1000_FLASH_BASE && entry_point < XMC1000_FLASH_END)
		target_mem32_write32(target, CORTEXM_FPB_COMP(0U),
			(entry_point & 0x1ffffffcU) | ((entry_point & 2U) ? 0x80000000U : 0x40000000U) | 1U);

	TRY (EXCEPTION_ALL) {
		target_mem32_write32(target, CORTEXM_AIRCR, CORTEXM_AIRCR_VECTKEY | CORTEXM_AIRCR_SYSRESETREQ);
	}
	CATCH () {
	default:
		/* The part may be gone before it has acknowledged this */
		break;
	}

	platform_timeout_s timeout;
	platform_timeout_set(&timeout, XMC1000_STARTUP_TIMEOUT_MS);
	uint32_t dhcsr = 0U;
	do {
		platform_delay(5U);
		dhcsr = xmc1000_dhcsr_read(target);
	} while (!(dhcsr & CORTEXM_DHCSR_S_HALT) && !platform_timeout_is_expired(&timeout));

	/* If it's not the firmware that is running, then stop at wherever we are */
	if (!(dhcsr & CORTEXM_DHCSR_S_HALT))
		target_halt_request(target);

	target_mem32_write32(target, CORTEXM_FPB_COMP(0U), breakpoint);
	cortexm_demcr_write(target, demcr);
	/* Forget about the reason for having stopped */
	target_mem32_write32(target, CORTEXM_DFSR, CORTEXM_DFSR_RESETALL);
}

static bool xmc1000_flash_prepare(target_flash_s *const flash)
{
	/* Clear the errors of whatever happened before, and then select what writing to the Flash does */
	target_mem32_write16(flash->t, XMC1000_NVM_PROG, XMC1000_NVM_PROG_RST_VERR | XMC1000_NVM_PROG_RST_ECC);
	target_mem32_write16(flash->t, XMC1000_NVM_PROG,
		flash->operation == FLASH_OPERATION_WRITE ? XMC1000_NVM_PROG_WRITE : XMC1000_NVM_PROG_ERASE);
	return !target_check_error(flash->t);
}

static bool xmc1000_flash_wait_complete(target_s *const target)
{
	platform_timeout_s timeout;
	platform_timeout_set(&timeout, XMC1000_FLASH_TIMEOUT_MS);
	uint16_t status = XMC1000_NVM_STATUS_BUSY;
	while (status & XMC1000_NVM_STATUS_BUSY) {
		status = target_mem32_read16(target, XMC1000_NVM_STATUS);
		if (target_check_error(target))
			return false;
		if ((status & XMC1000_NVM_STATUS_BUSY) && platform_timeout_is_expired(&timeout)) {
			DEBUG_ERROR("%s: timed out\n", __func__);
			return false;
		}
	}
	if (status & (XMC1000_NVM_STATUS_VERR | XMC1000_NVM_STATUS_WRPERR)) {
		DEBUG_ERROR("%s: failed with status %04x\n", __func__, status);
		return false;
	}
	return true;
}

static bool xmc1000_flash_erase(target_flash_s *const flash, const target_addr_t addr, const size_t len)
{
	(void)len;
	/* Any value will do, and any address in the page */
	target_mem32_write32(flash->t, addr, 0U);
	return xmc1000_flash_wait_complete(flash->t);
}

static bool xmc1000_flash_write(
	target_flash_s *const flash, const target_addr_t dest, const void *const src, const size_t len)
{
	for (size_t offset = 0U; offset < len; offset += XMC1000_FLASH_BLOCK_SIZE) {
		target_mem32_write(flash->t, dest + offset, (const uint8_t *)src + offset, XMC1000_FLASH_BLOCK_SIZE);
		if (!xmc1000_flash_wait_complete(flash->t))
			return false;
	}
	return true;
}

static bool xmc1000_flash_done(target_flash_s *const flash)
{
	target_mem32_write16(flash->t, XMC1000_NVM_PROG, XMC1000_NVM_PROG_IDLE);
	return !target_check_error(flash->t);
}
