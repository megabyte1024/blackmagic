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
 * This file implements resetting the Infineon XMC1000 series (Cortex-M0). There is no support for their Flash.
 *
 * A reset takes the SWD pins away, and it's the startup software in the boot ROM which brings them back. Catching the
 * reset vector stops the core ahead of that, and nothing but a power cycle gets the part to respond again. So let the
 * startup software run, and stop at the first instruction of the firmware instead.
 */

#include "general.h"
#include "exception.h"
#include "target.h"
#include "target_internal.h"
#include "cortexm.h"
#include "adiv5.h"

/* The part number in the ROM table, which is the same for all of the series */
#define ID_XMC1000 0x1edU

/* Flash for the firmware, which starts with the initial stack pointer and the entry point. The largest has 200KiB. */
#define XMC1000_FLASH_BASE  0x10001000U
#define XMC1000_FLASH_END   0x10033000U
#define XMC1000_ENTRY_POINT (XMC1000_FLASH_BASE + 4U)

/* Getting to the firmware takes about 20ms, but it might also be that there is none */
#define XMC1000_STARTUP_TIMEOUT_MS 500U

static void xmc1000_reset(target_s *target);

bool xmc1000_probe(target_s *const target)
{
	if (target->part_id != ID_XMC1000)
		return false;

	target->driver = "XMC1000";
	target->reset = xmc1000_reset;
	/* Do not catch the reset vector when it's the firmware that resets the part, either */
	cortexm_demcr_write(target, cortexm_demcr_read(target) & ~CORTEXM_DEMCR_VC_CORERESET);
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
