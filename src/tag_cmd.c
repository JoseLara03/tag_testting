#include <errno.h>
#include <string.h>
#include <stdio.h>
#include "tag_cmd.h"
#include "ble_log.h"
#include "cal.h"
#include "tag_alert.h"
#include "uwb_net_runner.h"
#include "uwb_ss_initiator.h"
#include "batt.h"
#include "rx_stats.h"
#include "wdt.h"
#include "pos_cfg.h"
#include "blink_cfg.h"
#ifdef CONFIG_TAG_CAL_MODE
#include "cal_diag.h"
#include "cal_run.h"
#endif

/* Parse a decimal unsigned from *p, advancing it past the digits and any
 * following spaces. Returns false if there was no digit. Hand-rolled rather
 * than sscanf: the parse is trivial and sscanf drags in a second format engine
 * on a part where the printf side is already the expensive one. */
static bool parse_u32(const char **p, uint32_t *out)
{
	const char *s = *p;
	uint32_t    v = 0;
	bool        any = false;

	while (*s == ' ') {
		s++;
	}
	while (*s >= '0' && *s <= '9') {
		v = v * 10u + (uint32_t)(*s - '0');
		s++;
		any = true;
	}
	while (*s == ' ') {
		s++;
	}
	*p = s;
	*out = v;
	return any;
}

/* "pwr tier"                 -> the three rows, as they will actually be used
 *                               (i.e. after UWB_LISTEN_SKIP_CAP)
 * "pwr tier f|s|i <skip> <every>" -> set one row
 * "pwr tier def"             -> compiled defaults
 * Every reply is <= 19 chars + NUL, per the NUS payload limit. */
static void cmd_tier(const char *arg)
{
	static const char  row[3] = { 'I', 'S', 'F' };   /* uwb_tier_t order */
	struct uwb_tier_params p;
	char msg[20];

	if (strcmp(arg, "def") == 0) {
		uwb_net_reset_tier_params();
		ble_log_send("TIER def\n");
		return;
	}

	if (arg[0] == '\0') {
		for (int t = 0; t < UWB_TIER_COUNT; t++) {
			uwb_net_get_tier_params((uwb_tier_t)t, &p);
			snprintf(msg, sizeof(msg), "%c %u %u\n", row[t],
				 (unsigned)p.listen_skip, (unsigned)p.range_every);
			ble_log_send(msg);
		}
		return;
	}

	uwb_tier_t t;
	switch (arg[0]) {
	case 'f': t = UWB_TIER_FAST; break;
	case 's': t = UWB_TIER_SLOW; break;
	case 'i': t = UWB_TIER_IDLE; break;
	default:  ble_log_send("TIER ?\n"); return;
	}

	const char *rest = arg + 1;
	uint32_t skip = 0, every = 0;

	if (!parse_u32(&rest, &skip) || !parse_u32(&rest, &every)) {
		ble_log_send("TIER ?\n");
		return;
	}

	p.listen_skip = (uint16_t)(skip > 0xFFFFu ? 0xFFFFu : skip);
	p.range_every = (uint16_t)(every > 0xFFFFu ? 0xFFFFu : every);
	uwb_net_set_tier_params(t, &p);

	/* Echo what will actually be used, not what was typed -- the cap is the
	 * whole reason a set can silently differ from a get. */
	uwb_net_get_tier_params(t, &p);
	snprintf(msg, sizeof(msg), "%c %u %u\n", row[t],
		 (unsigned)p.listen_skip, (unsigned)p.range_every);
	ble_log_send(msg);
}

/* Multi-poll diagnostics (not persistent). Every reply line is <= 19 chars +
 * NUL for the NUS limit:
 *   "mp"            -> "MP<i> <ok>/<miss>" per index, then "SOL <n>" and
 *                      "us <min>/<mean>/<max>" (pos_solve() time)
 *   "mp ts"         -> (CONFIG_TAG_MPOLL_TRACE) raw timestamps of the last exchange (T poll TX; per
 *                      response S src+clk_off, R tag RX, A anchor poll RX,
 *                      B anchor resp TX; low 32 bits, hex)
 *   "mp tr"         -> (CONFIG_TAG_MPOLL_TRACE) per-step receive timing,
 *                      "<M|A><step> <n> <min>/<mean>/<max>" in us; M = RESP7
 *                      capture, A = ABCN receive; steps 1 timestamp, 2 data,
 *                      3 diagnostics (RESP7: clock offset), 4 re-armed
 *   "mp trrst"      -> clear that table
 *   "mp spi"        -> (CONFIG_TAG_MPOLL_TRACE) time of a 128 B SPI read and
 *                      SPIM1 FREQUENCY register
 *   "mp rst"        -> clear the statistics
 *   "mp gap <us>"   -> gap between responses (MPOLL_GAP_US_MIN..MAX)
 *   "mp base [uus]" -> delay of the first response after the poll (default 1000)
 *   "mp rxm [uus]"  -> RX-on lead before the first response preamble (default 250)
 *   "mp raw on|off" -> publish unsolved ranges (RAW POS7)
 * "mp" also prints E0/E1/E2: index-0 misses and what RX saw before the first
 * response (see cmd_mp). */
static uint32_t cap_u(uint32_t v, uint32_t max)
{
	return v > max ? max : v;
}

static bool cmd_mp(const char *buf)
{
	char msg[24];

	if (strcmp(buf, "mp") == 0) {
		static struct mpoll_stats s;   /* BT RX thread only; keeps the stack small */

		uwb_mpoll_stats_get(&s);
		for (unsigned i = 0; i < MPOLL_MAX; i++) {
			snprintf(msg, sizeof(msg), "MP%u %u/%u\n", i,
				 (unsigned)cap_u(s.ok[i], 999999u),
				 (unsigned)cap_u(s.miss[i], 999999u));
			ble_log_send(msg);
		}
		/* Index-0 misses and what RX saw before the first response:
		 * E0 m<misses> n<nothing heard>; E1 p<PHR err> f<FCS/RS err>;
		 * E2 s<SFD timeout> o<other err/timeout> g<good foreign frame>
		 * (a miss with several kinds counts in each). */
		snprintf(msg, sizeof(msg), "E0 m%u n%u\n",
			 (unsigned)cap_u(s.e0_miss, 99999u), (unsigned)cap_u(s.e0_none, 99999u));
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "E1 p%u f%u\n",
			 (unsigned)cap_u(s.e0_phe, 99999u), (unsigned)cap_u(s.e0_fce, 99999u));
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "E2 s%u o%u g%u\n", (unsigned)cap_u(s.e0_sto, 999u),
			 (unsigned)cap_u(s.e0_oth, 999u), (unsigned)cap_u(s.e0_fgn, 999u));
		ble_log_send(msg);
		if (s.solve_n == 0) {
			ble_log_send("SOL 0\n");
		} else {
			/* Two lines: "SOL <n> <min>/<mean>/<max>" would not fit 20 B. */
			snprintf(msg, sizeof(msg), "SOL %u\n",
				 (unsigned)cap_u(s.solve_n, 999999u));
			ble_log_send(msg);
			snprintf(msg, sizeof(msg), "us %u/%u/%u\n",
				 (unsigned)cap_u(s.solve_min_us, 9999u),
				 (unsigned)cap_u((uint32_t)(s.solve_sum_us / s.solve_n), 9999u),
				 (unsigned)cap_u(s.solve_max_us, 9999u));
			ble_log_send(msg);
		}
		return true;
	}
#ifdef CONFIG_TAG_MPOLL_TRACE
	if (strcmp(buf, "mp ts") == 0) {
		static struct uwb_mpoll_trace t;   /* BT RX thread only */

		uwb_mpoll_trace_get(&t);
		snprintf(msg, sizeof(msg), "T %08x n%u\n", (unsigned)t.poll_tx, (unsigned)t.n);
		ble_log_send(msg);
		for (unsigned i = 0; i < t.n && i < MPOLL_MAX; i++) {
			snprintf(msg, sizeof(msg), "S%u %04x %d\n", i, (unsigned)t.e[i].src,
				 (int)t.e[i].clk_off);
			ble_log_send(msg);
			snprintf(msg, sizeof(msg), "R%u %08x\n", i, (unsigned)t.e[i].rx);
			ble_log_send(msg);
			snprintf(msg, sizeof(msg), "A%u %08x\n", i, (unsigned)t.e[i].poll_rx);
			ble_log_send(msg);
			snprintf(msg, sizeof(msg), "B%u %08x\n", i, (unsigned)t.e[i].resp_tx);
			ble_log_send(msg);
		}
		return true;
	}
	if (strcmp(buf, "mp tr") == 0) {
		static struct mpoll_trace tr;   /* BT RX thread only */
		bool any = false;

		uwb_trace_get(&tr);
		for (unsigned i = 0; i < MPT_N_TAGS; i++) {
			if (mpoll_trace_fmt(&tr, (uint8_t)i, msg, sizeof(msg))) {
				strncat(msg, "\n", sizeof(msg) - strlen(msg) - 1u);
				ble_log_send(msg);
				any = true;
			}
		}
		if (!any) {
			ble_log_send("TR none\n");
		}
		return true;
	}
	if (strcmp(buf, "mp trrst") == 0) {
		uwb_trace_reset();
		ble_log_send("TR rst\n");
		return true;
	}
	if (strcmp(buf, "mp spi") == 0) {
		uint32_t us = 0, us4 = 0, freq = 0;
		int ret = uwb_trace_spi_probe(&us, &us4, &freq);

		snprintf(msg, sizeof(msg), "SPI128 %u us r%d\n", (unsigned)cap_u(us, 99999u), ret);
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "SPI4 %u us\n", (unsigned)cap_u(us4, 99999u));
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "FREQ %08x\n", (unsigned)freq);
		ble_log_send(msg);
		return true;
	}
#endif
	if (strcmp(buf, "mp rst") == 0) {
		uwb_mpoll_stats_reset();
		ble_log_send("MP rst\n");
		return true;
	}
	if (strncmp(buf, "mp gap ", 7) == 0) {
		const char *p = buf + 7;
		uint32_t v;

		int r = (!parse_u32(&p, &v) || *p != '\0' || v > 0xFFFFu) ? -EINVAL :
			uwb_mpoll_gap_set((uint16_t)v);

		if (r == -E2BIG) {
			ble_log_send("MP >5000 uus\n");   /* base + 3 steps past the anchors' max */
			return true;
		}
		if (r != 0) {
			snprintf(msg, sizeof(msg), "MP gap %u-%u\n",
				 (unsigned)MPOLL_GAP_US_MIN, (unsigned)MPOLL_GAP_US_MAX);
			ble_log_send(msg);
			return true;
		}
		snprintf(msg, sizeof(msg), "MP gap %u\n", (unsigned)v);
		ble_log_send(msg);
		return true;
	}
	if (strncmp(buf, "mp base", 7) == 0 || strncmp(buf, "mp rxm", 6) == 0) {
		bool is_base = buf[3] == 'b';
		const char *p = buf + (is_base ? 7 : 6);
		uint32_t v;

		if (*p == '\0') {
			snprintf(msg, sizeof(msg), "MP %s %u\n", is_base ? "base" : "rxm",
				 (unsigned)(is_base ? uwb_mpoll_base_get() : uwb_mpoll_rxm_get()));
			ble_log_send(msg);
			return true;
		}
		if (*p != ' ') {
			return false;
		}
		p++;
		int r = (!parse_u32(&p, &v) || *p != '\0' || v > 0xFFFFu) ? -EINVAL :
			(is_base ? uwb_mpoll_base_set((uint16_t)v) : uwb_mpoll_rxm_set((uint16_t)v));

		if (r == -E2BIG) {
			ble_log_send("MP >5000 uus\n");
			return true;
		}
		if (r != 0) {
			if (is_base) {
				snprintf(msg, sizeof(msg), "MP base %u-%u\n",
					 (unsigned)MPOLL_BASE_UUS_MIN, (unsigned)MPOLL_BASE_UUS_MAX);
			} else {
				snprintf(msg, sizeof(msg), "MP rxm 0-%u\n", (unsigned)MPOLL_RXM_UUS_MAX);
			}
			ble_log_send(msg);
			return true;
		}
		snprintf(msg, sizeof(msg), "MP %s %u\n", is_base ? "base" : "rxm", (unsigned)v);
		ble_log_send(msg);
		return true;
	}
	if (strcmp(buf, "mp raw on") == 0 || strcmp(buf, "mp raw off") == 0) {
		uwb_mpoll_raw_set(strcmp(buf, "mp raw on") == 0);
		ble_log_send(uwb_mpoll_raw_get() ? "MP raw on\n" : "MP raw off\n");
		return true;
	}
	return false;
}

/* Superframe-sync / passive-discovery diagnostics. Every line <= 19 chars +
 * NUL for the NUS limit:
 *   "ab"     -> "SY <addr hex> h<hop>" (source; "SY none"), "OF <offset us>",
 *               "AB <in table> <heard last round>", "RX <ABCN received>"
 *   "ab rst" -> clear the RX counter */
static bool cmd_ab(const char *buf)
{
	char msg[24];

	if (strcmp(buf, "ab rst") == 0) {
		uwb_net_runner_ab_reset();
		ble_log_send("AB rst\n");
		return true;
	}
	if (strcmp(buf, "ab") != 0) {
		return false;
	}

	struct uwb_ab_stats s;

	uwb_net_runner_ab_get(&s);
	if (s.src_valid) {
		snprintf(msg, sizeof(msg), "SY %04X h%u\n", (unsigned)s.src_addr,
			 (unsigned)(s.src_hop > 9u ? 9u : s.src_hop));
	} else {
		snprintf(msg, sizeof(msg), "SY none\n");
	}
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "OF %u\n", (unsigned)cap_u(s.offset_us, 999999u));
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "AB %u %u\n", (unsigned)s.tab_n, (unsigned)s.heard);
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "RX %u\n", (unsigned)cap_u(s.rx_total, 999999u));
	ble_log_send(msg);
	return true;
}

/* `dl` -- relay downlink of a TWR cell (plan 4). Each line <= 20 B:
 *   GW <grants> rx <listens>   relayed GRANTs fed (JOIN answers + refreshes) /
 *                              DL-listen superframes
 *   CF <configs> bd <bad>      relayed CONFIGs applied / bad blocks or CONFIGs
 *   PN <slot|-> <wait>         pinned CFP slot, superframes left in the DL wait
 *   KM <miss> PD <drops>       silent KEEPALIVE windows in a row / pins dropped
 *   CL <late>                  CAP frames skipped (mini-slot instant passed)
 * `dl rst` zeroes the counters. */
static bool cmd_dl(const char *buf)
{
	char msg[24];

	if (strcmp(buf, "dl rst") == 0) {
		uwb_net_runner_rdl_reset();
		ble_log_send("DL rst\n");
		return true;
	}
	if (strcmp(buf, "dl") != 0) {
		return false;
	}

	struct uwb_rdl_stats s;

	uwb_net_runner_rdl_get(&s);
	snprintf(msg, sizeof(msg), "GW %u rx %u\n", (unsigned)cap_u(s.grants, 9999u),
		 (unsigned)cap_u(s.listens, 99999u));
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "CF %u bd %u\n", (unsigned)cap_u(s.configs, 9999u),
		 (unsigned)cap_u(s.bad, 9999u));
	ble_log_send(msg);
	if (s.pin_slot != 0xFFu) {
		snprintf(msg, sizeof(msg), "PN %u %u\n", (unsigned)s.pin_slot,
			 (unsigned)cap_u(s.wait_sf, 999u));
	} else {
		snprintf(msg, sizeof(msg), "PN - %u\n", (unsigned)cap_u(s.wait_sf, 999u));
	}
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "KM %u PD %u\n", (unsigned)s.ka_miss,
		 (unsigned)cap_u(s.pin_drop, 9999u));
	ble_log_send(msg);
	snprintf(msg, sizeof(msg), "CL %u\n", (unsigned)cap_u(s.cap_late, 99999u));
	ble_log_send(msg);
	return true;
}

static void tag_cmd_on_rx(const uint8_t *data, uint16_t len)
{
	char buf[24];
	uint16_t n = (len < sizeof(buf) - 1) ? len : (uint16_t)(sizeof(buf) - 1);

	memcpy(buf, data, n);
	buf[n] = '\0';
	while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == '\n')) {
		buf[--n] = '\0';
	}

	if (strcmp(buf, "rst") == 0) {
		/* Why the last boot happened.
		 *
		 * CONFIG_RESET_ON_FATAL_ERROR is NOT set in this build, so a
		 * fatal error does not reboot: arch_system_halt() kills
		 * interrupts and spins, BLE dies at once, the wdt feeder stops,
		 * and the hardware watchdog resets ~10 s later. So on this
		 * firmware a crash reports "dog", not "sreq" -- and a crash is
		 * visible externally as a disconnect followed by the tag
		 * re-advertising about ten seconds afterwards.
		 *
		 * "pwr" means the SoC never reset at all, so a BLE drop was the
		 * link alone. "sreq" would mean a deliberate reboot; nothing in
		 * this firmware calls sys_reboot(). */
		uint32_t r = tag_reset_reason();
		const char *why = (r & (1u << 1)) ? "dog"
				: (r & (1u << 2)) ? "sreq"
				: (r & (1u << 3)) ? "lock"
				: (r & (1u << 0)) ? "pin"
						  : "pwr";
		char msg[20];

		snprintf(msg, sizeof(msg), "RST %s %08x\n", why, (unsigned)r);
		ble_log_send(msg);
		return;
	}

	if (strcmp(buf, "fault") == 0 || strcmp(buf, "fault clear") == 0) {
		/* What killed the previous boot. Survives the watchdog reset in
		 * __noinit RAM. reason: 0 CPU_EXCEPTION, 1 SPURIOUS_IRQ,
		 * 2 STACK_CHK_FAIL, 3 KERNEL_OOPS, 4 KERNEL_PANIC.
		 * Look the pc up in build/tag_testting/zephyr/zephyr.elf with
		 * arm-zephyr-eabi-addr2line to get the exact line. */
		uint32_t    reason = 0, pc = 0, lr = 0, bfar = 0;
		const char *thread = "";
		char        msg[20];

		if (strcmp(buf, "fault clear") == 0) {
			tag_fault_clear();
			ble_log_send("FLT cleared\n");
			return;
		}
		if (!tag_fault_get(&reason, &pc, &lr, &bfar, &thread)) {
			ble_log_send("FLT none\n");
			return;
		}
		snprintf(msg, sizeof(msg), "FLT r%u %s\n",
			 (unsigned)reason, thread);
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "FLT pc %08x\n", (unsigned)pc);
		ble_log_send(msg);
		/* On an assert panic the pc is assert_post_action(); lr names the
		 * actual assert site. */
		snprintf(msg, sizeof(msg), "FLT lr %08x\n", (unsigned)lr);
		ble_log_send(msg);
		/* The address the bad access targeted -- see tag_fault_get(). */
		snprintf(msg, sizeof(msg), "FLT bf %08x\n", (unsigned)bfar);
		ble_log_send(msg);
		return;
	}

	if (strcmp(buf, "stack") == 0) {
		/* Free-bytes high-water mark for the two deep threads. Run this
		 * right after a `cal` run: if the SS-TWR figure is near zero,
		 * the calibration path is overflowing and the "disconnect at
		 * the end of cal" is a stack fault, not a BLE problem. */
		char msg[20];

		snprintf(msg, sizeof(msg), "STK ss %u\n",
			 (unsigned)uwb_ss_stack_unused());
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "STK run %u\n",
			 (unsigned)uwb_net_runner_stack_unused());
		ble_log_send(msg);
		snprintf(msg, sizeof(msg), "STK ble %u\n",
			 (unsigned)uwb_ss_ble_stack_unused());
		ble_log_send(msg);
		return;
	}

	if (strcmp(buf, "help on") == 0) {
		tag_alert_raise();
		char msg[20];

		snprintf(msg, sizeof(msg), "HELP on e%u\n", tag_alert_epoch());
		ble_log_send(msg);
		return;
	}

	if (strcmp(buf, "help off") == 0) {
		tag_alert_cancel();
		ble_log_send("HELP cancel\n");
		return;
	}

	/* "help" / "help status": "HELP on|off e<epoch>" plus " boot" when the HELP
	 * in force was resumed from NVS at power-up (nobody pressed it in this
	 * boot) -- 17 chars at most. */
	if (strcmp(buf, "help") == 0 || strcmp(buf, "help status") == 0) {
		char msg[20];

		snprintf(msg, sizeof(msg), "HELP %s e%u%s\n",
			 tag_alert_active() ? "on" : "off", tag_alert_epoch(),
			 tag_alert_resumed() ? " boot" : "");
		ble_log_send(msg);
		return;
	}

	/* Positioning geometry: `pos z [<anchor_cm> <tag_cm>]`. The dz these set
	 * feeds the 3D range model -- without it a slant range from a ceiling
	 * anchor goes into a planar equation. See
	 * spec/2026-08-22-position-filtering-design.md. */
	if (strncmp(buf, "pos", 3) == 0 && (buf[3] == '\0' || buf[3] == ' ')) {
		if (!pos_cfg_on_cmd(buf)) {
			ble_log_send("POS ?\n");
		}
		return;
	}

	/* TDoA transmit mode: `blink [on|off]`. Chooses what the tag emits in
	 * the ranging cadence slot -- the TWR sweep (default) or a 0xF0 BLINK
	 * for the gateway to solve. Persisted; takes effect on the next slot. */
	if (strncmp(buf, "blink", 5) == 0 && (buf[5] == '\0' || buf[5] == ' ')) {
		if (!blink_cfg_on_cmd(buf)) {
			ble_log_send("BLINK ?\n");
		}
		return;
	}

	if (strncmp(buf, "ab", 2) == 0 && (buf[2] == '\0' || buf[2] == ' ')) {
		if (!cmd_ab(buf)) {
			ble_log_send("AB ?\n");
		}
		return;
	}

	if (strncmp(buf, "dl", 2) == 0 && (buf[2] == '\0' || buf[2] == ' ')) {
		if (!cmd_dl(buf)) {
			ble_log_send("DL ?\n");
		}
		return;
	}

	if (strncmp(buf, "mp", 2) == 0 && (buf[2] == '\0' || buf[2] == ' ')) {
		if (!cmd_mp(buf)) {
			ble_log_send("MP ?\n");
		}
		return;
	}

	if (strncmp(buf, "pwr", 3) == 0) {
		if (strcmp(buf, "pwr sleep on") == 0) {
			uwb_radio_set_sleep_enabled(true);
			/* Advertising follows the sleep flag: re-arm the bounded
			 * window now that continuous advertising is no longer
			 * justified, instead of waiting for the next press. */
			ble_log_adv_window();
			ble_log_send("PWR sleep on\n");
		} else if (strcmp(buf, "pwr sleep off") == 0) {
			uwb_radio_set_sleep_enabled(false);
			ble_log_adv_window();   /* now continuous; cancels the stop timer */
			ble_log_send("PWR sleep off\n");
		} else if (strcmp(buf, "pwr fast on") == 0 || strcmp(buf, "pwr fast off") == 0) {
			uwb_net_runner_force_fast(strcmp(buf, "pwr fast on") == 0);
			ble_log_send(uwb_net_runner_force_fast_get() ? "PWR fast on\n"
								     : "PWR fast off\n");
		} else if (strcmp(buf, "pwr fast") == 0) {
			ble_log_send(uwb_net_runner_force_fast_get() ? "PWR fast on\n"
								     : "PWR fast off\n");
		} else if (strcmp(buf, "pwr adv on") == 0) {
			ble_log_adv_force(true);
			ble_log_send("PWR adv on\n");
		} else if (strcmp(buf, "pwr adv off") == 0) {
			ble_log_adv_force(false);
			ble_log_send("PWR adv off\n");
		} else if (strcmp(buf, "pwr adv") == 0) {
			ble_log_send(ble_log_adv_forced() ? "PWR adv on\n"
							  : "PWR adv off\n");
		} else if (strcmp(buf, "pwr idle") == 0) {
			int me = 0, mn = 0, mx = 0;
			uint32_t cnt = 0;
			if (batt_get_idle_window(&me, &mn, &mx, &cnt)) {
				char msg[24];
				snprintf(msg, sizeof(msg), "Idle:%d %d/%d n%u\n",
					 me, mn, mx, cnt);
				ble_log_send(msg);
			} else {
				ble_log_send("Idle none\n");
			}
		} else if (strcmp(buf, "pwr rx") == 0) {
			int on_mean = 0, on_max = 0, off_min = 0, off_max = 0;
			uint32_t cnt = 0, miss = 0;
			if (rx_stats_get(&on_mean, &on_max, &off_min, &off_max,
					 &cnt, &miss)) {
				char msg[24];
				uint32_t cnt_d = cnt > 99999u ? 99999u : cnt;
				uint32_t miss_d = miss > 9999u ? 9999u : miss;
				snprintf(msg, sizeof(msg), "RXon %d/%dms\n",
					 on_mean, on_max);
				ble_log_send(msg);
				snprintf(msg, sizeof(msg), "RXoffmin %dus\n", off_min);
				ble_log_send(msg);
				snprintf(msg, sizeof(msg), "RXoffmax %dus\n", off_max);
				ble_log_send(msg);
				snprintf(msg, sizeof(msg), "RXn %u m%u\n", cnt_d, miss_d);
				ble_log_send(msg);
			} else {
				ble_log_send("RX none\n");
			}
		} else if (strcmp(buf, "pwr rxrst") == 0) {
			rx_stats_reset();
			ble_log_send("RX reset\n");
		} else if (strncmp(buf, "pwr tier", 8) == 0 &&
			   (buf[8] == '\0' || buf[8] == ' ')) {
			const char *arg = buf + 8;

			while (*arg == ' ') {
				arg++;
			}
			cmd_tier(arg);
		} else if (strcmp(buf, "pwr dl") == 0) {
			uint32_t rx = 0, skip = 0, bad = 0;
			char msg[32];

			uwb_net_runner_dl_get(&rx, &skip, &bad);
			snprintf(msg, sizeof(msg), "DL rx %u sk %u bd %u\n",
				 (unsigned)(rx > 9999u ? 9999u : rx),
				 (unsigned)(skip > 9999u ? 9999u : skip),
				 (unsigned)(bad > 9999u ? 9999u : bad));
			ble_log_send(msg);
		} else if (strcmp(buf, "pwr sched") == 0) {
			uint32_t pq = 0, win = 0, skip = 0, miss = 0, ok = 0, mc = 0;

			if (uwb_net_runner_sched_get(&pq, &win, &skip, &miss,
						     &ok, &mc)) {
				char msg[20];
				/* Q16.16 -> "<ms>.<hundredths>" without float:
				 * the fractional part scaled by 100 and shifted
				 * back down. */
				unsigned p_i = (unsigned)(pq >> 16);
				unsigned p_f = (unsigned)(((pq & 0xFFFFu) * 100u) >> 16);

				snprintf(msg, sizeof(msg), "P %u.%02u W %u\n",
					 p_i, p_f, (unsigned)win);
				ble_log_send(msg);
				snprintf(msg, sizeof(msg), "K %u M %u\n",
					 (unsigned)skip, (unsigned)miss);
				ble_log_send(msg);
				snprintf(msg, sizeof(msg), "OK %u MS %u\n",
					 (unsigned)(ok > 99999u ? 99999u : ok),
					 (unsigned)(mc > 9999u ? 9999u : mc));
				ble_log_send(msg);
			} else {
				ble_log_send("SCH none\n");
			}
		} else if (strcmp(buf, "pwr schedrst") == 0) {
			uwb_net_runner_sched_reset_stats();
			ble_log_send("SCH reset\n");
		} else if (strcmp(buf, "pwr scan") == 0) {
			uint8_t  rung = 0;
			uint32_t next_ms = 0;
			char     msg[20];

			uwb_net_runner_scan_get(&rung, &next_ms);
			snprintf(msg, sizeof(msg), "R %u T %u\n",
				 (unsigned)rung, (unsigned)(next_ms / 1000u));
			ble_log_send(msg);
		} else {
			ble_log_send(uwb_radio_sleep_enabled() ? "PWR sleep on\n"
							       : "PWR sleep off\n");
		}
		return;
	}

#ifdef CONFIG_TAG_CAL_MODE
	if (strncmp(buf, "cal listen", 10) == 0 || strncmp(buf, "cal probe", 9) == 0) {
		cal_diag_on_rx(data, len);
		return;
	}
	if (strncmp(buf, "cal ", 4) == 0 && strcmp(buf, "cal status") != 0) {
		cal_run_on_rx(data, len);
		return;
	}
#endif
	/* Not a power command: forward the raw write to the cal parser. */
	cal_on_rx(data, len);
}

void tag_cmd_init(void)
{
	ble_log_set_rx_handler(tag_cmd_on_rx);
}
