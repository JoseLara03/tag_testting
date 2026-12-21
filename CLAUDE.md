# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

Zephyr RTOS firmware (nRF Connect SDK v3.2.4) for a custom IoT tracking tag based on the Nordic nRF52833 SoC (Arm Cortex-M4, 128 KB RAM, 512 KB Flash). The tag integrates Ultra-Wideband (DW3000 via SPI1), BLE NUS, NFC Tag Type 4 (T4T), a WS2812 RGB LED, a button, a LIS2HH12 accelerometer (I2C0) and an nPM1304 PMIC/charger (I2C0).

Board definition: `boards/Innovaforce/nRF52833_tag/`  
Application entry point: `src/main.c`

## Branches (cleaned up 2026-11-09)

Only two branches exist, local and on `origin`. They pair with the same-named
branches of `ANCLA_ESP32S3` (anchors and gateway); **a tag and its anchors must
be on the same branch pair**, because the PHY and the protocol version are on
the wire.

- **`tdoa`** — the default branch. TDoA: the tag emits the `0xF0` BLINK and the
  gateway solves (everything in the section below), `UWB_NET_PROTO_VER` 5, plus
  the network PHY at **PLEN_256/PAC16** (`bccf699`). Formerly
  `feat/rtls-scale-tdoa`. Pairs with ANCLA `tdoa`.
- **`twr`** — the TWR line: the tag ranges the anchors and solves its own fix.
  Cut from `9bb2853` (2026-08-26), the last commit of the protocol-v3 tag side
  (slot-map absence means "not my turn", tier-derived `listen_skip`, ALERT on
  `0xEE`) before any BLINK code, plus the same PLEN_256/PAC16 PHY (`17082b7`).
  Pairs with ANCLA `twr` (cut from its `d027e4c`). **Not built and not run on
  hardware** — the user builds and flashes, so no build was attempted when this
  branch was made.

Both PHY commits set the SFD timeout to `256 + 1 + 8 - 16 = 249`, matching the
anchors' `uwb_phy.h`. The uncommitted working-tree edit this replaced read
`257 + 1 + 8 - 16 = 250`, which disagrees with its own formula comment; if 250
was deliberate, revert it on both branches. Any antenna-delay calibration done
at PLEN_1024 is invalid at this PHY.

Archived as tags on `origin` (recover with `git switch -c <name> <tag>`):
`archive/master-2026-08-24-twr-ekf` (the former `master`: 3D range model,
Gauss-Newton and EKF, from `1-smooth-movement`, before protocol v3),
`archive/scaling-v3-2026-09-10` (the unmerged "network-scaling-v3" line, which
also contains `codex/phy-256-6m8` and `docs/network-scaling-v3`) and
`archive/stash-future-config-2026-09` (the `Future_config` stash, 2026-09; recover
with `git stash apply <tag>`). The other feature branches were already contained
in `tdoa` and were deleted. Older mentions of `master` or
`feat/rtls-scale-tdoa` below mean history that now lives in `tdoa`.

## 2026-12-21: plan 5 (cadences, reservations), tag side -- host-tested, built, NOT run on hardware

Branch `feat/twr-plan5`. Plan and bench live in the ANCLA repo (`docs/superpowers/plans/2026-12-21-twr-multihop-plan5-cadences.md`,
`docs/twr-cadence-bench.md`).
- **`src/resv_due.{c,h}`** is a byte-identical copy of ANCLA's (the gateway plans, the tag follows; checked by `tools/test_twr_plans1_3.sh`).
  A tag with a reservation (`ctx.pinned`: relay GRANT, DL GRANT through the GDL, or a CONFIG that carries one) transmits when
  `resv_due(reservation, fc, ratio, moving)`: MOVING (tier FAST) every occurrence, STATIC one in `resv_ratio(dl.moving_p100, dl.static_p100)`.
  `uwb_net_effective_skip()` for such a tag = `min(UWB_LISTEN_SKIP_CAP, resv_next_due)`; **`UWB_TWR_STATIC_SKIP_CAP` (hardening T6) now applies
  only to a tag without a reservation.**
- **Direct seats seek their reservation:** after the legacy GRANT in a TWR cell `resv_seek` opens a 5-superframe DL window (and again after each
  KEEPALIVE) until a DL GRANT / CONFIG with a valid reservation arrives (`adopt_resv()` -> `pinned`); meanwhile the tag follows the beacon slot map,
  which the gateway fills from the reservation (fallback, moving cadence only).
- **10 Hz:** `uwb_net_second_slot()` (pinned, MOVING, period 1, `slot_b` valid and != `slot_a`); the runner sweeps once per slot (`for pass`).
- **Lease:** `lease_len` = the granted lease (the gateway sizes it >= 3 x static period); renewal at half of it. **Periods:** `uwb_dl` gained
  `moving_p100/static_p100` (`uwb_dl_set_p100`, applied after `uwb_dl_apply` for a relayed CONFIG); `dl_rx_config_set` clamps the superframe view to
  25 (was `-ERANGE`), the KEEPALIVE keeps reporting the clamped pair.
- **Verified:** host suites uwb_net, uwb_dl, dl_rx, resv_due pass (`-std=c99 -Wall -Wextra -Werror`); tag build: see the ANCLA CLAUDE.md section. Not flashed.
- **Open (bench):** the CONFIG with the exact periods is repeated but not acknowledged (the KEEPALIVE reports the clamped pair); a lost one leaves the
  tag on defaults 2/50 (more transmissions, never fewer); `dl` does not print the reservation yet; the 1500-superframe skip is untested.

## 2026-12-18: TWR hardening (step 3.5) -- host-tested, NOT run on hardware

**Branch `feat/twr-product`** (both repos). Plan `docs/superpowers/plans/2026-12-18-twr-hardening.md`; **the exit gate is
`docs/twr-hardening-bench.md` (H1..H10, all `NO EJECUTADO`)**. No protocol or PHY change (`twr_frame` and `uwb_frame_802_15_4z`
byte-identical in both repos, `cmp` checked). Nothing was flashed; **the tag was not built** (no NCS here), so the first tag build
is H8. Evidence being fixed: `docs/twr-bench-plans1-3.md` "Resultados de banco, 2026-12-18".

| task | what | commit |
|---|---|---|
| T1 | `CONFIG_TAG_MPOLL_TRACE` (default n, `rtt.conf` y), `TRACE_T`, NUS `mp tr` / `mp trrst` / `mp spi`; pure `mpoll_trace_core` | tag `d2b31a1` |
| T2 | `uwb_read_level_min` (2 register reads) + pure `mpoll_level_from_cia` (host test against the copied full-diag formula, 0 error); RX re-armed before the level read | tag `45dfdfd` |
| T3 | **DEFERRED** (SPIM3 for the DW3000, DTS/LED change): only if H1 shows RX->re-arm > 400 us after T2 | not done |
| T4 | **gap 800 -> 300 DEFERRED**: default stays 800 until H1/H2 allow it | not done |
| T4b | gateway `abcn_mon_note_gap`, per-slot RX re-arm gap in `abcn show`, measured from the thread wake (not from the frame end); `gap_bad` shown | ANCLA `0446dee`, `e9c233b` |
| T5 | `ANCHOR_TAB_EVICT_ROUNDS = 2 * ANCHOR_TAB_ABCN_PHASES` (8 rounds); edge test pins planner phases `<= ABCN_PHASES - 1` | tag `2498a54`, ANCLA `ec2d0a7` |
| T6 | STATIC `listen_skip` capped in a TWR cell | tag `b0932b0`, `ffb0d17` |
| T7 | HELP boot record hardened, `help status` | tag `30735d9` |
| T8 | traces/`mp ts`/read-error counters behind the Kconfig, dead ISR capture deleted | tag `6927982` |
| T9 | `twr_cal.py` / `twrcal.py` / `docs/twr-antenna-calibration.md` | ANCLA `c2c4884` |
| T10 | `survey.py measure` reports requested/skipped/ok/gaps/failed | ANCLA `fcb9b7f`, `e9c233b` |

**Verified (MinGW gcc 6.3, 2026-12-18):** all tag host suites build and pass with `-std=c99 -Wall -Wextra -Werror` except
`uwb_radio_owner` (no `pthread.h`), including `mpoll_trace` and `anchor_tab`; note `tests/tag_alert` now also links `src/cal_math.c`
(the boot record's CRC). ANCLA `abcn_mon`, `abcn_sched`, `twr_gw` pass; edge suite **614 tests OK**; gateway production build exit 0,
no `src/` warning, `dram0_0_seg` 79.28 % of 399108 B (T4b measurement); `cal` build exit 0 at T4b.

**Decisions and deviations:**
- **T6: cap 5, not 10, plus a realign rule.** The plan's 10 does not divide the 25-superframe period at which the gateway names a
  still tag, so the tag's listen phase drifts against its naming slot and can meet it only every 50 superframes; 5 divides 25. While
  the naming is overdue the cap is skipped (skip 1) to realign. `test_twr_static_skip_meets_every_naming_phase` pins it. The cell mode
  comes from the tag's own persisted `blink_mode` (`blink on|off`), **not** from the beacon as the plan said (a beacon read has
  nothing reliable before the first beacon). BLINK cells are untouched. This is a stopgap; plan 5 defines real cadences.
- **T7 (from code only, no hardware):** H1 (a real HELP resumed from NVS) is by design and documented; H2 (corrupt record) hardened
  (pure `rec_decode` keeps the epoch, never resumes on a bad CRC); H3 (phantom button press) could not be proven from code.
  `help status` prints `HELP on|off e<epoch>` plus ` boot` when the HELP was resumed at power-up.
- **T9 identifiability:** from POS7 raw only `b_anchor + b_tag` per anchor is observable; the split is pinned with `tag_bias_mm`
  (default 0, the whole bias goes to the anchors). `ant_tx` is corrected, `ant_rx` kept (the sum is what SS-TWR sees); the tool needs
  the CURRENT `ant_tx/ant_rx` in `tape.json`. No tag-side persistence of its own bias. Nothing is written without `--apply`.
- **T10 root cause (code):** H3 of the plan proven, `measure` skipped already-held pairs and reported them as 0; H1 (TWR-cell guard
  collision) and H2 (unpositioned anchors) are **unproven**. Review fixes: a pair stored with `n == 0` is asked again, and
  `--remeasure` drops held ranges only after jobs reported back.
- **T4b:** the gap is measured from when the gateway thread wakes, not from the frame end, so it understates the true re-arm time;
  the slot-1/slot-3 anchor swap (H4) tells gateway from anchor/propagation.
- **Decision rule for the rest:** RX->re-arm > 400 us after T2 => T3 mandatory; T4's gap 300 only after that passes.

**What this does NOT establish:** every number in the bench list. No turnaround time, no ABCN adjacency, no gap-300 result, no
30-minute still-tag run, no calibration result.

## 2026-12-18 (night): hardening bench run -- H1-H8 pass on hardware (H4 earlier); H9, H10 open

Bench list `ANCLA_ESP32S3/docs/twr-hardening-bench.md`, section "Resultados de banco, 2026-12-18 (noche)". Built here
(NCS v3.2.4 exists at `C:\ncs`, toolchain `936afb6332`; the board needs `-b nRF52833_tag/nrf52833
-DBOARD_ROOT=<repo>` when west is run outside the NCS shell), flashed over J-Link, driven over RTT.
- **RTT command input (rtt.conf image only):** `src/rtt_cmd.c` reads RTT down-buffer 0 line by line and feeds the NUS
  handler (`ble_log_inject()`); every NUS reply is mirrored to the RTT log as `<inf> nus: NUS ...`. No BLE, no button
  press needed on the bench. `rtt.conf` also sets `CONFIG_LOG_BUFFER_SIZE=16384` (1 KB dropped the replies under the
  per-poll traces) and `CONFIG_SEGGER_RTT_BUFFER_SIZE_DOWN=64`. Production is unchanged.
- **H1:** polled SPIM1 (`8ee2f8b`) took SPI4 77 -> 18 us; RX -> re-arm is ~142 us (RESP7) and ~261 us (ABCN discovery),
  both under the 400 us gate. T3 (SPIM3) is not needed.
- **T4 applied:** `MPOLL_GAP_US_DEFAULT` 800 -> **300**, `MPOLL_BASE_UUS` 1000 -> **1600** (`src/mpoll_core.h`). Index 0
  was lost at base 1000 because the ANCHOR misses its delayed TX (`E0 m n` all "nothing heard", anchor prints `delayed
  TX missed its slot`): 1000 0/207, 1300 127/141, 1600 156/156. The two move together: anchors refuse delays > 5000 uus
  and 1600 with gap 800 needs 5398 for index 3; `mpoll_delays_fit()` makes `mp gap` / `mp base` refuse such a pair
  (`MP >5000 uus`).
- **H5 found a real bug, fixed:** a rediscovery was ONE superframe every 60 s (~300 superframes, a multiple of
  `ANCHOR_TAB_ABCN_PHASES`), so it kept landing on the same ABCN phase and a phased anchor went unheard for 6 rounds in a
  row (eviction at 8). A discovery event is now `UWB_NET_DISCOVER_ROUNDS` = 4 consecutive superframes (`struct
  uwb_sweep_gate` `event_rounds`; the 60 s interval runs from the end of the event; `BUILD_ASSERT` against the phase
  count). Cost: 3 fewer fixes a minute. Rerun: phased anchor heard in 8 of 9 events, never evicted.
- **H6 pass** (30 min still, 0 `RESCAN`, no beacon lost). **H7 found a real bug, fixed:** the runner fed
  `ev.alert_pending` from `tag_alert_active()`, false while CANCELLING, so after a cancel no CANCEL frame ever went on
  air, the core never reached OFF and the NVS record stayed active: every reboot resumed the cancelled HELP (a HELP `e2`
  from an earlier session was still alive). Now `tag_alert_pending()` (HELP or CANCELLING, pure
  `tag_alert_core_pending()`, `test_pending_covers_cancelling`); after the fix 20/20 resets read `HELP off`.
- **Anchor `6474` (`0x0003`) is broken on the bench**, not a tag problem: MQTT `online:0`, the gateway hears its ABCN ~5 %
  of the time, it answers no multi-poll at any index, yet the tag hears its ABCN at -96.7 dB. `anchor_tab_select()` can
  still pick it as index 0 (selection is by ABCN level; nothing penalises an anchor that never answers) -- open item.

## 2026-12-20: plan 4 (TWR multi-hop relay), tag side -- host-tested, built, NOT run on hardware

Branch `feat/twr-product`. Task 12 (`ae55232`, pure core) + Task 13 (runner wiring). Plan, briefs and reports:
`ANCLA_ESP32S3/.superpowers/sdd/2026-12-18-twr-multihop-plan4-relay/`. Nothing flashed, nothing on air.
- **Extended PHR (D3):** `CONFIG_TAG_UWB_PHR_EXT` (Kconfig, default y, `prj.conf` y) -> `TAG_UWB_PHRMODE` in
  `src/phy_config.h`, used by `config_options` (the only `dwt_configure()` input: `uwb_init()`, production and cal
  image). It is a PHY property and must match the anchors' `CONFIG_ANCLA_UWB_PHR_EXT`. `dw_wake()` relies on the
  AON restore (`DWT_CONFIG`) for SYS_CFG/PHR mode -- believed, not verified on hardware (bench item). Every RX read
  keeps its `flen <= buffer` guard; an uplink aggregate > 125 B is simply dropped by the tag.
- **ABCN region (R1/R10):** `T_ABCN_MS` = 24 (22740 uus: 16 slots of 1220 + the GDL slot 16), CAP start 27 ms, CFP
  start 36 ms. Copies in `src/sf_sync.h`, cross-checked by `tests/abcn_pin` against ANCLA `abcn_sched.h`.
- **Downlink listen (R5):** `uwb_net_dl_listen_due()` (JOINING in a TWR cell; a pinned tag for
  `UWB_NET_RELAY_GRANT_WAIT_SF` = 5 superframes after each KEEPALIVE) makes the runner receive over the WHOLE ABCN
  region like a discovery superframe (early re-arm after each ABCN). Every relay ABCN's DL block and the gateway's
  GDL frame (`SF_SYNC_GDL`, never a sync source) go to `dl_rx_scan()`. A relayed GRANT becomes `UWB_EV_GRANT` with
  `relay_grant` (fed BEFORE the beacon event); a relayed CONFIG goes through `dl_rx_config_set()` ->
  `uwb_dl_apply()` (+ cancel/identify) + `UWB_EV_CONFIG`, acked by the next KEEPALIVE.
- **Pinned slot (R6):** a relayed GRANT pins `tx_slot`; the sweep uses `sf0_ms + T_CFP_START_MS + tx_slot * 9` with
  `uwb_radio_sleep_until_strict()`, never reading the slot map (`take_schedule()` in `uwb_net.c`).
- **Seat-loss for a pinned tag (ruling on Task 12 I1):** the gateway sends one GRANT refresh per KEEPALIVE of a live
  pinned seat. `uwb_net.c` counts KEEPALIVE windows that close with no refresh (`pin_ka_miss`); at
  `UWB_NET_PIN_KA_MISS_MAX` = 3 the pin is dropped and the tag JOINs again on that beacon (`RESCAN pin` on NUS). A
  refresh, or any GRANT taken in JOINING, clears the count.
- **B1:** `uwb_net_pos_info_due()` sets `TWR_POS_F_INFO` on published fixes; `position_publish7()` lets it through.
- **`dl` (NUS):** `GW <relayed GRANTs> rx <listen superframes>`, `CF <CONFIGs applied> bd <bad>`,
  `PN <slot|-> <wait sf>`, `KM <silent KA windows> PD <pins dropped>`, `CL <CAP frames skipped late>`; `dl rst` zeroes the counters.
- **CAP TX (fix round, `6776590`):** `uwb_radio_tx_cap(buf, len, cap_start_ms, minislot)` sleeps strictly to the absolute
  `cap_start + minislot * T_MINISLOT_MS`; if it is already more than `UWB_CAP_TX_SLACK_MS` (1 ms) past, the frame is not sent (`-ETIME`,
  `CL`++, pure `uwb_net_cap_tx_due()`). Skipped JOIN: stays JOINING, no retry used; KEEPALIVE: `uwb_net_keepalive_unsent()` undoes the
  renewal (re-sent next beacon); ALERT: `tag_alert_sent()` not called (re-sent next CAP). A BLINK-cell KEEPALIVE is also absolute
  now: a > 1 ms late one is skipped and counted instead of sent late (and still burns `blink_ka_cycles`).
- **Rulings that bind the tag** (ledger `ANCLA_ESP32S3/.superpowers/sdd/2026-12-18-twr-multihop-plan4-relay/progress.md`): R1 macros win
  (ABCN slot 1220, region 22740, `T_ABCN_MS` 24); R5 the GRANT/CONFIG window listens the WHOLE ABCN region for
  `UWB_NET_RELAY_GRANT_WAIT_SF` = 5 (not the plan's 3 superframes / one slot); `ABCN_AIR_MS` 1 -> 2 (89 B relay ABCN); R6 a pinned tag
  bypasses every `in_map` gate in `uwb_net.c` (`take_schedule()`); B6/R3/R4 a direct JOIN collision costs 6 superframes (the wait for a
  relay GRANT does not use `JOIN_RETRY_MAX`); R13 a relayed GRANT carries no tier/seat (the tag keeps its defaults, the gateway keys
  KEEPALIVE by short address); B1 `TWR_POS_F_INFO`.
- **Flag day:** the PHR EXT mode (`CONFIG_TAG_UWB_PHR_EXT=y`) is a PHY change on ALL nodes. **Tags and anchors reflash together.** Fallback
  `n` on every node if gate E0 fails. A tag cannot receive an uplink aggregate (> 125 B): it drops it.
- **Verified:** tag suites uwb_net, uwb_dl, dl_rx, abcn_pin, anchor_tab, sf_sync, twr_frame, uwb_frame, mpoll_core pass in ANCLA
  `tools/test_twr_plans1_3.sh` (MinGW gcc 6.3, 2026-12-20; `dl_rx`/`abcn_pin` were added to it in Task 14); builds prod FLASH 208008 B /
  RAM 37956 B, rtt 232924 B, cal 180604 B, `-DCONFIG_TAG_UWB_PHR_EXT=n` exit 0. **Nothing flashed; bench list ANCLA
  `docs/twr-relay-bench.md` (gates E0, 3, 4, 7), all `NO EJECUTADO`.**
- **Open items (bench):** EXT PHR across `dw_wake()` / AON restore unverified (symptom: `RESCAN miss` only with `pwr sleep on`; fix: full
  `dwt_configure()` in `dw_wake()`); runner stack +~250 B of 2048 (check `stack`); a JOINING tag listens ~27 ms every superframe (RX
  power) and its JOIN can go ~1 ms late; a relayed CONFIG does not reset `pin_ka_miss` (watch `PD` vs the gateway's `grant_fail`); the
  CAP slack comment over-claims (ms truncation: a 1 ms-late frame can overlap the next mini-slot ~0.6 ms; consider slack 0); a skipped
  BLINK KEEPALIVE still consumes `blink_ka_cycles`; a GRANT is fed to the FSM without sync gating; `rdl_listen_cnt` counts no-sync
  superframes; "all JOINs skipped" never reaches SCAN.

## 2026-12-19: tag antenna delay calibrated against an ANCLA anchor (`58983d7`)

The tag's stored `CAL 16141/16141` (PLEN_1024 era) added **+1.1 m to every range** at this PHY. No reference responder, and ANCLA
anchors drop the 10-byte non-addressed WAVE poll, so the cal image gained `cal <mm> <id>` (addressed poll, ANCLA reply offsets),
`cal probe <id> <total>` (one fresh-claim exchange at a forced total delay, prints the distance) and `cal set <total>` (store a
chosen total). **Use the probe sweep + `cal set`, not `cal <mm>`:** `cal 800 3` read +1140 mm on pass 1 and ~76 m from pass 2 on
(the old unexplained "~70 m" failure, reproduced twice), while the probe sweep was linear (-2.332 mm/unit, rms 30 mm). Result:
**32785 (16392/16393)**, ~+20 mm at 800 mm from 6474; at P2 the per-anchor bias went from +1000..+1200 to -131..+161 mm (mean
-18). A plain `cal probe <id>` applies the stored delay only when it releases the radio, so its FIRST reading after `cal set`
still uses the old value. Details: ANCLA `docs/twr-hardening-bench.md`, "Resultados de banco, 2026-12-19".

## 2026-12-18: first TWR bench run (branch `feat/twr-product`, `73b2c88`)

The 1-hop TWR chain works on hardware: passive ABCN discovery -> multi-poll -> `pos_solve()` -> POS7 -> the gateway
publishes. Full results and open items: `ANCLA_ESP32S3/docs/twr-bench-plans1-3.md` section "Resultados de banco,
2026-12-18"; what is still wrong is the hardening plan `ANCLA_ESP32S3/docs/superpowers/plans/2026-12-18-twr-hardening.md`.
- **Never do SPI to the DW3000 from the GPIO ISR for anything longer than what `dwt_isr()` itself reads.** The first
  multi-poll captured each RESP7 inside the ISR callback; RTT showed `spi_nrfx_spim: Timeout waiting for transfer
  complete` on every exchange, the timeout blocked the ISR through the following responses, and the reads it finished
  left stale bytes (all ranges 0 or saturated, `pos_solve()` refused every fix). `uwb_mpoll_exchange()` now masks the
  DW3000 line and polls `SYS_STATUS` from the runner thread (the `cal_run.c` pattern), reading timestamp, clock offset
  and data before re-arming (`f5da262`). The ISR capture path (`cb_rxok` under `mp_window`) is dead code now.
- **The tag needs > 1 ms between two frames it must both receive.** Multi-poll gap default 800 us (`MPOLL_GAP_US_DEFAULT`;
  60 and 300 lost every other response); ABCN slots heard back to back only >= 2 slots (3.7 ms) apart. Speeding this up
  (CIA diagnostics read, SPIM1 transaction cost) is in the hardening plan.
- RX opens 250 uus (`MPOLL_RX_MARGIN_UUS`, was 100) before the first response preamble; with 100, index 0 was lost about
  half the time.
- **Diagnostics added (temporary, remove or gate before production):** `rtt.conf` build with `LOG_INF` traces of every
  ABCN heard, every multi-poll (raw RESP7 bytes, ranges, failed SPI reads `deca_spi_read_errs`); NUS `mp ts` (raw
  timestamps of the last exchange); `pwr fast on|off` (keep the MOVING state while still, so a TWR cell keeps naming the
  tag every superframe; not persistent). Build the RTT image with
  `west build -b nRF52833_tag -d build_rtt -- "-DEXTRA_CONF_FILE=rtt.conf"` and read it with a J-Link (JLinkRTTViewer).
- In a TWR cell a still tag drops to IDLE, is named every 25 superframes and renews its lease on the deadline (`RESCAN
  seat`), and the coverage ladder then stops discovery (`ab` -> `AB 0 0`). Bench: `pwr fast on`. Real fix: plan 5.
- Antenna delays are not calibrated for TWR at PLEN_256 (`CAL 16141/16141` is from the TDoA era); ranges carry per-anchor
  biases of up to +1.25 m. Calibrate before reading any accuracy figure.

- **Polled DW3000 SPI (`CONFIG_TAG_DW_SPI_POLLED`, default y; BUILT, NOT run on hardware).** Zephyr's `spi_transceive()` cost ~77 us per
  transaction (4 B read 77 us, 128 B read 109 us; SPIM1 is 8 MHz, the bus is not the limit), ~7 transactions per RX frame. `platform/deca_spi.c`
  now drives `NRF_SPIM1` directly (EasyDMA, busy wait on `EVENTS_END`, CS by GPIO P0.11; `&spi1` stays in the DTS only for pinctrl and
  is never asked to transfer). Transactions <= 48 B run under `irq_lock()` (~55 us worst at 8 MHz, ~100 us at 4 MHz); longer ones are
  32-byte DMA chunks with interrupts on, guarded by a busy flag (a SPI call from the ISR meanwhile returns `-EBUSY` and counts in
  `deca_spi_busy_drops`). Threads serialise on `spi_mutex`; the ISR path takes no mutex. Init 4 MHz, "fast" 8 MHz. Anomaly 58/198 do not
  apply to SPIM1 on nRF52833. Revert with `CONFIG_TAG_DW_SPI_POLLED=n` (original Zephyr path kept under `#else`).

## 2026-11-20: tag downlink, phase 3 (proto 6) -- host-tested, image build-verified, NOT run on hardware

**Branch `feat/tag-downlink`** (cut from `tdoa`). Gateway/edge side, spec and plan live in the ANCLA_ESP32S3 repo
(`docs/superpowers/specs/2026-11-20-tag-downlink-config-design.md`, `docs/superpowers/plans/2026-11-20-tag-downlink.md`,
branch `feat/tag-downlink`). **Nothing was flashed; nothing ran on air.**

- **Proto 6** (`UWB_NET_PROTO_VER` 6; `src/uwb_frame_802_15_4z.{c,h}` and `tests/uwb_frame/` byte-identical to the
  gateway's copies, checked with `cmp`). KEEPALIVE is 15 B and reports the config the tag applied (`moving_sf`,
  `static_sf`, `act_seq`); `CONFIG_SET` `0xEC` (16 B, from 0x0000) carries the periods and an action. There is no
  CONFIG_ACK: the next KEEPALIVE is the ack; `0xED` stays reserved.
- **Two states, MOVING / STATIC** (`UWB_TIER_FAST` / `UWB_TIER_IDLE`), `UWB_STATIC_HOLD_MS` 30000 after the last
  activity edge, replace the three-tier hysteresis (SLOW is never emitted). Boot periods `moving_sf` 1, `static_sf`
  25, `act_seq` 0; valid `1 <= moving_sf <= static_sf <= 25`.
- **`src/uwb_dl.{c,h}`** (host-tested in `tests/uwb_dl/`, linked into `tests/uwb_net/`): applies a CONFIG_SET (periods
  validated, `act_seq` dedupe), the cancel epoch rule (a CANCEL whose epoch is not the tag's current alert epoch does
  nothing), identify (blue LED at 4 Hz for `UWB_IDENTIFY_MS` 30 s, HELP keeps priority), the RX-window budget
  (`UWB_DL_WINDOW_US` 4000 us from the start of the KEEPALIVE TX; `uwb_dl_window_fits`) and the listen-skip decision
  (`uwb_dl_listen_skip(d, bool moving)`, no header cycle with `uwb_net.h`).
- **Runner** (`uwb_net_runner.c`): after the KEEPALIVE the tag opens a 4 ms RX window for the `CONFIG_SET`, only in
  BLINK cells and with the KEEPALIVE in mini-slot 0 or 1 (it must fit before the BLINK slot). `UWB_EV_CONFIG` (a valid
  CONFIG_SET for us) confirms the lease like a GRANT and resets `blink_ka_cycles`. `pwr dl` prints the counters
  (`DL rx / sk / bd`: CONFIG_SETs received, windows skipped, bad frames), reported over the BLE log.
- **Build (NCS v3.2.4, prod image, build dir outside the repo):** FLASH 196296 B, RAM 37316 B. Host suites run
  2026-11-22 with MinGW gcc (`-I../ANCLA_tagdl/tests/ccp_frame/shim` for the errno gap): all 20 listed in § Host Tests
  build and pass except `uwb_radio_owner` (MinGW has no `pthread.h`; unrelated), plus `blink_frame`. No C file in the
  tag has changed since the build (`5f21ea8`).
- **Flag day.** No proto 5/6 coexistence: the 5 tags are reflashed by USB together with the gateway. BLE OTA for
  tags is future work.

**Full bench checklist per project (gateway, anchors, tag T1-T9, edge), with commands and pass criteria:
`ANCLA_ESP32S3/docs/tag-downlink-checklist.md`. This branch merges to `tdoa` only after it passes on hardware.**

**Bench checklist (spec §7), ALL `NO EJECUTADO`:**
1. `tag_rate` 1/10: a still tag blinks every 2 s after its next KEEPALIVE (<= 10 s); `applied:"tag"` at the edge.
2. A tag that moves then stops: BLINK at `moving_sf` while moving, at `static_sf` 30 s later.
3. `identify`: blue LED 30 s, no HELP on the platform.
4. HELP at the tag, `tag_alert cancel`: CANCEL on air, alert closed; a cancel with an old epoch after a new HELP does
   NOT switch it off.
5. Tag on seat 0 with its KEEPALIVE in mini-slot 1: its BLINK is not lost in the KEEPALIVE superframe.
6. 128 changes at once with the cell loaded: beacon at 200 ms, CCP `dropped:0`, no tag loses its seat, all confirm.
7. Forced re-JOIN of the BLINK cell: no `CONFIG_SET` on air after the JOIN of an already configured tag.
8. Gateway restarted: tags return to their periods without intervention.

**Deferred minors:** the KEEPALIVE TX time used for the window budget is idealised, not measured (>3 ms slack); the
first BLINK after an identify can be late by up to one BLINK period; `UWB_EV_CONFIG` has no test outside RANGING; the
shell can still set SLOW tier parameters (a dead row now); untested mutants (repeated
CANCEL with the same `act_seq`, `act_seq` stored with action NONE, action skipped on invalid periods; the window
boundary 6000/12000 us is pinned since the final review).

Final-review fixes (2026-11-22, gateway side): the gateway now sends CONFIG_SET only in BLINK cells (the only cell this
tag listens in), clears a latched failure when the tag reports a different applied pair than on its previous KEEPALIVE
(for example after a reboot back to 1/25), and counts unsent CONFIG_SETs (`tx_fail` in `blink stats`). No tag code change.

## TDoA migration (Phase 2/3): measurement chain works, network capacity does not yet

The project is migrating the whole fleet from TWR (each tag ranges four
anchors and solves its own fix) to TDoA (a tag emits a `0xF0` BLINK and the
**gateway** solves), for scale — TWR structurally cannot serve 100 tags. Full
history in `ANCLA_ESP32S3/docs/superpowers/plans/2026-08-25-fase3-tdoa.md`
and `.../specs/2026-08-25-rtls-scale-tdoa-design.md`; this section is the
tag-side summary of where that stands, kept in sync with ANCLA's own
CLAUDE.md §3 under "URGENT next work."

**Achieved:**
- `blink_frame.c/h` (0xF0 wire format, byte-identical copy of ANCLA's — that
  repo owns it) and `blink_cfg.c/h` (`blink on|off`, NVS id 5, default off)
  are in and host-tested.
- The FSM bug that kept a blinking tag stuck oscillating DISCOVER↔RANGING
  forever, never emitting a BLINK, is fixed: `UWB_ST_DISCOVER` now checks
  `blink_mode` first and advances straight to `UWB_ST_RANGING` with no
  anchor-count requirement — TDoA has no tag↔anchor binding at all, so the
  TWR-only `n_anchors >= UWB_NET_MIN_ANCHORS` gate must not apply to it.
- With that fix, the tag transmitting BLINK, anchors stamping it and the
  gateway solving was verified **end to end on hardware, 2026-08-30**
  (survived `kernel reboot cold` on the anchor side too) — real fixes, not
  just a frame on a sniffer.
- The temporary raw-range debug log (`pos_dbg.c`, `dbg on|off|q|mark`) is
  retired — see Open Work items 7/8 and its Key Patterns entry. It never
  completed the capture campaign it was built for; it's gone because Phase 3
  made that campaign moot, not because the campaign ran.

**Not done — and this is the actual blocker on serving 100 tags, not the
solve:** the BLINK, as shipped, transmits in the **same TDMA slot a TWR
exchange used** (`ctx.tx_slot * (T_SLOT_MS + T_GUARD_MS)`), sized for
something 10.9x longer than a BLINK actually takes. The tag saves battery
(one short TX instead of four ranging exchanges with RX open); **the network
gains no capacity** and still serves only the ~11 tags TWR always did. Fixing
this — "Task 4B" — needs, in order: (1) scheduling the BLINK as a DTU-based
delayed TX off the beacon's own RX timestamp instead of the kernel's
millisecond clock (`uwb_radio_now_ms()` today, which alone caps the
achievable gain at ~4x instead of ~10x) — **this firmware has never used
`DWT_START_TX_DELAYED` before; treat it as a new hardware risk, not a
copy-paste from the anchor side**; (2) measuring the resulting jitter on this
radio port; (3) deriving a real slot guard from that measurement; (4) using
the tag's own `seat_id` (already delivered via GRANT, already sized for this
per `uwb_net.h`'s own comment on the field) as its blink slot index. Fully
designed in `ANCLA_ESP32S3/docs/superpowers/specs/2026-08-30-blink-slotted-mac-design.md`
and planned in `.../plans/2026-08-30-blink-slotted-mac.md` (six tasks across
both repos) — **zero of those tasks are implemented yet.**

**What "verified" does and does not mean here:** the BLINK→solve chain
produces repeatable fixes. It has not been checked against a ground-truth
position, so accuracy (product target ~45 cm, itself a re-derivation after
the Phase 2 sync gate measured worse than its original 1 ns target — see
ANCLA's CLAUDE.md) is still a target, not a verified number.

**Still open, in this file specifically:** `pos_solver.c`/`pos_residual.c`
were ported verbatim to `ANCLA_ESP32S3` for the gateway's own TDoA solve
(that repo's Task 2). This repo's Source Layout entries for those two files
still read as if this repo owns them going forward — it does, while a tag
can still run TWR (`blink off`), but ownership was meant to move to ANCLA
once the gateway takes over solving. That transfer has not happened in
either `CLAUDE.md` yet.

## Build & Flash

`west build -b nRF52833_tag` (board root is this repo). **The user builds and flashes the firmware themselves** and reports errors and BLE output back — do not assume a build or flash can be run here.

There is also a **calibration image** — see "Calibration Build Image" below.

## Host Tests

There is no Zephyr test harness: `native_sim` / `unit_testing` are POSIX-arch boards and do **not** configure on Windows. Instead, the logic-only modules are split from their Zephyr glue (`*_core.c`, `cal_math.c`, `pos_residual.c`, `batt_curve.c`, `batt_window.c`, `tag_ui_color.c`, `uwb_net.c`, `uwb_frame_802_15_4z.c`) and compiled directly with a host gcc — one `main()` per test, `CHECK()` macro, non-zero exit on failure. There are no CMakeLists under `tests/`.

gcc is **not on PATH**; use WinLibs gcc (not clang), full path — see the header of any file in `plan/` for the exact location on this machine:

```bash
GCC="/c/Users/.../WinLibs.../mingw64/bin/gcc.exe"     # see plan/*.md for the full path
# run one test (the general shape):
"$GCC" -Wall -Wextra -Werror -std=c99 -Isrc -o /tmp/t.exe tests/uwb_net/test_uwb_net.c src/uwb_net.c src/uwb_dl.c && /tmp/t.exe
```

Tests that use `<math.h>` need `-lm` as well.

Per-test source sets (the second argument list varies):

| Test | Sources under test |
|---|---|
| `tests/uwb_net/` | `src/uwb_net.c src/uwb_dl.c` |
| `tests/uwb_frame/` | `src/uwb_frame_802_15_4z.c` |
| `tests/cal_math/` | `src/cal_math.c` |
| `tests/pos_residual/` | `src/pos_residual.c` (`-lm`) |
| `tests/pos_solver/` | `src/pos_solver.c` + `src/pos_residual.c` (`-lm`) |
| `tests/pos_ekf/` | `src/pos_ekf.c` (`-lm`) |
| `tests/rx_stats/` | `src/rx_stats_core.c` + `src/batt_window.c` (the accumulator it reuses) |
| `tests/beacon_track/` | `src/beacon_track_core.c` |
| `tests/beacon_sched/` | `src/beacon_sched_core.c` |
| `tests/scan_backoff/` | `src/scan_backoff_core.c` |
| `tests/uwb_dl/` | `src/uwb_dl.c` |
| `tests/batt_curve/` | `src/batt_curve.c` |
| `tests/batt_window/` | `src/batt_window.c` |
| `tests/tag_ui_color/` | `src/tag_ui_color.c` |
| `tests/uwb_radio_owner/` | `src/uwb_radio_owner.c` — also needs `-Itests/uwb_radio_owner/shim -lpthread` (pthread shim for `k_mutex`/`k_condvar`); covers both managed-mode races and the cal image's unmanaged mode |
| `tests/uwb_wave_frame/` | `src/uwb_wave_frame.h` — header-only, no `.c` under test |
| `tests/alert_relay/` | `src/alert_relay.c` + `src/uwb_frame_802_15_4z.c` (the latter for `struct uwb_alert`) |
| `tests/tag_alert/` | `src/tag_alert_core.c src/cal_math.c` (the boot record's CRC) |
| `tests/mpoll_trace/` | `src/mpoll_trace_core.c` |
| `tests/anchor_tab/` | `src/anchor_tab.c` (`-lm`) |
| `tests/dl_rx/` | `src/dl_rx.c src/twr_frame.c` |
| `tests/abcn_pin/` | header only; also `-I../ANCLA_ESP32S3/src -I../ANCLA_ESP32S3/tests/mac_budget/shim` (checks the `sf_sync.h` copies against ANCLA `abcn_sched.h`) |

`pos_solver.c` **is now host-testable.** It used to depend on CMSIS-DSP (`arm_mat_inverse_f32`), which is why `pos_residual.c` was split out; the Gauss-Newton rewrite (2026-08-22) needs only a closed-form 2x2 inverse, so CMSIS is gone from it. `pos_residual.c` stays a separate file — the split costs nothing and `pos_solver.c` still uses it. `CONFIG_CMSIS_DSP` remains in `prj.conf` but nothing in the positioning path uses it any more. On-target math checks still go through `cal selftest` over BLE NUS.

## Specs & Plans

Design docs live in `spec/` and `plan/` (and older ones under `docs/superpowers/`), named `YYYY-MM-DD-topic[-design].md`. They carry the *why* behind the MAC, power-saving, rx-stats and radio-arbitration work and are worth reading before changing those subsystems.

## Source Layout

```
src/
  main.c                — bring-up: BLE NUS, storage, watchdog, DW3000 init, cal load, NFC, ranging, motion, UI, batt
  ble_log.c/h           — BLE NUS wrapper (TX-only; retries on -ENOMEM); RX handler + connect/advertise state callback
  nfc_tag.c/h           — NFC T4T emulation of a text record holding the tag name; phone writes persist the name to NVS
  uwb.c/h               — DW3000 init with retry logic; exposes uwb_get_dev_id()
  batt.c/h              — nPM1304 charger reads: SoC from voltage curve, avg current, 5 s sampler, BLE-idle current window
  batt_curve.c/h        — Pure LiPo mV → % curve (4200 = 100, 3500 = 0); host-tested
  batt_window.c/h       — Pure min/mean/max/count accumulator for the idle-current window; host-tested
  lis2hh12_if.c/h       — LIS2HH12 raw-I2C read/write callbacks for the ST register-map driver (no DTS node)
  motion.c/h            — LIS2HH12 activity engine + INT1 GPIO → uwb_set_moving() → FAST/SLOW ranging tier
  tag_ui.c/h            — Button gesture thread (single press = battery colour + BLE report + 60 s advertising window, double press = raise HELP, long press >=3s = CANCEL)
  tag_ui_color.c/h      — Pure SoC → RGB mapping; host-tested
  storage.c/h           — NVS wrapper over storage_partition: storage_read/write/delete by id (cal = 1, NFC name = 2, alert state = 3)
  wdt.c/h               — Boot-guard task watchdog (10 s): armed before DW3000 bring-up, fed forever after a good boot
  uwb_ss_initiator.c/h  — multi-poll initiator: `uwb_mpoll_exchange()`, `position_publish7()` (POS7 0xF3; the tag no longer emits 0xEA), `mp` statistics/gap/RAW knobs, twr_log() + 8-slot msgq. `uwb_mpoll_exchange()`: one MPOL (0xE3) to up to 4 anchors, the RESP7 (0xF4) frames are captured in the RX callback (ISR context, immediate RX re-arm, in-ISR capture); the first-response RX window is `rxaftertxdelay = 1000 - 262 - (poll_len+2)*10 - 22 - 100` uus (286 for n=4; the plan said 600, which opens RX inside the first response preamble)
  mpoll_core.c/h        — pure multi-poll core: per-response delays (1000 + i*step uus), SS-TWR range, RX level, `mpoll_stats`; host-tested
  dl_rx.c/h             — pure relay-downlink filter: GRANT (by EUI) / CONFIG (by short address) out of an ABCN or GDL DL block; host-tested
  anchor_tab.c/h        — pure anchor table fed by ABCN (position, own RX level) and `anchor_tab_select()` (best <= 4); host-tested. Plan 4: `anchor_tab_heard()` takes the ABCN tx offset and stores `abcn_slot`; `anchor_tab_best_slot()`
  sf_sync.c/h           — pure superframe-sync helpers: `sf_sync_classify()` (gateway 0xE5 or a valid ABCN hop 1..3 -> source + frame_counter), `sf_sync_offset_us()`, `sf_sync_start_ms()` (rx_ms - announced offset), `sf_sync_better()` (gateway > lower hop > higher level > lower addr); host-tested in `tests/sf_sync/`. Plan 4: carries the ABCN region copies (`SF_ABCN_*`) and returns `SF_SYNC_GDL` for the gateway GDL frame (never a sync source)
  uwb_net_runner.c/h    — runner: sync from the first 0xE5/ABCN, passive discovery (no 0xE2), anchor_sweep(), uwb_radio_ops impl, `ab` stats
  uwb_net.c/h           — MAC FSM: state machine driving DISCOVER / SWEEP / JOIN / KEEPALIVE actions
  uwb_frame_802_15_4z.c/h — Frame builders/parsers: E0 poll, E1 ranging resp, E2 discovery, E4 disc-resp, E5 beacon, EE alert
                          — ALERT moved EB->EE on 2026-08-25: the anchor project
                            had EB as APOS_FRAME_TYPE, and the collision was exact
                            (same 34-byte length, same discriminating offset 10).
                            proto_ver is 3; a v2 tag is deaf to a v3 gateway, so
                            both firmwares reflash together. **Byte-identical with
                            ANCLA_ESP32S3's copy, and so is tests/uwb_frame/** --
                            the anchor owns the file, this side copies it whole.
  alert_relay.c/h       — Pure dedup cache + gradient relay decision + gateway latch FSM for the 0xEB ALERT frame; compiled into both tag and anchor firmware; host-tested
  tag_alert_core.c/h    — Pure tag-side alert state (epoch/repeat/cancel scheduling), no Zephyr; host-tested
  tag_alert.c/h         — Zephyr glue for tag_alert_core: NVS epoch (storage id 3), k_mutex between the UI and runner threads
  pos_solver.c/h        — 2D trilateration: Gauss-Newton on the 3D range model + single-outlier rejection; pos_solve() returns x/y in metres + residual_m. No CMSIS (closed-form 2x2 inverse); host-tested
  pos_residual.c/h      — RMS range residual for a solved fix, 3D model; host-tested in tests/pos_residual/
  pos_ekf.c/h           — Pure tightly-coupled EKF over raw ranges [x,y,vx,vy]; sequential scalar updates (no matrix inverse), ZUPT + motion-scheduled process noise, per-range innovation gating; host-tested
  pos_cfg.c/h           — Anchor/tag height (the `dz` for the 3D range model), NVS id 4, `pos z` NUS command
  blink_frame.c/h       — TDoA BLINK wire format, function code 0xF0; byte-identical copy of ANCLA_ESP32S3's src/blink_frame.c — that repo owns it, not this one; host-tested
  twr_frame.c/h         — proto 7 TWR multi-hop wire codec (ABCN 0xF1, uplink 0xF2, POS7 0xF3, RESP7 0xF4); byte-identical copy of ANCLA_ESP32S3's src/twr_frame.c — that repo owns it; host-tested in tests/twr_frame/ (needs the anchor's tests/ccp_frame/shim on MinGW for the missing errno codes)
  blink_cfg.c/h         — Persists TDoA transmit mode (NVS id 5), `blink on|off` NUS command; default off (TWR)
  cal.c/h               — Calibration read-only surface (both images): NVS load, cal_is_valid/cal_get_ant_dly, `cal status` only
  cal_math.c/h          — Calibration math: outlier rejection (median/MAD), delay correction; shared, host-tested
  rx_stats_core.c/h     — Pure beacon-RX duty-cycle accumulator (on-duration + folded arrival offset); host-testable
  rx_stats.c/h          — Zephyr glue for rx_stats_core (k_cycle stamps); feeds the `pwr rx` report
  beacon_track_core.c/h — Pure EMA beacon-period predictor + ACQUIRING/TRACKING FSM for the narrow RX window; host-testable
  beacon_sched_core.c/h — Pure long-baseline (Q16.16, no float) beacon-period estimator + wake planner + miss ladder for superframe skipping; host-tested
  scan_backoff_core.c/h — Pure out-of-coverage probe ladder (10 s → 30 min, motion-reset, alert-pinned); host-tested
  uwb_dl.c/h            — Pure tag downlink state: CONFIG_SET apply (periods per state, identify/cancel once by act_seq), RX-window budget; host-tested
  uwb_radio_owner.c/h   — Explicit DW3000 handover between the runner and the calibration thread (see Key Patterns)
  tag_cmd.c/h           — BLE NUS command dispatcher: `pwr ...` power commands, cal-image-only `cal listen`/`cal probe`/other `cal ...`, else forwards to cal_on_rx (`cal status` only)
  phy_config.c/h        — PHY constants + dwt_config for CONFIG_OPTION_07; TX_ANT_DLY/RX_ANT_DLY seed (16371)
  cal_diag.c/h          — cal-image-only RX diagnostics: `cal listen`/`cal probe` (incl. a permanent fresh-claim antenna-delay override and mm-distance readout), polls SYS_STATUS_LO directly
  cal_led.c/h           — cal-image-only status LED, driven from cal_set_last_result()'s funnel
  cal_run_math.c/h      — pure, host-tested per-iteration calibration decision logic (verdict + correction); no radio, no NVS
  cal_run.c/h           — cal-image-only calibration engine: polling SS-TWR exchange (no interrupts), converge loop, NVS write, `cal clear`/`cal last`/`cal selftest`/`cal <mm>`
  uwb_wave_frame.h      — shared WAVE poll/response byte patterns + offsets (uwb_ss_initiator.c, cal_diag.c, cal_run.c)
platform/
  port.c/h              — DW3000 GPIO/reset/wakeup HAL; DW3000_IRQ_Pin=30, RST=37, WUP=15
  deca_spi.c/h          — SPI1 driver (4 MHz init → 32 MHz fast); static EasyDMA RX buffer
  deca_probe_interface.c/h — dwt_probe_s function pointers for Decawave library
  deca_mutex.c          — decamutexon/off critical sections around UWB ISR
  deca_sleep.c          — deca_sleep (ms) / deca_usleep (µs) wrappers
drivers/
  lis2hh12-pid/         — ST register-map driver (lis2hh12_reg.c/h)
Shared/
  dwt_uwb_driver/       — Decawave precompiled library (libdwt_uwb_driver-m4-sfp-6.0.7.a) + headers
```

New source files must be added to `CMakeLists.txt` via `target_sources(app PRIVATE ...)`.  
The Decawave library exposes a custom linker section; `dw_drivers.ld` places it in Flash, and `zephyr_ld_options(-Wl,--undefined=dw3000_driver)` in `CMakeLists.txt` pulls the driver registration object into the link (see Key Patterns).

Every module listed above is live — `main.c` initialises all of them. `drivers/lis2hh12-pid/` is a git submodule (ST's register-map driver).

## Hardware Peripherals

| Peripheral | Pins | DTS Alias / Node | Purpose |
|---|---|---|---|
| SPI1 | SCK P0.4, MISO P0.5, MOSI P1.9, CS P0.11 | — | DW3000 UWB transceiver |
| SPI3 | MOSI P0.20 | `led-strip` | WS2812 RGB LED (driven by `led_strip` Zephyr driver) |
| I2C0 | SDA P0.2, SCL P0.3 | `npm1304_pmic` @0x6b | nPM1304 PMIC/charger + LIS2HH12 accel @0x1E (**no DTS node** — driven by raw `i2c_burst_*` in `lis2hh12_if.c`) |
| GPIO P0.17 | — | `button0` | User button (both edges; single/double press gestures in `tag_ui.c`) |
| GPIO P0.28 | — | `accel_int` | LIS2HH12 INT1 — activity/inactivity, drives the ranging tier |
| GPIO P0.30 | — | `led0` | Status LED |
| NFCT | P0.09 (NFC1), P0.10 (NFC2) | `nfct` | NFC T4T antenna (dedicated analog pins, auto-reserved by `CONFIG_NFC_T4T_NRFXLIB=y`) |

Console/UART/logging are **disabled** (`CONFIG_SERIAL=n`, `CONFIG_LOG=n`). BLE NUS is the only debug channel.

## Active Zephyr Configuration (prj.conf)

Key configs currently enabled:
- `CONFIG_BT=y`, `CONFIG_BT_PERIPHERAL=y`, `CONFIG_BT_NUS=y` — BLE peripheral + Nordic UART Service
- `CONFIG_NFC_T4T_NRFXLIB=y`, `CONFIG_NFC_NDEF=y`, `CONFIG_NFC_NDEF_MSG=y`, `CONFIG_NFC_NDEF_RECORD=y`, `CONFIG_NFC_NDEF_URI_REC=y`, `CONFIG_NFC_NDEF_URI_MSG=y`, `CONFIG_NFC_NDEF_PARSER=y` — NFC T4T + NDEF encode/parse
- `CONFIG_SENSOR=y`, `CONFIG_I2C=y`, `CONFIG_REGULATOR=y`, `CONFIG_LED=y` — nPM1304 PMIC: the regulator driver applies the BUCK/LDO rails at boot; `CONFIG_LED` is only for the PMIC's hardware "charging" LED mode
- `CONFIG_FLASH=y`, `CONFIG_FLASH_MAP=y`, `CONFIG_NVS=y` — `storage.c` (cal record, NFC name)
- `CONFIG_FPU=y`, **`CONFIG_FP_SOFTABI=y`**, `CONFIG_CMSIS_DSP=y`, `CONFIG_CMSIS_DSP_MATRIX=y` — trilateration. Soft-float **calling convention** is mandatory: the precompiled DW3000 driver is `-m4-sfp`, and `FP_HARDABI` breaks the link
- `CONFIG_WATCHDOG=y`, `CONFIG_TASK_WDT=y` — boot guard (`wdt.c`)
- `CONFIG_PM=y`, `CONFIG_PM_DEVICE=y`, `CONFIG_PM_DEVICE_RUNTIME=y` — Zephyr power management. `CONFIG_PM` alone never touches the peripherals: without `PM_DEVICE` the `pinctrl-1 = <&..._sleep>` states already in the board DTS are dead text and SPIM3/TWIM0 stay clocked forever. `PM_DEVICE_RUNTIME` is what makes the nrfx SPIM/TWIM drivers suspend between transfers — they already call `pm_device_runtime_get/put` around every transaction; `zephyr,pm-device-runtime-auto` on `&spi3` and `&i2c0` in the board DTS is what arms it. **`&spi1` deliberately does not get the property** — the DW3000 path is driven from the GPIO ISR via `dwt_isr()` and suspend/resume is not safe there; `pm_device_runtime_get()` is a no-op on a device that never had runtime PM enabled, so omitting the property leaves SPI1 exactly as it was
- Board defconfig adds: `CONFIG_LED_STRIP=y`, `CONFIG_WS2812_STRIP_SPI=y`, `CONFIG_SPI=y`, `CONFIG_ARM_MPU=y`, `CONFIG_HW_STACK_PROTECTION=y`, and the console/log disables

Board-level defaults live in `boards/Innovaforce/nRF52833_tag/nRF52833_tag_defconfig`.  
To enable a new subsystem, add the `CONFIG_*` line to `prj.conf`.

## Application Behavior (main.c)

Full UWB ranging + dynamic anchor selection system. Boot does **not** block on a BLE connection (`ble_log_wait_ready()` exists but is no longer called from `main`), so early diagnostics are sent into the void — read state back with `cal status` / `pwr ...` after connecting.

1. LED strip device check; hang on failure.
2. `ble_log_init()` — starts BLE advertising; `ble_log_set_state_cb(batt_on_ble_state)` gates the idle-current window.
3. `storage_init()` — NVS mount (`STOR fail` on error).
4. `tag_wdt_start_boot_guard()` — arms the 10 s watchdog **before** DW3000 bring-up, so a hung init resets and retries the boot.
5. `uwb_init(3)` — three retries; `probe fail N/3` / `init fail N/3` per failure, `all 3 fail` on total failure. On success `main` sends `Config OK`.
6. On failure: LED **red** (the only signal available with no BLE), `DW3000: init failed\n`, hang. The watchdog is never fed, so the SoC resets in ~10 s.
7. `cal_init()` — `CAL loaded` or `CAL REQUIRED`.
8. `nfc_tag_init()`, `tag_cmd_init()`, `rx_stats_reset()`.
9. `uwb_ss_initiator_start()` + `uwb_net_runner_start(eui)` — EUI is derived from `NRF_FICR->DEVICEID`. BLE NUS output is `P:x.xx,y.yy\n` once per superframe when ≥3 anchors are visible and calibration is loaded.
10. `motion_init()`, `tag_ui_init()`, `batt_monitor_start()`, then `tag_wdt_run_feeder()` — from here the watchdog is fed forever.

The RGB LED is **dark in normal operation**; it lights only for the button readout (`tag_ui.c`) or the fatal-init red.

## Key Patterns

- **BLE NUS transmit:** `ble_log_init()` → `ble_log_send(msg)`. Sends before a central subscribes are simply dropped; `ble_log_wait_ready()` blocks on a semaphore until notifications are enabled, but `main.c` deliberately does not call it (boot must not depend on a phone being present). `ble_log_send` retries internally on `-ENOMEM` (TX buffer momentarily exhausted by back-to-back sends). NUS is the *only* debug channel, and it also costs power — see the BLE-idle-window caveat under the battery pattern.
- **BLE advertising is event-driven, not continuous — press the button before you expect to connect.** `BT_LE_ADV_CONN_FAST_2` running forever cost ~150 µA, roughly 60 % of the whole 250 µA power target, for a channel nothing operational depends on (positions reach the gateway over the `0xEA` POS frame). `ble_log_init()` now starts **no** advertising at all. `ble_log_adv_window()` opens a 60 s connectable window at `BT_GAP_ADV_SLOW_INT_MIN/MAX` (1–1.2 s, ~20 µA) and is called from the button **single press** (the same gesture that shows the battery colour) and from the NFC field-on / NDEF-write callback. It is idempotent — a second call restarts the 60 s timer — and safe from any thread including the BT RX thread, because it only submits to the system workqueue (`bt_le_adv_start()` from the BT RX thread deadlocks; see `adv_work_fn`). Advertising runs **continuously** while `pwr adv on` is set or while `uwb_radio_sleep_enabled() == false` (`pwr sleep off`), so bench debugging is unaffected. On disconnect a fresh 60 s window opens rather than advertising forever. **Consequence: anything only reachable through a NUS string — `cal status`, `cal last`, `rst`, `fault`, `stack`, `pwr idle`, `pwr rx`, `pwr sched`, `pwr scan` — needs a button press first.** A freshly flashed tag is not discoverable until it is touched.
- **BLE NUS receive / commands:** exactly one RX handler slot (`ble_log_set_rx_handler`), owned by `tag_cmd.c`. `tag_cmd_on_rx` truncates to 24 bytes, strips CR/LF, handles `pwr sleep on|off`, `pwr idle`, `pwr rx`, `pwr rxrst`, `pwr adv on|off`, `pwr tier` (bare = the three rows as they will actually be used, i.e. after `UWB_LISTEN_SKIP_CAP`; `pwr tier f|s|i <skip> <every>` sets one; `pwr tier def` restores the compiled defaults), `pwr sched` / `pwr schedrst` (beacon-scheduler period estimate, planned window, effective skip, consecutive misses, and lifetime ok/miss counts), `pwr scan` (coverage-ladder rung + probe interval in seconds), the multi-poll diagnostics `mp` (`MP<i> <ok>/<miss>` per poll index, then `SOL <n>` and `us <min>/<mean>/<max>` of `pos_solve()`, capped at 9999 so each line fits 20 B), `mp rst`, `mp gap <us>` (`MPOLL_GAP_US_MIN..MAX`, default 300), `mp base <uus>` (default 1600), `mp rxm <uus>` and `mp raw on|off`, none persistent, `ab` / `ab rst` (sync source `SY <addr> h<hop>`, `OF <offset us>`, `AB <in table> <heard last round>`, `RX <ABCN received>`), and forwards everything else to `cal_on_rx` (`cal status` — the only calibration command a production build has); the calibration image additionally routes `cal clear`/`cal last`/`cal selftest`/`cal <mm>` to `cal_run_on_rx` ahead of that fallback. New commands go here, not into a second handler. The callback runs on the BT RX thread.
- **NUS 20-byte payload limit:** Default ATT MTU is 23, so a single notification carries at most 20 bytes. `bt_nus_send` does not auto-fragment — payloads >20 bytes fail with `-EMSGSIZE` and are silently dropped. Keep diagnostic strings short (e.g. `"probe fail 1/3\n"`, `"ID=0xDEADBEEF\n"`), or initiate an MTU exchange before transmitting long messages. **This limit bites twice and silently**: `twr_log()` first truncates to `TWR_MSG_LEN`=20 via `vsnprintf`, then NUS drops anything still over 20. A 50-char diagnostic line in the cal path was cut to 19 chars for months, hiding every counter it printed after the second field — split long diagnostics into several short lines and count the bytes rather than assuming.
- **Linking the precompiled Decawave driver:** `libdwt_uwb_driver-*.a` registers per-chip drivers (DW3000/DW3700/DW3720) into the `.dw_drivers` linker section via static objects. Nothing in app code references those symbols, so the linker would skip the .o files. `zephyr_ld_options(-Wl,--undefined=dw3000_driver)` in `CMakeLists.txt` forces `dw3000_device.c.obj` into the link, populating the section so `dwt_probe()` can find a matching driver. Do **not** use `-Wl,--whole-archive` — CMake 3.21 (nCS 3.2.4) strips the matching `--no-whole-archive` as a duplicate and the flag leaks into picolibc/libgcc, causing multiple-definition errors on `calloc`/`free`/`malloc`/`__retarget_lock_*`/etc.
- **GPIO interrupts:** Use `gpio_pin_interrupt_configure_dt()` with `GPIO_INT_EDGE_BOTH`; never use the button subsystem — GPIO is managed manually to avoid conflicts with the NUS setup.
- **SPI rate switching:** Call `openspi()` / `closespi()` in `deca_spi.c` when changing between init (4 MHz) and fast (32 MHz) modes; the static RX buffer is required for EasyDMA.
- **DW3000 critical sections:** Always bracket Decawave library calls that touch the IRQ with `decamutexon()` / `decamutexoff()`.
- **`CONFIG_ASSERT=y` is incompatible with this firmware's ranging** — it belongs in `debug.conf` only. `k_mutex_lock()` and `spi_transceive()` both carry an unconditional `__ASSERT(!arch_is_in_isr(), ...)` placed *above* their non-blocking fast paths, and `dwt_isr()` reaches the DW3000 through both. So with asserts on, every DW3000 interrupt panics the kernel (`K_ERR_KERNEL_PANIC`, `LR` → `kernel/mutex.c`). It is invaluable for diagnosing other classes of bug — it is how the calibration crash was closed out — but a build with it on cannot range.
- **`dwt_isr()` runs in the GPIO ISR, and blocks there — known, deliberate, do not "fix" it blindly.** Every DW3000 register access goes through `readfromspi()`/`writetospi()` (`platform/deca_spi.c`), which take `spi_mutex` with `K_FOREVER` and then block inside `spi_transceive()` on a completion semaphore. Blocking in an ISR is illegal in Zephyr: an uncontended `k_mutex_lock()` takes a fast path and works, but a contended one would call `z_pend_curr()` and suspend whatever thread the interrupt preempted. **This is a real latent bug and it is still present.** It was *not*, however, the cause of the calibration crash (that was an array overrun — see Open Work), and the obvious fix makes things worse: deferring `dwt_isr()` to thread context via an ISR notifier + semaphore was implemented and **reverted**, because it cut accepted ranges from 100 to **1 per calibration iteration** (`CALp 100 1` with zero size/header rejects — 99 pure RX timeouts). Ranging depends on the handler running promptly inside the ISR and draining the device in one pass; a semaphore hand-off does not preserve that. **The correct fix is to make the SPI path ISR-safe** (a polled, no-wait transfer when `k_is_in_isr()`), not to move `dwt_isr()`. `process_deca_irq()` is iteration-capped at 16, because its loop condition is "the DW3000 still asserts IRQ" and an enabled-but-uncleared status bit would otherwise spin forever *inside an interrupt*.
- **Adding a peripheral to I2C0:** Add the node under `&i2c0` in `nRF52833_tag.dts`; the bus is already enabled with the correct pins.
- **Battery via the nPM1304 (there is no fuel gauge):** the BQ274xx is gone. The PMIC's charger block (`npm1304_charger`, `<zephyr/drivers/sensor/npm13xx_charger.h>`) exposes the **sensor API**: `sensor_sample_fetch(fg)` then `SENSOR_CHAN_GAUGE_VOLTAGE` (mV = `val1 * 1000 + val2 / 1000`) and `SENSOR_CHAN_GAUGE_AVG_CURRENT` (`val1` A + `val2` µA). There is **no SoC channel** — `batt_read_soc()` maps the resting voltage through `lipo_mv_to_pct()`, which is ±10 pp in the 3700–3850 mV plateau; treat it as an estimate, not a gauge. While VBUS is present (`SENSOR_ATTR_NPM13XX_CHARGER_VBUS_PRESENT`, no fetch needed) the terminal voltage is charger-driven, so `batt_read_soc()` returns `-EBUSY` and `batt_soc_cached()` reports `0xFF` rather than a lie — `0xFF` is also the POS-frame `UWB_FRAME_POS_SOC_CONNECTED` sentinel, and the two definitions must be changed together. `charging-enable` in the DTS is what actually switches the charger on; without it the battery current reads 0 mA on VBUS. `thermistor-ohms = <0>` disables the NTC because the pad is not on the PCB — a hardware constraint, not a missing setting. A **60 s** timer → workqueue samples SoC and, **only while BLE is disconnected**, accumulates current into the idle window (it was 5 s, which woke the MCU twelve times a minute for an I²C transaction to read a quantity that moves over hours; the window accumulates per *sample*, not per second, so its min/mean/max are unchanged and only the reported `n` gets smaller) (a live connection adds the BLE radio's draw and would skew the field estimate); read it with `pwr idle` after reconnecting.
- **Motion → ranging cadence:** `motion.c` programs the LIS2HH12 activity engine (FS 2g, **10 Hz**, `ACT_THS`=8 ≈ 125 mg, **`ACT_DUR`=6 ≈ 4.8 s**) and routes `int1_inact` to P0.28. **`ACT_DUR` is tied to the ODR and must move with it: its LSB is `8 / ODR` seconds.** At 50 Hz the LSB was 0.16 s and 31 gave ~5.0 s; at 10 Hz the LSB is 0.80 s, so the same window needs 6. Dropping the ODR (~180 µA → ~50 µA) while leaving `ACT_DUR` at 31 silently stretches the inactivity window to ~24.8 s — the tag keeps ranging at the FAST cadence for 25 s after it stops moving, which is the opposite of the intent and costs more than the ODR change saves. `ACT_THS` is unaffected (LSB = FS/128, ODR-independent). INT1 is an *inactivity* status with active-high polarity, so the pin is **HIGH while still, LOW while moving** — `ACCEL_INT_MOVING_LEVEL` is 0 (hardware-verified; flip it if the cadence inverts). The GPIO handler calls `uwb_set_moving()` → `uwb_net_set_moving()` (the **raw** state — `uwb_net_tier_filter()` in `uwb_net.c` owns the FAST/SLOW/IDLE hysteresis now, and it needs the edge rather than a conclusion drawn from it) plus `uwb_net_runner_wake()` so a motion edge does not wait out a multi-second skip. The pin is also sampled at init so the tier is right before the first edge. The accelerometer has no DTS node; `lis2hh12_if.c` binds ST's register-map driver to `i2c0` by hand at address 0x1E.
- **Button UI:** `tag_ui.c` runs its own thread; the ISR debounces (30 ms) and pushes **both** press and release edges (`struct btn_ev {t_ms, pressed}`) into an 8-slot msgq. Two presses within `DOUBLE_MS` (350 ms) = double press → `tag_alert_raise()`; held with no release for `LONG_MS` (3000 ms) = long press → `tag_alert_cancel()`, firing at the 3 s mark while still held (not on release), so a bounded wait on the queue is used rather than blocking for the release edge; otherwise single press → `ble_log_adv_window()` (the 60 s advertising window — this is the *only* routine way to make the tag discoverable) plus battery colour on the LED and `BATT:`/`I:` over NUS for 5 s. Gestures are decided from the timestamps, not from arrival order, because the thread can be descheduled while presses queue — multi-edge queuing (since Task 8 of the alert work) makes this more true, not less, since a release can now also be sitting in the queue mid-gesture. Releases seen while a gesture is being resolved are consumed, never mistaken for a fresh press.
- **Watchdog:** `wdt.c` uses Zephyr `task_wdt` with a 10 s timeout, armed *before* DW3000 bring-up and fed only after a successful boot (feeder thread, 3.3 s period). The nRF52833 WDT **cannot be stopped once started**, so any new long blocking operation on the feeder's path must stay well under 10 s or arm its own channel.
- **NVS access:** all persistence goes through `storage.c` (`storage_read/write/delete(id, ...)`) over the DTS `storage_partition`; ids in use are 1 (cal record), 2 (NFC name), 3 (alert epoch/active, `src/tag_alert.c`), and 4 (anchor/tag height for the 3D range model, `src/pos_cfg.c`). Do not open a second NVS instance. The id list in `src/storage.h` is the registry — add to it when you claim one.
- **NFC T4T:** `nfc_tag_init()` emulates a T4T tag holding a **text record with the tag name** (not the old URI), hand-encoded in `encode_name()` — NLEN (big-endian) + `0xD1 0x01 <len> 'T' 0x02 'e' 'n' <name>`, name ≤32 chars so the short-record form always fits. A phone write parses the incoming NDEF, updates the name and persists it to NVS. The `NFC_T4T_EVENT_NDEF_UPDATED` callback runs in the nrfxlib NFC thread (not ISR) — `ble_log_send()` is safe from it. The NFCT node must be enabled in the board DTS (`&nfct { status = "okay"; }`) for `HAS_HW_NRF_NFCT`, which `NFC_PLATFORM` and `NRFX_NFCT` need to build.
- **Dynamic anchor selection (proto 7, passive):** the tag no longer transmits any DISCOVERY (`0xE2`/`0xE4` are gone from the TWR path; the codec stays byte-identical with ANCLA). `anchor_tab` (up to 8, EMA of the tag's own RX level of each ABCN, eviction after `ANCHOR_TAB_EVICT_MISSES` rounds unheard) is fed by the ABCNs heard in the superframe's ABCN region. A **discovery superframe** is decided BEFORE the beacon RX in `runner_fn()` (`want_discover`): not scanning, not a BLINK cell, coverage-ladder rung < `SCAN_QUIET_RUNG`, and either `ctx.state == UWB_ST_DISCOVER` (just joined or retrying) or `UWB_ST_RANGING` with `uwb_sweep_gate_rediscover_due()`. On it the RX loop does not stop at the first sync frame: it keeps receiving until `T_CAP_START_MS` after the superframe start, feeding `anchor_tab_heard()` (hop + level read from the CIA diagnostics right after each RX, CIADONE rule) between `anchor_tab_round_begin()` and `discovery_round_end()`; the round then calls `uwb_sweep_gate_discovered()` (the latch fix: the gate's count is refreshed by every round) and, when the FSM asks `UWB_ACT_RUN_DISCOVER`, `UWB_EV_DISCOVERED` goes to it. A superframe with no sync frame does not close a round (it would age every anchor out). In the sweep branch a still-due gate just skips the cycle (discovery already owned it). `anchor_sweep()` ranges the `anchor_tab_select()` set via the multi-poll.
- **The discover-vs-sweep decision is `struct uwb_sweep_gate` in `uwb_net.c`, host-tested, and it must stay there — inline in the runner it LATCHED the tag out of ranging permanently.** The requirement was known and written down ("`last_sweep_n` must be primed to the discovery count after the first discovery"), but it was implemented at only *one* of the two places that run discovery: the `UWB_ST_DISCOVER` round primed it, and the `UWB_ST_RANGING` round — the one that replaces a sweep — did not. So a single sweep that came back short (every anchor power-cycled, say) left the count short, and from then on: re-discovery every superframe, therefore no sweep, therefore no `UWB_EV_SWEPT`, therefore no fall back to `UWB_ST_DISCOVER`, therefore no way to reach the one call site that primed the count. `UWB_ST_RANGING` became a terminal state and only a tag reboot cleared it. **Bench signature, and it is deliberately misleading: three anchors log `verdict:"sent"` for 100 % of DISCOVERY rounds with sequence numbers unbroken, and `wave:0` — not one `0xE0` poll — for minutes on end.** It reads as "an anchor stopped answering discovery"; it is the tag never asking. The anchor pool also never invalidates an entry, so the tag keeps reporting three anchors while emitting no fix at all. The gate's threshold is `UWB_NET_MIN_ANCHORS`, the same symbol the FSM compares `n_anchors` against — the private `ANCHOR_SELECT_MIN` copy is gone, because a second copy of "3" is what let the gate and the FSM disagree about whether the tag was making progress. Regression test: `test_sweep_gate_recovers_after_short_sweep()` in `tests/uwb_net/`.
- **The FAST tier's `listen_skip` default is 1, deliberately not the design's 25.** At 25 the tag emitted keepalives and no position fixes at all (bench-observed): `UWB_NET_LEASE_SF` is 50 superframes renewed at half that, i.e. exactly 25, so a skip of 25 puts every renewal precisely on its own deadline and any jitter or single missed re-sync costs the seat — the participations then go to JOIN/GRANT/keepalive instead of ranging. FAST is the moving-and-active tier, where the fix rate is the point and the power saving is not. SLOW (75) and IDLE (300) keep the design values and are still clamped to `UWB_LISTEN_SKIP_CAP` on read. `pwr tier def` restores this, not the design table.
- **Superframe layout and `T_CAP_START_MS` (proto 7, TWR cell).** GW beacon, ABCN region, CAP (4 mini-slots), tag slots. **(Updated 2026-12-20, plan 4: `T_ABCN_MS` = 24 = ceil(`ABCN_REGION_END_UUS` 22740 x 1.025641 / 1000), region = 2000 + 16 x 1220 uus + the GDL slot 16; `T_CAP_START_MS` = 27, `T_CFP_START_MS` = 36; the 18 / 21 / 30 and 930 / 16880 figures below are plan-3 history; the copies live in `src/sf_sync.h` and `tests/abcn_pin` pins them against ANCLA `abcn_sched.h`. JOIN / KEEPALIVE / ALERT now go at an ABSOLUTE mini-slot instant `uwb_radio_tx_cap()` and are skipped and counted (`CL`) when > 1 ms late; `wait_cap_start()` is gone.)** `T_ABCN_MS` = 18 = ceil(`ABCN_REGION_END_UUS` 16880 x 1.025641 / 1000), copied from ANCLA `src/abcn_sched.h` (2000 + 16 x 930 uus; `BUILD_ASSERT` in the runner). `T_CAP_START_MS` = `T_BEACON_MS + T_GUARD_MS + T_ABCN_MS` (21) is the ONE sum used for JOIN / KEEPALIVE / ALERT (`wait_cap_start()`, strict sleep) and, through `T_CFP_START_MS`, for the slot start; `T_SLOT_MS` is 8 (was 24 for the sequential sweep). A BLINK cell has no ABCN region: it uses `T_CAP_START_BLINK_MS` / `T_CFP_START_BLINK_MS` (the old 3 ms / 12 ms), so every BLINK and CONFIG_SET-window offset is unchanged. All offsets are measured from the superframe START: `bcn_rx_ms` is `sf_sync_start_ms()` of the sync frame (rx time minus the ABCN's announced offset, ms-rounded), `sf0_ms` in the runner. The ms clock reads the end of the frame, not its RMARKER, so an ABCN (longer) syncs up to ~0.5 ms later than a beacon: inside the +/-1 ms the plan allows.
- **Sync from any ABCN, and the narrow window.** The RX loop accepts the FIRST frame `sf_sync_classify()` accepts (0xE5 with its slot map, or an ABCN: `proto_ver` = `UWB_NET_PROTO_VER`, `in_map` false, so the tag keeps its sync and its lease but does not range that superframe; its `frame_counter` is the parent's). The current source (`sync_src`, `ab` shows it) is replaced when `sf_sync_better()` says so; two consecutive no-sync superframes forget it. In a narrow window the END is stretched by `ceil(offset_us/1000) + ABCN_AIR_MS + T_GUARD_MS` of the current source (start unchanged, so an earlier, better source is still heard); full-window deadline is `T_SUPERFRAME_MS + T_BEACON_MS + T_ABCN_MS`. `beacon_rx_ts40` (BLINK TX) is moved back by the offset. Re-arm gaps between consecutive ABCN slots (0.93 ms) are the same hazard the old fixed-slice discovery loop had: the loop arms for the full remaining time and re-arms only after consuming a frame; whether back-to-back slots survive the re-arm is NOT measured. Known gap: an ABCN-synced tag never gets `in_map` from a beacon, so after `UWB_NET_SCHED_GAP_MAX` superframes the FSM drops it to SCAN until the deterministic-slot logic (spec §5.9) exists.
- **BLE message queue budget:** `ss_twr_msgq` has **8** slots (K_NO_WAIT — overflow is silent). It was briefly 16 with an explicit `len` byte on each slot, for the raw-range debug log's one binary record per sweep (see the removed `pos_dbg` entry below); both reverted with that log's removal on 2026-08-30. A full sweep of 4 anchors produces at most 4 ranging messages + 1 position = 5 slots; stay well under the depth. Command *replies* should use `ble_log_send()` directly rather than `twr_log()`: replies run on the BT RX thread, and `twr_log()` drops silently when the queue is busy with sweep traffic. Do not add per-anchor diagnostic lines during sweep — they consume slots and can starve the `P:` position output.
- **Position output:** `position_publish7(pos, used, range_mm, n_used, src, flags, dl)` in `uwb_ss_initiator.c` formats and enqueues `P:x.xx,y.yy\n` via `twr_log()` (`P:RAW` in RAW) and transmits a POS7 (`0xF3`, 37 B, `twr_pos_build()`) addressed to the reporting anchor (`dest` = `used[0]`); the tag no longer emits `0xEA` (the gateway still accepts it). Fields: `fix_cnt` (uint16 counter), x/y/residual in mm, `batt_soc_cached()`, flags MOVING/ALERT/RAW, `anchors[]` = answered anchors in poll order padded `0xFFFF`, `moving_p`/`static_p` = `moving_sf*2`/`static_sf*2` (100 ms units), `act_seq`. **RAW** (`mp raw on`, not persistent): published with >= 3 answered anchors and no solve; `anchors[]` is the POLLED list in poll order and `range_mm[i]` is index-aligned (`MPOLL_RANGE_NONE` for a silent anchor), `dest` = the first anchor that answered. It takes no `uwb_radio_owner` claim (the runner already owns the radio in its slot) and forces IDLE before the immediate TX. Called from `uwb_net_runner.c` after a successful `pos_solve()` (>= 3 anchors answered, converged). `pos_solve()` is timed with `k_cycle_get_32()` into `mpoll_stats`.
- **Position filtering / EKF (implemented, host-tested, NOT run on hardware):** `spec/2026-08-22-position-filtering-design.md`. Landed: `pos_cfg.c` (dz, NVS id 4, `pos z`), `pos_solver.c` rewritten to Gauss-Newton on the 3D model with studentized outlier rejection, `pos_ekf.c`, `pos_dbg.c`, and the runner integration in `uwb_net_runner.c`. **Four things about it are counter-intuitive enough to re-derive wrongly:** (1) **`det(JᵀJ)` does NOT detect collinear anchors** — off the anchor line the direction cosines still fan out, so the normal matrix stays well conditioned while two mirror solutions of identical residual exist; measured, collinear geometry reaches det 2.23 against a legitimate-room *minimum* of 1.89. Degeneracy is therefore tested as anchor spread (largest twice-triangle-area, floor 0.5 m²). This became load-bearing when the runner started seeding every solve from the filter: the old test passed only because the *cold-start seed* happens to land on the anchor line. (2) **Convergence is gated on `||Jᵀr|| < 5 mm`, not on the line search** — a stalled line search is not a stationary point, and treating it as one let `pos_solve()` hand the caller's own seed back as a fix with up to 113 m of residual. A large *residual* is fine and is the caller's signal; a large *gradient* means the ranges were never fitted. (3) **Outlier residuals are leverage-corrected** (`/sqrt(1 − h_ii)`) before thresholding, because least squares absorbs ~half a single bad range by moving the fix; the naive RMS-ratio test dropped a good anchor on 3.8 % of clean fixes while catching only 79 % of 1 m NLOS. Now 0.057 % / 95 %. (4) **`σ = 0.12 m` (`POS_RANGE_SIGMA_M`) is an assumption, not a measurement**, and both the outlier threshold and the EKF's `R` hang off it — the `dbg` capture campaign is what settles it. **Publishing criteria are unchanged on purpose** (≥3 anchors + converged solve); the filter changes the value, not when a fix is emitted, so this cannot emit more bad fixes than the code it replaced. `residual_m` stays the *snapshot's* — it measures range consistency, not filter confidence.
- **Position filtering — the reasoning behind the design:** `spec/2026-08-22-position-filtering-design.md`. `pos_solve()` jumps by >1 m for a barely-moving tag, and the causes are estimator bugs, not noise — read the design before touching the positioning path. Summary: (1) **there is no z anywhere** — `struct pos_meas` is `{x, y, range_m}` and the E1 response carries only X/Y, so a *slant* range from a ceiling anchor is fed into a planar equation; the resulting circle inconsistency creates a flat LS minimum that the solution slides along, which *is* the jump symptom. (2) The linearization subtracts anchor index 0, so anchor 0's error enters every row **and** a re-rank of `selected[]` changes which anchor is the reference — the estimator changes and the fix jumps with zero motion. (3) No outlier rejection, so one NLOS range (0.3–2 m, positive-only) corrupts the whole fix. Fix order is z model → Gauss-Newton → subset rejection → EKF; filtering before the bias fixes only produces a smooth wrong answer. **The accelerometer cannot do dead reckoning here** — the LIS2HH12 is 3-axis accel only, so yaw is unobservable and body→room rotation is impossible; it is also not streaming (10 Hz activity engine, INT1 edge only). Its role in the EKF is ZUPT + process-noise scheduling + a speed gate, i.e. a *mode discriminator*, which beats an IMM because it measures the mode instead of inferring it. **The MAC ceiling on fix rate is one fix per superframe (~202 ms, ~5 Hz)** — the tag has one CFP slot and a 22 ms sweep in a 24 ms slot; 10 Hz would need a 100 ms superframe and halve tag capacity. The EKF decouples output rate from measurement rate instead: publish `x,y,vx,vy` and let the consumer extrapolate, free. Non-obvious result worth keeping: a **stationary** tag gets *more* precise at a low fix rate (ZUPT ⇒ near-zero process noise ⇒ σ falls as `σ_meas/√N`), so precision and power only conflict while moving.
- **Raw-range BLE debug log (`dbg`) — REMOVED 2026-08-30, per the removal checklist in `spec/2026-08-22-position-filtering-design.md`.** It existed for exactly one purpose — capturing the data needed to tune the Kalman filter (`R`, `σ_a`, gate threshold) offline in Python — and **its capture campaign never ran.** It was removed not because it finished that job but because Phase 3 (TDoA) moved position-solving off the tag entirely: the tag now emits a BLINK and the gateway solves, so there is no longer a tag-side EKF to tune with it. `pos_ekf.c` stays wired into the runner's TWR fallback path (`blink off`) with every constant still at its original assumed value, and is not expected to be tuned now. See the design doc's "Temporary instrumentation" section for the full original design (record formats, the 20-byte NUS limit, quality-byte hazard) if this class of instrumentation is ever needed again for a different purpose.
- **HELP/CANCEL alert (`0xEB`, tag side implemented):** A double press (`tag_ui.c`) calls `tag_alert_raise()`; a long press ≥3 s calls `tag_alert_cancel()`. `tag_alert.c` (NVS id 3, `k_mutex`-guarded) wraps the pure `tag_alert_core.c` state machine — epoch increments only on a genuine new HELP, survives a reset (resumed, not re-raised, so the epoch does not advance across a reboot mid-emergency), and CANCEL keeps the epoch it is cancelling. `uwb_net.c` emits a new `UWB_ACT_SEND_ALERT` from **every** state including `UWB_ST_SCAN` (an unjoined tag is exactly the "no anchor in range" case the feature exists for) and it is deliberately **outside** `UWB_ACT_RANGING_MASK` — an uncalibrated tag must still be able to call for help. Emission rule (`alert_action()` in `uwb_net.c`): in `JOINING`/`DISCOVER`/`RANGING` it fires only on an actual `UWB_EV_BEACON`, never on a miss, because without the beacon the tag does not know where the CAP is; in `SCAN` it fires on both `UWB_EV_BEACON` and `UWB_EV_BEACON_MISS`, since an unjoined tag has no sync to protect and no seat to lose. **Transmit-from-runner rule (same as `position_publish()`):** the frame is built and sent from inside `runner_fn` in `uwb_net_runner.c`, in its own CFP slot or a CAP mini-slot, with **no `uwb_radio_owner` claim** — the runner already owns the radio there — and **no new `wait_event()` caller**; any future radio consumer must go through the existing handover, not add a third one. The execute block sits after JOIN/KEEPALIVE and before `UWB_ACT_RUN_SWEEP`/`UWB_ACT_SLEEP` in `runner_fn`, since the action word is a bitmask evaluated top to bottom and position in the function *is* the priority — an alert must not delay the sweep's slot-start deadline, and must not lose a whole superframe waiting behind `UWB_ACT_SLEEP`. `alert_relay.c` (dedup cache, gradient relay decision, gateway latch FSM) is compiled here too but is currently dead code on the tag — it exists so the anchor/gateway firmware can share the exact same epoch-ordering and dedup logic rather than reimplementing it (see `spec/2026-08-16-uwb-help-alert-design.md` §3/§6). **Anchor/gateway firmware is not implemented in this repo** — see Open Work item 5.
- **Anchor coordinates:** Each anchor stores `anchor_x`, `anchor_y`, `anchor_z` in flash (address `0x1E000`, `flash_record_t` with magic + CRC). Set via anchor console: `set anchor_x <float>`, `set anchor_y <float>`, then `save`. Values are written into E1 ranging response bytes 19–22 (X) and 23–26 (Y) as IEEE 754 float32 LE. Anchors must be non-collinear — if any two share (0,0) or all three are on the same line, `pos_solve` returns false.
- **Multi-tag (validated):** Multiple tags operating simultaneously is implemented and hardware-validated (tested up to 3 tags). Each tag JOINs the gateway, is GRANTed a distinct CFP slot, and ranges **only within its slot** — the TDMA time separation solves RX cross-contamination during ranging by construction (no per-tag frame filtering needed). Two fixes were required: **(1) beacon re-arm loop** (`runner_fn` step 2): `uwb_radio_rx_beacon()` returns on the first frame of ANY type, so with multiple tags another tag's poll/response/keepalive was misread as a beacon miss and `MISS_MAX` in a row bounced the tag to SCAN (`RESCAN miss`). The runner now re-arms RX, discarding non-beacon frames, until the real beacon arrives or the superframe budget elapses. **(2) slot sizing**: `T_SLOT_MS` must be ≥ the measured worst-case sweep (~22 ms 4-anchor, air-time bound at PLEN-1024/850k), so `T_SLOT_MS=24`; the original 15 ms let adjacent 16 ms-spaced slots overlap, causing inter-tag collisions (`n=3`). DISCOVERY (E2/E4) did **not** collide in practice with 3 tags (`DISC n=4` observed consistently), so the previously-feared discovery TX stagger was not the blocker; it may still matter at higher tag counts. **Real capacity ≈ 7 tags** (CFP budget ~180 ms / 25 ms slot spacing), below the protocol hard cap of 11 (`UWB_FRAME_N_CFP` / beacon slot-map). Capacity levers without sacrificing range: PLEN-512 @850k (~9 tags, −3 dB), 3-anchor sweep (~10, no redundancy), or both (~12). The `RESCAN seat`/`RESCAN miss` BLE log is permanent lost-sync telemetry.
- **Power saving — RX duty-cycle (hardware-validated):** Two layers cut consumption from ~66 mA to **~22 mA** (≈64 %). **Layer 1** deep-sleeps the DW3000 (`dw_enter_sleep()`/`dw_wake()` in `uwb_net_runner.c`, gated by `dw_sleep_enabled`, toggled with `pwr sleep on|off`) between activities in SLOW/IDLE tiers (~66→56 mA). **Layer 2 — narrow beacon window** (`beacon_track_core.c`): the open-ended beacon listen kept the receiver on ~91 % of every superframe (`RXon 182/190 ms`, measured via the `pwr rx` instrumentation). The runner now predicts the next beacon from an EMA of the gateway period (~195 ms in the tag's clock, **not** 200 ms — predicting from 200 ms accumulates ~5 ms/superframe of error) and, once `WARMUP_N` clean beacons confirm lock (ACQUIRING→TRACKING), sleeps the radio until just before the prediction and arms only a `±BT_GUARD_MS` (5 ms) window. A miss forces one full-window frame to re-acquire (so a single false miss can never trip `UWB_NET_MISS_MAX`=3 → RESCAN). Result: `RXon` mean ~30 ms (warmup-dominated; the narrow frames themselves are ~5 ms), arrival jitter only ~±0.12 ms once tracking (the tight window also de-jitters the software timestamp path). **Timing is in ms** (`uwb_radio_now_ms()`/`k_uptime`), not k_cycle — the DW3000's hardware timestamp clock stops in SLEEP, so hardware delayed-RX is incompatible with Layer 1; software timing composes cleanly. Tuning constants in `uwb_net_runner.c`: `BT_GUARD_MS`, `BT_WARMUP_N` (8; lowering toward 2 cuts the post-miss warmup penalty since `period_est` is retained across a miss), `BT_EMA_SHIFT`. **Diagnostics:** `pwr rx` reports `RXon mean/max ms`, folded arrival offset min/max µs, and beacon/miss counts; `pwr rxrst` resets the accumulator (use it after the tag locks to measure steady-state only — JOIN/re-discovery skips otherwise inflate the offset). Specs/plans: `spec/2026-06-23-rx-stats-*`, `spec/2026-06-24-narrow-beacon-window-*`, `plan/2026-06-24-narrow-beacon-window.md`. Host tests: `tests/rx_stats/`, `tests/beacon_track/`.
- **Power saving — Layer 3, superframe skipping (implemented, NOT yet measured on hardware).** Layers 1 and 2 above bottom out around 1 mA: a *perfect* 3 ms narrow window every 200 ms is still `3/200 × 66 mA = 990 µA`, four times the 250 µA target, before the MCU, BLE or the accelerometer. Maintaining 200 ms sync continuously is not affordable at any window size, so the tag must **skip whole superframes**. See `spec/2026-08-16-low-power-duty-cycle-design.md` and `plan/2026-08-16-low-power-duty-cycle.md`.
  - **Two cadences that used to be one.** `tier_cadence()` gated `UWB_ACT_RUN_SWEEP` *only*, so the tier setting never touched the dominant costs (beacon RX + `dw_wake()`, paid every superframe regardless of tier). It is replaced by a per-tier `struct uwb_tier_params { listen_skip, range_every }` in `uwb_net.c`: `listen_skip` is superframes slept between beacon re-syncs (where the power is), `range_every` is participations between fixes (where the update rate is). Defaults FAST {25,1}, SLOW {75,1}, IDLE {300,1}; settable at runtime with `pwr tier`.
  - **`UWB_LISTEN_SKIP_CAP` = 25, applied on *read*.** `UWB_NET_LEASE_SF` is 50 superframes and the gateway ages every lease once per superframe whether or not the tag was listening, so a tag sleeping longer than 25 superframes cannot renew. **FAST works against today's gateway; SLOW and IDLE do not.** Lifting the cap is a one-line edit and is gated on the gateway implementing design §7 (the tag declares its skip; the gateway sizes the lease as `max(LEASE_SF, 3 × declared_skip)`; the slot map keeps a sleeping tag's seat). Clamping on read, not on write, is what makes that a one-line edit.
  - **The lease must age by *elapsed* superframes.** `lease_age()` in `uwb_net.c` subtracts `ev->frame_counter - c->frame_counter`, not 1. Decrementing by one per *received* beacon was correct only while the tag participated in every superframe; at `listen_skip = 25` it would renew 25× too late and the tag would lose its seat on the very first skip (visible only as `RESCAN seat`). Pinned by `tests/uwb_net/test_lease_ages_by_elapsed()`.
  - **`beacon_sched_core` and `beacon_track_core` are complementary, not alternatives. Do not merge them.** `beacon_track` runs the ACQUIRING→TRACKING lock on full-window listens; `beacon_sched` then owns the prediction and may skip. The window a skip needs is dominated by the *period-estimate error × skip factor*, and an EMA over consecutive arrivals bottoms out at ~the arrival jitter. A two-point estimate over a baseline of `n` superframes, `P = (t_last − t0)/(fc_last − fc0)`, has error `jitter/n` instead — that 1/n scaling is the whole reason the module exists. The gateway's `frame_counter` supplies the denominator, which is also what makes a long skip self-correcting: every wake validates the estimate against ground truth. Q16.16 fixed point throughout (`CONFIG_FP_SOFTABI`, and this runs per superframe).
  - **`beacon_track` is deliberately not fed across a skip** (`if (eff_skip <= 1)` in `runner_fn`). Its EMA assumes *consecutive* superframes; one skipped window would push its period estimate to thousands of milliseconds. Once `beacon_sched` has a reference, `beacon_track`'s only remaining job is the lock counter. A miss clears both, and the re-lock then happens at skip 1 where the EMA is valid again.
  - **`BSCHED_QUANT_US` (1000) is not in the design.** `k_uptime_get_32()` truncates, so the millisecond clock contributes up to ±1 ms of error to the baseline *difference* — 8× the ±0.12 ms arrival jitter the design's §4.2 accounts for. It is absorbed by the baseline length in every real configuration (a tag running at skip K accumulates span K× faster than it takes observations), but it is why a deep skip planned off a *short* baseline widens: 100 observations at skip 1 (span 99) plans 14 ms for a 300-skip, versus 7 ms off a skip-25 baseline. If a deep skip ever has to work off a short baseline, feed the module microseconds instead of milliseconds.
  - **The runner's sleep is interruptible; the CFP slot wait is not.** `uwb_radio_sleep_until()` waits on a `k_sem` and returns `true` if cut short by `uwb_net_runner_wake()` (called from `uwb_set_moving()` and from `tag_alert_raise()`/`_cancel()`). Without it a motion edge or a HELP press would wait out a whole skip — 60 s at IDLE, which for an emergency button is a defect, not a latency figure. A cut-short sleep abandons the skip and forces one full-window re-sync (`force_full_window`, sticky so a give that lands mid-exchange is not lost when the semaphore is drained at the top of the loop). **`uwb_radio_sleep_until_strict()` is used for the CFP slot start and must stay non-interruptible** — waking early there transmits outside the tag's TDMA slot, which is exactly the inter-tag collision `T_SLOT_MS` was sized to prevent.
  - **Out of coverage (`UWB_ST_SCAN`) now sleeps.** `UWB_ACT_SLEEP` is emitted from `SCAN`, where it means "sleep until the next scheduled probe" rather than "until the next superframe"; the interval comes from `scan_backoff_core` (10 s → 30 s → 2 min → 5 min → 15 min → 30 min). A probe is a full superframe (202 ms × 66 mA = 3.7 µAh), so a fixed 5-minute probe would spend 18 % of the whole budget asking "am I home yet?" — hence the deep back-off, and hence motion-gating it: **any activity edge resets to rung 0**, because a tag leaving or entering a building is always in motion. An active HELP pins rung 0. At rung ≥ 2 discovery is suppressed (`run_discovery()` would broadcast and hold a 15 ms window open for anchors that have been absent for two minutes). The ladder sleep is skipped while the radio is not actually asleep, so the first probe after boot — and every probe under `pwr sleep off` — happens immediately.
  - **Re-discovery is wall-clock, not participation-counted.** `REDISCOVER_INTERVAL_MS` (60 s) replaced `REDISCOVER_INTERVAL_SF` (10): counted in participations it would become ~10 minutes at the IDLE tier, staling the anchor pool exactly where the tag moves least.
  - **State hysteresis** (`uwb_net_tier_filter()`; two states since 2026-11-20, history: it used to be three tiers, FAST → SLOW after `UWB_TIER_HOLD_FAST_MS` 30 s and SLOW → IDLE after a further `UWB_TIER_HOLD_SLOW_MS` 60 s, both constants now removed): promotion to MOVING (`UWB_TIER_FAST`) is immediate; MOVING → STATIC (`UWB_TIER_IDLE`) only `UWB_STATIC_HOLD_MS` (30 s) after the last activity edge; `UWB_TIER_SLOW` is never emitted. Without it a person shifting in a chair flaps the tag into MOVING. Called every superframe, not only on an edge — the demotion is a timeout. The periods of the two states come from the gateway (`CONFIG_SET`), see the 2026-11-20 section.
  - **Diagnostics:** `pwr sched` / `pwr schedrst`, `pwr scan`, `pwr tier`. `pwr rx` remains the primary way to confirm the RX-on duty cycle actually fell.
  - **If ranging breaks after this change set, revert in THIS order — highest suspicion first.** None of it has been run on hardware, and this firmware has a history of inert-looking changes killing DW3000 RX (see the reverted `dwt_isr()` thread-context work under the `dwt_isr()` entry). Bisect by symptom, not by commit order:
    1. **`CONFIG_PM_DEVICE_RUNTIME=y` (`prj.conf`) + `zephyr,pm-device-runtime-auto` on `&spi3`/`&i2c0` (board DTS).** The riskiest change by a wide margin and the cheapest to undo — four lines. The reasoning that `&spi1` is untouched is that `pm_device_runtime_get()` is a no-op on a device without runtime PM enabled; that is believed, not verified. **Symptom: `P:` stops, or ranging works but `n` collapses. Revert this first, before analysing anything else.**
    2. **`beacon_track` suppression across a skip** (`if (eff_skip <= 1)` in `runner_fn`). Rests on the argument that `bt.tracking && !beacon_sched_have_ref()` is unreachable — a miss clears both, a radio handover resets both — so `beacon_track`'s frozen `period_est` is never used to aim a window. If that is wrong, the runner aims a narrow window off a stale `bt.last_beacon_ms`. **Symptom: repeated `RESCAN miss` starting right after the first successful skip** (not at boot, not immediately — that timing is the tell).
    3. **`UWB_ST_SCAN` now emits `UWB_ACT_SLEEP` unconditionally**, so the radio deep-sleeps on every failed probe. `dw_enter_sleep()`/`dw_wake()` has only ever been exercised at the every-superframe rate; if it is less reliable at a 30-minute duty cycle, an out-of-coverage tag never comes back. **Symptom: tag goes silent out of coverage and does not rejoin when the gateway returns, but recovers on a reset.** Test with `pwr sleep off`, which bypasses the sleep and makes every probe immediate.
    4. **Interruptible `uwb_radio_sleep_until()`.** `uwb_radio_sleep_until_strict()` must remain on the CFP slot wait; if the two were ever transposed the tag would transmit outside its TDMA slot. **Symptom: inter-tag collisions, `n=3` with multiple tags — the exact failure `T_SLOT_MS=24` was sized to prevent**, so it will look like a slot-sizing regression rather than a sleep bug.
    5. **`lease_age()`**. Correct as reasoned and host-tested, but it is the only change that depends on the *gateway's* aging behaviour matching the assumption. **Symptom: `RESCAN seat` (not `RESCAN miss`) at a rate that scales with `listen_skip`.**
    Fastest global bisect: `pwr tier f 1 1` forces `listen_skip = 1`, which makes items 2, 3 and 5 unreachable. If the fault survives that, it is item 1 or item 4.
- **DW3000 ownership:** `src/uwb_radio_owner.c` exists to enforce a single-claimant PHY-state handover contract — `dwt_setrxaftertxdelay`/`dwt_setrxtimeout`/`dwt_setpreambledetecttimeout`/`dwt_settxantennadelay`/`dwt_setrxantennadelay` are shared, mutable DW3000 state, and two threads driving them concurrently corrupts ranging. It is correct only while exactly one thread drives the radio at a time, enforced by explicit handover: the runner offers the radio once per superframe at the top of `runner_fn`, leaving it awake and idle; a claimant (calibration, or `do_one_range_anchor()`) claims it for its work. **Historically this module also protected `wait_event()`'s shared IRQ line and `irq_sem` (`src/uwb_ss_initiator.c`) between the runner and the calibration thread** — it opens with `k_sem_reset()` and closes with a global `port_DisableEXT_IRQ()`, destructive under concurrency. After the `cal_run.c` rewrite, calibration no longer calls `wait_event()` at all — it polls `SYS_STATUS_LO` directly and never enables the DW3000 IRQ. That `wait_event()`/`irq_sem` sharing now applies only between the runner and `do_one_range_anchor()` (production ranging), not calibration; the PHY-state handover contract above is the reason this module is still needed. The handover is a mutex (`lock`) plus a condition variable (`cv`) over `enum owner_state { OWNER_IDLE, OWNER_REQUESTED, OWNER_HANDED }`, with every transition made under the mutex. `uwb_radio_yield()` re-checks the claim under the lock and returns without handing over if the claimant withdrew in between — this is what stops the runner being stranded in a `K_FOREVER` wait when a claim times out. `uwb_radio_release()` is a no-op unless a handover is actually outstanding, so a stray release cannot make a later `uwb_radio_yield()` return early and put two threads on the radio. `uwb_radio_request()` fails immediately if a claim is already in flight — single claimant thread at a time is a documented contract, not a guarantee the module enforces by queueing. Known residual: a claimant that dies without calling `uwb_radio_release()` still parks the runner in `K_FOREVER` with no diagnostic. `uwb_radio_yield()` returns `bool` — true only if the radio really changed hands; the runner's reacquire (including `beacon_track_reset()`, worth `BT_WARMUP_N`=8 superframes of full-window RX) runs only then. **PHY-state contract:** that reacquire restores only `dwt_setrxaftertxdelay`, `dwt_setrxtimeout`, `dwt_setpreambledetecttimeout`, `dwt_settxantennadelay`, `dwt_setrxantennadelay`; a claimant that changes anything else (`dwt_configure`, `dwt_configuretxrf`, `dwt_setcallbacks`, frame filtering, PAN/short address) must restore it before releasing or runner RX silently dies. Every `dwt_forcetrxoff()` at a handover point is followed by `dwt_writesysstatuslo(SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)` — an abort can leave RX-error bits set, and the *other* thread's first `wait_event()` would dispatch them as a spurious `EVT_RXERR`. **Any new radio consumer must go through this handover, not add a third caller of `wait_event()`.** A mutex alone would not work — the runner sleeps inside its own loop. Host test: `tests/uwb_radio_owner/` compiles the real module against a pthread shim for `k_mutex`/`k_condvar` (`shim/zephyr/kernel.h`) and runs two threads against it — Zephyr's `native_sim`/`unit_testing` are POSIX-arch boards and do **not** configure on Windows.
- **UWB antenna delay (calibration):** Per-unit, solved on-device and persisted in NVS. Production (`src/cal.c`) only ever *reads* the stored record (`cal_init()` at boot, `cal_is_valid()`/`cal_get_ant_dly()` to gate and configure ranging, `cal status` over BLE) — it can never start, clear, or overwrite a calibration. All of that lives in the calibration image only, in `src/cal_run.c`/`src/cal_run_math.c` — see "Calibration Build Image" below and `docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md` for the full rationale (a rewrite, not a fix, after two separate unresolved corruptions in the previous interrupt-driven engine; see Open Work item 1). `TX_ANT_DLY = RX_ANT_DLY = 16371` in `src/phy_config.h` is only the factory-reference seed/fallback for an uncalibrated unit or a fresh run's starting point. Values are PHY-dependent (calibrated for `CONFIG_OPTION_07`); `phy_option` in the record invalidates a stored value if the PHY changes. **NVS is mandatory:** without a valid record for the current PHY the ranging thread reports `CAL REQUIRED` and does not range. The gate is enforced in the runner via `uwb_net_gate_actions()` (`src/uwb_net.c`), which clears **`UWB_ACT_RUN_SWEEP` only** when `cal_is_valid()` is false, leaving JOIN/KEEPALIVE/DISCOVER/SLEEP intact. **Calibration deliberately uses the non-addressed WAVE exchange** (`UWB_WAVE_POLL_INIT`/`UWB_WAVE_RESP_INIT`, no anchor id), not the addressed frame `do_one_range_anchor()` uses for the positioning sweep — this is a bench procedure run against a stock Qorvo SS-TWR responder, which has no concept of an anchor id. Do not "unify" the two paths. `cal_run.c` still defines `RX_BUF_LEN 32`; a foreign frame in the post-poll RX window that exceeds that (e.g. a gateway beacon at 39 B incl. FCS) takes the oversized-frame reject path in `cal_range_poll()` — calibrate away from a live network. The operator diagnostic triad is `cal selftest`/`cal last`/`rst`: `cal last` latches the most recent verdict (RAM-only, survives a dropped BLE link but not a reset), so if it reports `CAL none` after a visibly-started run, the tag reset during that run — distinguishing a crash from a merely dropped BLE link, since a genuine drop would still leave a latched verdict to read back after reconnecting.

## Calibration Build Image

**Implemented** — see `spec/2026-08-19-tag-calibration-image-design.md` for the full design. A second firmware image, selected by an `EXTRA_CONF_FILE` overlay, in which the tag never opens the receiver on its own and never deep-sleeps the DW3000: it boots idle and does radio work only when a `cal` command tells it to.

**The cal image is EXT PHR since plan 4 (final review M6): calibration against a stock Qorvo SS-TWR responder no longer works.** `cal.conf` does not touch `CONFIG_TAG_UWB_PHR_EXT` (default y, `prj.conf` y), and `config_options` is the only `dwt_configure()` input for both images, so the cal image transmits and receives with the extended PHR (D3). A stock Qorvo example responder runs the standard PHR and cannot hear the tag (nor the tag it). Everything below that says "stock Qorvo responder" (the non-addressed WAVE `cal <mm>` / `cal probe` without an id, `cal listen` against such a peer) is **history**: the only valid calibration is against an ANCLA anchor (same EXT PHR), with the probe sweep `cal probe <id> <total>` + `cal set <total>` (see "2026-12-19: tag antenna delay calibrated against an ANCLA anchor"). Building the cal image with `CONFIG_TAG_UWB_PHR_EXT=n` would bring the stock responder back, but the result is then measured on a PHY the network does not use.

```powershell
west build -b nRF52833_tag --pristine -d build_cal -- -DEXTRA_CONF_FILE=cal.conf
west flash -d build_cal
```

`cal.conf` sets `CONFIG_TAG_CAL_MODE=y` (the `Kconfig` symbol; this project had no project `Kconfig` before this image) plus `CONFIG_TASK_WDT=n`/`CONFIG_WATCHDOG=n` — a halt during a calibration run must stay halted, not get hidden behind the ~120 ms hardware watchdog fallback. **Never build this together with `debug.conf`**: `debug.conf` sets `CONFIG_ASSERT=y`, and with `dwt_isr()` running in the GPIO ISR, every DW3000 interrupt would then panic the kernel (`k_mutex_lock()`/`spi_transceive()` carry an unconditional `__ASSERT(!arch_is_in_isr(), ...)`) — the `cal <mm>` solve loop goes through `wait_event()` and needs that ISR to work.

What changes vs. production, all behind `#ifdef CONFIG_TAG_CAL_MODE` in `main.c`:

| call | production | cal image |
|---|---|---|
| `uwb_net_runner_start(eui)` | yes | **no** |
| `motion_init()` | yes | **no** |
| `batt_monitor_start()` | yes | **no** |
| `nfc_tag_init()` | yes | **no** |
| `tag_alert_init()` | yes | **no** |
| `tag_ui_init()` | yes | **no** — replaced by `cal_led_init(strip)` |
| `uwb_radio_owner_set_unmanaged()` | no | **yes**, called before `uwb_ss_initiator_start()` |
| `cal_diag_start()` | no | **yes** |
| `ble_log_adv_force(true)` | no | **yes**, called right after `ble_log_init()` |

`tag_wdt_start_boot_guard()`/`tag_wdt_run_feeder()` need no `main.c` guard at all: `wdt.c` already compiles the boot-guard watchdog out under `CONFIG_TASK_WDT=n`, which `cal.conf` sets, so both calls are inert automatically — the same mechanism `debug.conf` already relies on.

**The cal image must force continuous BLE advertising — it has no other way to become visible.** `ble_log_init()` deliberately starts no advertising at boot; the production image's only triggers for the 60 s `ble_log_adv_window()` are a button press (`tag_ui_init()`) and an NFC field (`nfc_tag_init()`), and both are excluded from the cal image. `pwr adv on` doesn't help either — it only arrives over an existing NUS connection. Without `ble_log_adv_force(true)`, the cal image builds and flashes cleanly but never appears in a BLE scan, with no error anywhere to point at.

**Radio ownership without a runner:** `cal_run_run()` (`src/cal_run.c`) opens with `uwb_radio_request(CAL_RUN_RADIO_WAIT)`, and the grant normally comes from the runner reaching `uwb_radio_yield()` once per superframe. With no runner thread in the calibration image, that yield would never come. `uwb_radio_owner_set_unmanaged()` (`src/uwb_radio_owner.{c,h}`) makes `uwb_radio_request()` grant immediately from `OWNER_IDLE` when unmanaged — the single-claimant contract is unaffected. Host-tested in `tests/uwb_radio_owner/`.

**Diagnostics (`src/cal_diag.{c,h}`, cal image only):** `cal` has exactly one valid peer type — its 10-byte, non-addressed poll (`0xE0`/`0xE1`, no anchor id) is silently dropped by an ANCLA anchor's `anchor_respond_wave_poll()`, which requires an 11th byte carrying the anchor id. That gap is why `CALp 100 1`/`CALx 0 0` alone cannot tell "no peer answered" from "the answer arrived outside the window", so `cal_diag.c` adds two on-demand NUS commands, polling `SYS_STATUS_LO` with interrupts fully disabled (like the ANCLA anchor project's `src/ss_initiator.c`) rather than using `wait_event()` — the same polling pattern `cal_run.c`'s calibration engine itself now uses:
- `cal listen [ms]` (default 3000, clamped to 10000) — opens RX with no timeout and tallies every frame that arrives, by count and error. Proves the receive chain end to end (aim it at a gateway beacon). **Reads zero against a stock SS-TWR responder — that is correct, not a fault**: a stock responder is silent until polled.
- `cal probe [n]` — one poll, then RX wide open for 50 ms (≈16× the longest legitimate turnaround), reporting the round-trip in uus plus the response's type byte and length, or an unambiguous "no frame"; for the non-addressed calibration frame (`n` omitted or `n=0`) it additionally reports the clock-offset-corrected distance in mm, using the exact same formula `cal_range_poll()` (`src/cal_run.c`) uses — one clean, isolated sample with none of a `cal <mm>` run's averaging or outlier rejection in the way. `n` in 1..4 is the **wire** anchor id (`1 + anchor_id`, not the console `anchor id`) for the 11-byte addressed poll an ANCLA anchor answers — no distance is computed for that case, since it is not the frame `cal <mm>` uses. `n` above 4 (up to `CAL_MAX_TOTAL_DLY`) is a **permanent diagnostic**, not a leftover: it overrides the antenna delay for this one probe, applied via a fresh `claim_radio()`, letting an operator read back the distance at any specific combined delay without running a full calibration or touching NVS. This is the tool that isolated the mid-claim antenna-delay-reapplication bug `cal_run.c`'s architecture now avoids entirely — see Open Work item 1.

The interrupt-driven engine these bullets used to describe (`do_one_range()`/`wait_event()`) no longer exists — see Open Work item 1 for why, and `docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md` for the replacement.

**Status LED (`src/cal_led.{c,h}`, cal image only):** driven from `cal_set_last_result()` in `cal_run.c` (the single funnel every calibration verdict passes through) — dim green idle/calibrated, dim amber idle/uncalibrated, blue while a run is in progress, green on `CAL OK`, red on `CAL FAIL ...`. `tag_ui.c` is not reused: its LED reports battery SoC, not calibration state.

**Shared WAVE frame bytes (`src/uwb_wave_frame.h`):** the calibration and positioning poll/response byte patterns, previously two independent hand-rolled `static` arrays inside `uwb_ss_initiator.c`, now live in one header as macro initializers plus field offsets, included by `uwb_ss_initiator.c`, `cal_diag.c`, and `cal_run.c` — the same reasoning that keeps `uwb_frame_802_15_4z.c` byte-identical to the anchor's copy. Host-tested in `tests/uwb_wave_frame/` (byte-for-byte against the original literals, plus every offset).

**Verifying on hardware, in order:** (1) sniffer-confirm the cal image transmits nothing until a command arrives; (2) `cal listen` with a gateway on air; (3) `cal probe` and `cal probe <id>`; (4) `cal <mm>`, compared against the production image. **Done, and `cal <mm>` converges** — see Open Work item 1 for the full account, including the bug `cal probe <delay>` (step 3, extended) found along the way.

## Flash Memory Layout

| Region | Start | Size |
|---|---|---|
| MCUBoot | 0x00000000 | 48 KB |
| Image-0 (active) | 0x0000c000 | 220 KB |
| Image-1 (update slot) | 0x00043000 | 220 KB |
| Storage | 0x0007a000 | 24 KB |

## Open Work (user-reported, not yet verified in code)

These are the current objectives on `feat/pos-frame`; they are stated by the maintainer and have **not** been confirmed against the code — investigate before acting.

1. ~~**`cal` DOES NOT WORK.**~~ **RESOLVED — `cal <mm>` converges on hardware.** A second, independent instance of the same *shape* of corruption as item 2 below (a local expected to survive unchanged across ~100 back-to-back interrupt-driven DW3000 exchanges) was found during a later debugging session: the combined antenna-delay local read back as exactly `0` from the very first sample of a fresh run, immune to a rate-dependence experiment (5ms vs 300ms inter-sample gap — no change) and to ruling out the ISR/SPI-mutex hazard, `uwb_radio_owner`, the FP-ABI link issue, `CONFIG_FPU_SHARING`, and `cal.c`'s NVS logic, all reviewed in full. Two unrelated corruptions of the same shape in the same loop, neither ever root-caused, was reason enough to stop patching and rebuild on `cal_diag.c`'s already-proven polling pattern instead — see `docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md`. The calibration engine now lives in `src/cal_run.c`/`src/cal_run_math.c`, never enables the DW3000 IRQ, and shares no state with `uwb_ss_initiator.c`.

   **The rewrite alone was not enough — hardware exposed a second, unrelated bug.** The new engine's first hardware runs reproduced the *same* alternating-error symptom the old one had (`CAL it1 e=-2457mm`, `CAL it2 e=74326mm`, ...), nearly bit-identical across independent runs. That reproducibility across two structurally unrelated implementations was itself the key clue: it ruled out corruption (chaotic by nature) and pointed at something deterministic and external to both engines' software. `cal probe`'s existing single-exchange diagnostic was extended to report the clock-offset-corrected distance for one isolated sample (not just the raw round-trip uus it already printed), and then further extended to accept an explicit antenna-delay override (`cal probe <n>`, `n` > 4) applied via a **fresh** `claim_radio()` rather than the stored value. Manually bisecting several delay values this way (`cal probe 31450` → 1163mm, `cal probe 31500` → ~1000mm, `cal probe 31692` → ~620mm, `cal probe 31720` → 532mm) produced smooth, monotonic, physically sane results at *every* delay tested — proving the ToF formula, the antenna-delay split (`cal_split_dly()`), and the DW3000 register usage were all correct. The bug was narrowed to one specific difference: applying a corrected antenna delay a **second time within an already-active radio claim** (i.e. `cal_run_execute()`'s old between-iterations re-application) behaved completely differently from applying it once, fresh, right after `claim_radio()` — even after three rounds of matching the mid-claim re-application to claim-time state exactly (`dwt_forcetrxoff()`; clearing the sticky RX-timeout/RX-error status bits and re-masking interrupts; re-asserting `dwt_setrxaftertxdelay`/`dwt_setrxtimeout`/`dwt_setpreambledetecttimeout`). Every one of those closed a real, verifiable gap against `claim_radio()`'s own sequence — none changed the symptom. **The exact mechanism was never pinned down at the register level.**

   **The fix was architectural, not a further register-level patch:** `cal_run_execute()` no longer re-applies a corrected antenna delay inside an active claim at all. Each `cal <mm>` invocation now does exactly one fresh-claim pass — apply the seed delay once (right after `cal_run_claim_radio()`, the same proven-good pattern `cal probe` uses), sample, decide. If not converged, the correction is stashed in a RAM-only provisional seed (`cal_run_provisional_total`, never written to NVS) for the *next* `cal <mm>` invocation, instead of being re-applied mid-claim. Convergence that used to happen as up to `CAL_MAX_ITERS` iterations inside one claim now happens as up to `CAL_MAX_ITERS` separate invocations, each its own fresh claim — the operator re-issues `cal <mm>` with the same reference distance until it reports `CAL OK` or `CAL FAIL res`. `cal probe <n>` (`n` > 4, the delay-override diagnostic that found this) is kept as a permanent bench tool, not removed — see the "Diagnostics" entry above. **Confirmed on hardware:** `cal 1000` converged in two invocations to `e=-8mm`, well inside `CAL_ACCEPT_MM`=15, and `CAL OK` stored to NVS.

   **Diagnostics available for any future recurrence:** `cal last` (latched verdict), `rst` (reset cause), `fault` (K_ERR reason + PC + LR + BFAR from a `__noinit` record), `stack` (free-byte high-water marks) — all on-demand, cost nothing until asked.

2. ~~**`cal` crashes the tag**~~ — **root cause found on hardware with a GDB watchpoint: `samples[got++]` in `run_calibration_locked()` writes past the end of a 128-element array.** `samples[]` is followed in BSS by `cal_n_hdr`, `cal_n_big`, then `int_cb` — motion.c's `gpio_callback`. Index 130 lands exactly on `int_cb.node.next`, so a range measurement in millimetres became the `next` pointer of a live node in gpio0's callback list; every subsequent DW3000 interrupt walked it and took a precise BusFault (`K_ERR_ARM_BUS_PRECISE_DATA_BUS`, `BFAR` = the range value) inside `gpio_fire_callbacks()`, halting the system so the ~120 ms hardware watchdog reset the tag. **The GPIO ISR was the victim, not the cause** — three rounds of fixes aimed at it missed for that reason. Fixed by bounding the write (`got < CAL_MAX_SAMPLES`) plus a `BUILD_ASSERT`. **Still open:** the loop counter register held `0xff7e0000` instead of 0..100 at the moment of the overrun, i.e. `CAL_SAMPLES_PER_ITER` was not actually bounding the loop — something is clobbering a callee-saved register on the sampling path. The bound stops the corruption; the register question is unresolved. **Consequence:** a second, unrelated corruption of this same shape resurfaced later (see item 1) and was never root-caused either — two strikes was reason enough to rebuild the calibration engine on a polling primitive that never enables the DW3000 IRQ at all, rather than keep chasing this class of bug. See `docs/superpowers/specs/2026-08-20-cal-image-rewrite-design.md`.
   **How it was found (the method that worked, after several that did not):** `fault`/`rst` narrowed it to a halt+watchdog reset, `addr2line` on the captured PC located the *symptom*, and then `watch int_cb.node.next` in GDB named the *writer* in one shot. When memory is corrupted, go to a data watchpoint early instead of reasoning about who might be at fault.
   **Resolved along the way:** the loop counter register holding `0xff7e0000` was a *consequence* of the overrun, not a separate bug — with the write bounded, `CALp` reports `passes` = exactly 100. **Dead ends, recorded so they are not re-run:** radio-arbitration deadlock (4× timing margin, own `CAL FAIL busy` message); SS-TWR stack overflow (2048→4096 changed nothing; kept anyway for `cal_filtered_mean`'s 1 KB frame); NVS-write radio starvation (`CONFIG_SOC_FLASH_NRF_RADIO_SYNC_MPSL=y`); brownout (`rst` = `dog`); interrupt-stack overflow (`$msp` showed 264 of 2176 bytes used); and **SPI-in-ISR — a real bug, but not this one, and the fix for it had to be reverted for breaking RX** (see the `dwt_isr()` entry under Key Patterns). See the `dwt_isr()` thread-context entry under Key Patterns. Diagnosis chain, for reference: `cal last` → `CAL none` (RAM latch wiped ⇒ reset) → `rst` → `dog` with a sub-2 s return (⇒ a *halt* caught by task_wdt's ~120 ms hardware fallback, not the 10 s channel) → `fault` → `r25` = `K_ERR_ARM_BUS_PRECISE_DATA_BUS`, thread `idle`, PC resolving via `addr2line` into `gpio_fire_callbacks()`. **Awaiting hardware confirmation.** Earlier hypotheses that were investigated and did *not* hold: radio-arbitration deadlock (timing has 4× margin, and it has its own `CAL FAIL busy` message), SS-TWR stack overflow (raising 2048→4096 changed nothing), NVS-write radio starvation (`CONFIG_SOC_FLASH_NRF_RADIO_SYNC_MPSL=y`), and brownout (`rst` = `dog` is a watchdog reset, not a power-on).
   Historical symptom description follows.
   **`cal` completes but the tag drops the NUS link at the end of the run and never reports the verdict.** The peer (a stock Qorvo SS-TWR responder) logs `RESP TX OK` throughout, so the ranging itself works. Leading hypothesis is **stack overflow on the calibration path**: `cal_filtered_mean()` holds 1 KB of locals in a single frame, picolibc is built with `PICOLIBC_DOUBLE_PRINTF_SCANF` so `vsnprintf` is expensive, and every IRQ pushes a 104-byte extended FPU frame onto the thread stack (`-mfpu=fpv4-sp-d16`). `SS_TWR_STACK` was 2048; now 4096. The alternative — the `cal_store()` NVS write starving the radio — is **weakened**: `CONFIG_SOC_FLASH_NRF_RADIO_SYNC_MPSL=y`, so flash operations already run inside MPSL timeslots. Mitigations landed both ways (verdict latched for `cal last`).
   **Confirmed on hardware: the tag takes a fatal error and halts.** `cal last` → `CAL none` (the RAM latch was wiped, so it reset), `cal status` unchanged (it never reaches `cal_store`), `rst` → `dog`, and it returns in under 2 s. Raising `SS_TWR_STACK` to 4096 did **not** fix it, so the fault is not a plain overflow of that thread.
   **Two config facts make this class of bug invisible and must be understood before debugging it:** (1) `CONFIG_RESET_ON_FATAL_ERROR` is **not set**, so a fault does not reboot — `arch_system_halt()` kills interrupts and spins, producing no output at all with `CONFIG_SERIAL=n`/`CONFIG_LOG=n`. (2) `CONFIG_TASK_WDT_HW_FALLBACK=y` with `TASK_WDT_MIN_TIMEOUT=100` + `TASK_WDT_HW_FALLBACK_DELAY=20` arms the **hardware** watchdog at ~**120 ms**, fed from a kernel timer — *not* the 10 s `task_wdt` channel. So a halt is caught in ~120 ms and looks like an instant reboot. `rst` = `dog` + a sub-second return is the signature of a halt, **not** of the 10 s channel expiring.
   **Diagnostics for it:** `fault` reports the K_ERR_* reason, the faulting thread name and the PC from a `__noinit` record that survives the warm reset (`src/wdt.c`); resolve the PC with `arm-zephyr-eabi-addr2line -e build/tag_testting/zephyr/zephyr.elf <pc>`. `stack` reports free-byte high-water marks for the sstwr / runner / bletx threads (needs `CONFIG_INIT_STACKS`). Note `BLE_TX_STACK` is only **512 bytes** for a thread that calls `bt_nus_send()` → `bt_gatt_notify()`, and it drains the burst of diagnostic lines a cal run emits — a live suspect.
   **Hazard found while investigating, not yet proven to fire:** `deca_irq_handler` (`platform/port.c`) runs in **GPIO ISR context** and calls `process_deca_irq()`, which spins `while (port_CheckEXT_IRQ() != 0)`. Any DW3000 status bit that is interrupt-enabled but not cleared by `dwt_isr()` makes that an infinite loop *inside an interrupt* — interrupts blocked, kernel timer starved, hardware watchdog at ~120 ms. `do_one_range()`'s reject paths clear only `RXFCG` and leave other asserted bits set, which is exactly the shape that would trigger it.
   The radio-arbitration layer was investigated and cleared — worst-case runner iteration is ~0.5 s against a 2 s claim, and a claim failure has its own message (`CAL FAIL busy`). Brownout was considered and ruled out: `rst` = `dog` is a watchdog reset, not a power-on.
3. ~~**`UWB_ST_SCAN` never emits `UWB_ACT_SLEEP`**~~ — **closed in code, unverified on hardware.** `UWB_ST_SCAN` now returns `UWB_ACT_SLEEP` on every non-joining event and the runner sleeps for `scan_backoff_next_ms()` (the 10 s → 30 min motion-gated ladder) instead of holding RX open across the whole superframe. See the Layer-3 entry under Key Patterns and `tests/uwb_net/test_scan_sleeps()`.
4. **Current consumption still too high** beyond the ~22 mA reached by the two RX-duty-cycle layers. **Layer 3 (superframe skipping) plus the accelerometer/BLE/housekeeping changes are implemented but NOT measured** — no PPK2 baseline exists yet, so every figure in the design doc is a model, not a measurement. The blocking items are: (a) the §10.1 measurement baseline (total current with the DW3000 in SLEEP, the LDO2 LNA rail during SLEEP, and the LIS2HH12 in power-down); (b) whether the board has a 32.768 kHz crystal or runs the internal RC, which sets the maximum usable `listen_skip`; (c) the anchor's poll-to-response turnaround, for the TWR timing tightening. Design §12 lists these as open questions and the corresponding plan tasks (1, 10, 11) are deliberately not implemented.
5. **Double button press should transmit a UWB help/alert frame.** **Tag side implemented** (`spec/2026-08-16-uwb-help-alert-design.md`, `plan/2026-08-16-uwb-help-alert.md`, Tasks 1-8 done): `0xEB` ALERT frame (`uwb_frame_802_15_4z.c`), `alert_relay.c` (dedup/relay/latch, shared with the anchor), `tag_alert_core.c` + `tag_alert.c` (epoch state, NVS id 3), `UWB_ACT_SEND_ALERT` in `uwb_net.c`, runner TX in `uwb_net_runner.c`, `help on|off` NUS commands (`tag_cmd.c`), and the button long-press/LED rework (`tag_ui.c`). See the "HELP/CANCEL alert" entry under Key Patterns for the mechanics. Summary of the design decisions: one frame type `0xEB` (ALERT, 34 B) with a `state` bit for HELP/CANCEL rather than two types; a per-tag monotonic `epoch` persisted to NVS so a stale in-flight HELP cannot re-latch an alert the user already cancelled; HELP repeats every 10 s indefinitely, CANCEL 6 times; gateway latches per originator EUI and never auto-expires. Tag side: double press raises, long press ≥3 s cancels (fires on the 3 s mark, while still held). **Not yet done: on-device verification** (Task 6/8's Step 4s) — nothing here has been run on hardware yet.
   **A boot in ALERT is by design when a HELP was in force** (hardening T7, 2026-12-18, from the code, no hardware): the persisted record (NVS id 3, `tag_alert_rec`) says `active` from the raise until the bounded CANCEL sequence has been TRANSMITTED, so a reset or battery change in between resumes the HELP at the same epoch (the gateway must see the cancel), and a long-press cancel taken out of coverage (no beacon, no CANCEL frames) is still `active` in flash at the next boot. A record that fails its CRC or has a bad payload is never resumed (epoch kept, inactive; host-tested); a phantom press at boot is NOT proven by the code (debounce and gesture logic read correct). `help` / `help status` over NUS reports `HELP on|off e<epoch>` plus ` boot` when the HELP in force was resumed from NVS rather than raised in this boot: with `boot` the cause is a HELP left behind (cancel it with the 3 s press or `help off`); without it a press in this boot raised it.
   **Anchor-side work (separate firmware, NOT started) — the contract is §6 of that spec.** Anchors accept/validate `0xEB`, deduplicate on `(orig_eui, epoch, state, repeat_seq)` in a 16-entry/30 s cache *before* anything else, log the reception with RSSI, and relay one hop per superframe in a random CAP mini-slot — never in a CFP slot or the beacon window, and never preempting a beacon or a scheduled E1 response. Relay only if `ttl > 0` and `sender_hop > my_hop` (or `my_hop` is unknown). **Anchors do not parse the gateway beacon today**, so there is no learned hop gradient: `hop_to_gw` is a static field added to the anchor's existing flash record at `0x1E000` next to `anchor_x`/`anchor_y`, `0xFF` when unset (which still relays, bounded by TTL and dedup). Because the deployment is single-hop, the relay path never executes in the field — a console override for `hop_to_gw` is **required** so a two-anchor bench can exercise it. The dedup cache, gradient decision and latch ordering belong in the pure `src/alert_relay.c` compiled into **both** firmwares (already written and host-tested in this repo, `tests/alert_relay/`); do not hand-reimplement them on the anchor. Gateway/platform latch + operator dismissal UI is also not started (design §9 decision 4: platform dismissal is a hard requirement since v1 has no remote cancel).
6. **External LNA** — the board fits an **RX-only** LNA and **no PA** (hardware fact, confirmed by the maintainer). `dwt_setlnapamode(DWT_LNA_ENABLE)` is called at init (`src/uwb.c`) and re-applied in `dw_wake()` (`src/uwb_net_runner.c`) — the mode lives in GPIO configuration, which AON and `dwt_restoreconfig()` do **not** restore, so without the second call the front end goes dead on the first deep-sleep cycle and stays dead. **Keep the two call sites identical.** `DWT_PA_ENABLE` is deliberately not set: it would configure a GPIO for a part that is not on the PCB. **Still unverified on hardware** — confirm with a scope on the LNA control pin, or an A/B range test against `pwr sleep off`.
7. **Drop the NUS log output last**, once the above are done, to save battery. Anything that is only reachable through a NUS string (`pwr idle`, `pwr rx`, `cal status`) loses its readout when this lands — plan the replacement telemetry path first. **No longer blocked by item 8** — the raw-range debug log is gone (removed 2026-08-30, its campaign never ran; see item 8 and the Key Patterns entry) — but a replacement telemetry path still needs planning before this can land.

8. **Position precision / EKF — implemented, host-tested, wired into the TWR fallback path; the tuning campaign that was supposed to complete it never ran, and now isn't expected to.** `spec/2026-08-22-position-filtering-design.md`. The reported symptom was >1 m jumps from a barely-moving tag; the design attributed it to three estimator defects (missing z, reference-anchor linearization, no outlier rejection) rather than to noise, and put the filter *after* those fixes. Steps 1–3 and 5 landed (`pos_cfg.c`; the `pos_solver.c` Gauss-Newton rewrite; `pos_ekf.c`, pure and host-tested in `tests/pos_ekf/`; and the runner integration) and are unchanged. `pos_dbg.c` (step 4, the raw-range capture log) was written but its campaign never ran, and it was **removed 2026-08-30** — not because it finished its job, but because Phase 3 (TDoA, see the new top-level section below) moved position-solving off the tag entirely, so tuning the tag's own EKF against captured ranges is no longer the direction (see "TDoA migration" near the top of this file). Steps 6 (per-range weighting from DW3000 diagnostics) and 7 (publishing `vx,vy`) inherit the same status: not started, and now unlikely to be, for the same reason. `pos_ekf.c` still runs whenever a tag is in `blink off` (TWR) mode, with every constant at its original assumed value — it works, it just was never tuned with real data.
   **One decision still open, one closed, both now secondary to the TDoA migration.** (a) **FAST `listen_skip` must go 25 → 1** for the filter to have any authority while walking; at the current 5 s fix interval the CV prediction has σ ≈ 12.5 m, the Kalman gain saturates and the EKF degenerates into the raw LS it was meant to fix. **Deliberately left at 25 at the maintainer's direction** — so in TWR mode the filter is correct but has little authority while walking. (b) The requested **0.1 s fix interval is not reachable** on the TWR MAC — see the MAC ceiling in the Key Patterns entry — which is itself part of why the project moved to TDoA rather than continuing to optimize TWR's fix rate.
