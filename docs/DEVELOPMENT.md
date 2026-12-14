# 1.1.4 development record · 14 December 2026

**Experimental.** EliAnt's v1.1.3 remains in the installer. No new vehicle results yet.
This record supplements [NOTES.md](NOTES.md). The differences below apply to
the development source on `fix/tester-feedback-v1.1.4`.

## Evidence reviewed

- Reviewed the history back to 7043c55, including the separate 316ac8f rebuild,
  installer, launcher, uninstall and diagnostics. Main was 00201a1. Its bundled
  cpnav has MD5 97dd2db50327b2033b07007247778278. The only initial branch
  change was f9a0d970002aace67b4deb214d3c599efd8e30fe in src/cpnav.c.
- [JaNeinHub #2](https://github.com/eliant-code/sync3-carplay-cluster/issues/2),
  [test archive](https://github.com/user-attachments/files/35916065/eliant-attachments.zip),
  [separate display video](https://github.com/user-attachments/assets/00126ac9-5d5c-4a17-9f70-a5038439400a)
  and [#3](https://github.com/eliant-code/sync3-carplay-cluster/issues/3).
  No issue comments or private route logs were available. The archive contains
  patches, variant table, display scripts and emulator tools. Sampled normal
  and close-up video frames agree with the reported missing icons at unsupported
  angles. JaNeinHub tested a separately patched v1.1.3 binary on the Fiesta,
  including a send every 250 ms. That car test did not exercise the new loop.
- No Ford service binaries, previous local work directories or captured PPS
  timelines were present. Driver findings and service addresses below come
  from those reports and EliAnt's notes. I could not independently compare
  Ford's binaries. Only 21194 and 23188 are reported to share the faulty driver.

## Which turn can we show?

Issue #3 describes the driver advancing two bytes per list element regardless of
decimal width. Individual Index is intact. No other full **current** index was
found in the source history, available SDK, issue materials or recordings.
The latest guidance_maneuver can point several turns ahead. A cache miss can
mean late startup, loss, eviction or a delayed update. Neither highest Index
minus four nor a distance increase identifies the current turn. ManeuverState
changes, if present, are logged for investigation.

77a384e and ae4c68c use the following conservative interpretation in
`current_index` and `man_lookup`.

1. Require a well-formed list. Zero is unique. Any multi-digit token in the
   same list excludes the reported all-single-digit formatter for that read.
2. Otherwise intersect the possible decimal prefixes with the remaining
   zero-based index range. For example, 1 could mean 1, 10–19, 100–199, etc.
   The lower bound is the least index still possible from previous observations
   in this route. The upper bound is the reported count, or the uint16 range
   if unavailable. Do not count a missing cache entry as an eliminated choice.
   Reject single-digit selections if fresh objects contradict the count.
3. Require a unique result and a fresh matching cache entry. With count 11,
   after 9, [1] resolves to 10. With count 35, [1,1] after 9 remains ambiguous.
   After an explicit 99, [1] with count 101 resolves to 100. The ring still
   checks the full index across wrap. A list containing [12,13] selects 12.
4. Use receipt sequence numbers instead of second-resolution ages. On a
   detected route change drop objects through the previous guidance snapshot,
   including a turn used during that poll. A host test caught the latter race
   when a new destination reused index 0. Also reset on a return to index 0
   after progress. Deleting the manoeuvre object invalidates the cache.
5. Keep logical trip accounting separate from GAL activation. Wait for a
   known turn before activating. Clear a lost instruction with a blank next
   street and GAL INACTIVE (zero, per the v2/v3 vehicle observations). Retry
   a failed INACTIVE before reactivation. Preserve arrival hold and leg
   accounting. A successful queue send cannot confirm physical clearing.

**Limits and choices.** This assumes the count describes the whole route,
zero-based indices do not decrease within a route, and the list formatter is
consistent within each snapshot. These are working assumptions, not a new
protocol guarantee. Unmarked route changes and independent PPS object timing
remain risks. The narrower cutoff can discard legitimate early updates.
A transient drop now clears the arrow immediately even inside the existing
ten-second trip grace period. This can flicker or require fresh data to resume.
The approach trades coverage for correctness. It can suppress most of a long
route, including early single-digit turns, even on an unaffected build.
A missing count can also suppress nonzero single-digit turns on a short route.
This is containment of #3, not complete reconstruction. Do not release until
coverage and clearing have been measured. A time-aligned sequence of both
PPS objects and the actual next instruction is needed to evaluate less
conservative alternatives.

## Symbols, timing and RAM

f9a0d97 matches JaNeinHub's seven-direction rounding, including the type 19
U-turn. Exactly ±180° maps to 0x60 for right-hand traffic and 0xA0 for
left-hand traffic. Near-back angles retain their side. Missing angles on
numbered exits give direction zero. Types 6 and 7 keep Ford's entry/exit
behaviour. Unsigned 65438 becomes −98°, then 0x40. Physical Australian
compatibility remains open.

e6d180c adds side, angle, angle presence and close-up checks to the initial
index/type/distance/display/units comparisons. Only successful sends advance
the symbol snapshot. A changed name or turn that fails to send triggers a
clear to avoid mixed instructions. Failed distance sends retry on the next
poll. Refresh remains once per wall-clock second for symbols and destination
distance/time, every four seconds for the next street, once on arrival for
destination details. Active polls sleep 100 ms, idle polls 250 ms. Actual
intervals include synchronous reads and sends. No new worker or message queue
was added. An unresponsive service can still delay guidance.

With logging enabled, successful unchanged symbol refreshes are silent.
Distance-only changes are sampled at most once per monotonic second. Turn,
unit, close-up, recovery and error events bypass that limit. Symbol samples
include monotonic time and encoded view. One previous generation is retained
at .1, rotating at 500,000 bytes per file plus the crossing line. Rename
failure falls back to truncation. The old '-' option still disables logging.
The status stick retrieves installed_mod_log.1.txt and installed_mod_log.txt.
The boot line may have aged out of both. The logs and PPS snapshots contain
location data. Redact before sharing.

## Remaining engineering questions

- **Cold start.** FMods can launch after indices 0–4 were published. The
  first delta read retains only 4. JaNeinHub confirmed a replug can resend
  the batch. The supplied sysroot's ado_pcm/ipod_devctl.h covers audio, with
  no guidance control API. Issue #2 traces guidance_start/stop to iap2_msg
  commands 0x2707/0x2708 and describes libipod's _IO_MSG subtype 0x10.
  The mm-ipod resource path, connection setup, subtype handler, payload
  layout, resend effect and impact on CarPlay remain unverified. Next inspect
  the matching mm-ipod executable, configuration, libipod.so.1 and
  ipod-drvr-iap2.so together. Trace dispatch before any isolated parked test.
  No control payload, subscription restart or startup-script change was added.
- **Hybrid.** 4a3fd9d checks the installed non-PIE ARM ELF once, using a
  temporary allocation of about 611 KB. src/ps_layout.h requires exact size,
  POSIX cksum and a defined gClusterInfo dynamic object in writable allocated
  storage covering the field. A symbol alone cannot establish the offset.
  The original 610796 / 1049643778 file uses 0x198620 and 21194's
  610620 / 281817400 uses 0x198570. Both reportedly store 16 bytes at +0x848.
  Unknown layouts skip the override, even if previously functional by chance.
  Checksum identifies a build, without authenticating it. The live CarPlay
  validation, fresh read on restore and saved fallback remain. Failed restores
  are retried after five seconds while running. Verify actual symbol sizes,
  service PID lifetime and the installed file on both cars. No other feature
  relies on these addresses.
- **Unexpected exit.** A fresh process loses the override ownership flag,
  original validation and saved status. A host reset of those variables
  reproduced the missing restore. There is no reliable evidence of the
  proxy's last accepted status on restart. The launcher retries after 15 s.
  Avoid replaying a guessed status or treating a stale marker as ownership.
  A restart during guidance may reacquire the live status. If the trip has
  already ended, stale projection or GAL state can persist until SYNC resets.
- **Blocking.** QNX 6.5 [MsgSend](https://www.qnx.com/developers/docs/6.5.0SP1.update/com.qnx.doc.neutrino_lib_ref/m/msgsend.html)
  and [ChannelCreate](https://www.qnx.com/developers/docs/6.5.0SP1.update/com.qnx.doc.neutrino_lib_ref/c/channelcreate.html#Unblock)
  document signal interruption and the _NTO_CHF_UNBLOCK exception. A
  REPLY-blocked sender on such a channel needs server cooperation even with
  a kernel timeout. Actual McSend implementation and channel flags unknown.
  Retained the best-effort alarm, pause and timeout counter. GAL sends and
  McClose also have no proven upper bound.
- **Diagnostics.** Do not run logmask or historical recording sticks against
  unverified builds. The original proxy g_PasLogParams is 0x17f258. JaNeinHub
  reports 0x17f1b8 on 21194. The old utility writes at the former address
  and +0x2f14. No new write addresses were introduced. Use the read-only
  status stick for this trial.

## Reproduction and results

Run `sh tests/run.sh` on Linux. Pass the unpacked issue #2 archive directory
as the optional first argument to add JaNeinHub's unmodified test_rb.c.
The test programs include the production C file. tests/live.c substitutes
the clock, PPS reads, thread startup and queue calls. It exercises the actual
live loop with scripted text, without real-time waits or QNX thread scheduling.

- Host GCC compilation with -std=gnu99 -O2 -Wall -Wextra -Werror passed.
  tests/index.c exercises 300 indices, ring overwrite, malformed lists,
  missing counts, collisions, conflicting counts and 9→10, 19→20, 99→100.
- tests/live.c and 08c8f2f cover short and 150-turn trips, changing and
  missing instructions, skip/reroute, cancel, disconnect/reconnect, cold
  start with only turn 4, two legs during the arrival hold, GPS jitter,
  failed status/road/symbol sends, metric and assumed imperial encoding,
  views, time/distance data and rotation. One simulated hour of unchanged
  guidance produced 36,000 polls, 3,600 symbols, 3,600 destination updates
  and 900 road messages. Ten simulated minutes at ten distance changes per
  second produced 6,000 symbols and 62,889 log bytes. These are stub counts.
  Physical latency, target CPU and queue pressure remain unmeasured.
- tests/projection.c exercises synthetic ELF headers, size and checksum gates,
  real-time versus saved status, failed restore retry, missing PID, invalid
  status and lost ownership. No actual service memory is accessed.
- JaNeinHub's test_rb passed 13,718/13,718. Apply the supplied patch to
  main's cpnav.c in a temporary directory. Compile test-build/dump_map.c
  with -DCPNAV_SRC pointing to each source as a quoted filename and -pthread.
  The initial branch and patched C output matched over 88,084 inputs
  including type 0–60, both sides, angle presence/absence and −180…180°.
  Assembled rb.s in temporary storage with Keystone (numeric label renamed
  for compatibility), ran make_testbuild.py on a copy of the bundled cpnav
  and compared with emu_map.py in Unicorn. Original v1.1.3 and JaNeinHub's
  patched copy each matched the respective host output 88,084/88,084.
  No changes to any Ford executable or the bundled cpnav.
- Read the [toolchain notes](https://gist.github.com/bigunclemax/7f431fad223232b9c9e59ce0fbef4760).
  No pre-existing SDK. Used GNU binutils 2.42, bigunclemax/gcc
  a07570b654eb6e70adaf5af813b73799d94c9df8, and the linked
  qnx_6.5_sysroot_24.05.zip (SHA-256
  9f392153741b6de5802eb935dea3f6080919739b9e04e2efb10397bfeccc625d).
  Followed README target settings. Built host compiler tools with -O0 -g0,
  local MPFR/MPC headers, flex, bison and m4. Only GCC and target libgcc
  are required after binutils. Production build flags remain in src/build.sh.
- Final code revision 4f081e8 extends the reset check to any definite
  backward jump. The live test verifies that 149→100 after an ambiguous
  read cannot reuse the earlier street. Host tests passed under AddressSanitizer
  and UndefinedBehaviorSanitizer (leak detection off for the final sandbox
  run, enabled successfully outside tracing on ae4c68c). Shell syntax passed.
- QNX cross-build succeeded using `sh src/build.sh` for both 00201a1
  and 4f081e8. Rebuilt main matched the bundled v1.1.3 byte for byte.
  Experimental src/cpnav SHA-256
  `646a58d6b42be5dddf1f1a634121d277ac6e02dd6d1186c8e035dcd53cec79e8`.
  readelf reports ARMv7-A, EABI5 soft-float calling convention and VFPv3.
  Dynamic dependencies remain libNS_FrameworkUnified.so and libc.so.3.
  Kept an unstripped link for nm and verified stripping produced identical
  bytes. For this build only, changed the contributor emulator's function
  address from 0x101344 to 0x101484 per nm. The new ARM map_maneuver
  matched all 88,084 host outputs. No full QNX runtime, firmware integration
  or physical display tests were performed here.

## Vehicle trial and release decision

See [the trial procedure](VEHICLE-TEST.md). Block release pending evidence of
actual clearing, usable route coverage, hybrid status restoration and stable
long-running message rates. Cold-start feed restart and crash recovery remain
open. No merge, release, public issue update or production installer change.

## Repository audit · 14 December 2026

Reviewed the 36 tracked files at bd3ca7f and the history reachable from the
local branch, all three GitHub branches and both release tags. The original
three test scripts moved from `test-sticks/` to `dev/test-sticks/` unchanged
in d8c44ba. The Claude branch tip 316ac8f and v1.1.3 (00201a1) have identical
trees. See the [recording and development inventory](../dev/README.md) before
planning new diagnostics.

Compared all six public ZIPs with their respective tags. All v1.1.3 files
matched. The v1.1.2 installer ZIP contains the later FMods Tools 3.4 check
from 302056f, while the tag checks for the launcher alone. The other v1.1.2
files matched. Both released status sticks collect the current log only.
The development script gained backup collection in e6d180c.

Git integrity, PNG verification, shell syntax, the host suite and JaNeinHub's
13,718-case test passed during this audit. No vehicle scripts were run.
