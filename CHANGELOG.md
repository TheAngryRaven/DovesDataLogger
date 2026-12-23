# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project aims to follow [Semantic Versioning](https://semver.org/spec/v2.0.0.html):

- **MAJOR** — a change that breaks existing track files, log file formats,
  the BLE command protocol, or removes a user-visible mode.
- **MINOR** — new features or device behavior that is backwards compatible.
- **PATCH** — bug fixes and internal changes with no user-visible behavior change.

## [Unreleased]

### Added
- **Remote transfer with a PIN** (plan 0019). While the logger sits on its
  main menu it now advertises the transfer service, so the app can start a
  download without anyone pressing Transfer → Bluetooth — once it proves it
  knows the logger's PIN. A remote start never sends the PIN over the air:
  the logger sends a one-time challenge and the app answers with an HMAC of
  it. (It does travel, unencrypted, on one path: to the app connected to a
  transfer started on the device, which is how the app learns it.) Five
  wrong answers lock remote transfer for a minute (doubling up to 15
  minutes), and a peer that never answers is dropped after 20 seconds, with
  a 5-second pause before the logger advertises again. Leaving the menu
  stops the advert, and the `remote_transfer` setting (`on` by default)
  turns it off entirely. The transfer page says **Remote Transfer** when a
  session started this way.
- **A remote transfer can't strand the logger.** It ends on its own — the
  app is told why (`AUTH:ENGINE`, `AUTH:CAMERA`, `AUTH:IDLE`), then the
  logger reboots as after any transfer — when the engine starts (camera
  paired or not), when the camera needs the radio, or after 10 minutes
  without a request (counted from the end of any download still running).
  Before, an app left connected kept the logger parked
  with no logging, no auto-race and no idle shutdown.
- **The camera always wins the radio.** Remote standby never advertises
  while a paired Insta360 is doing anything, the camera bench page is open,
  or a paired camera's engine is running (from 500 rpm until it drops below
  300, so pull-starting doesn't flick the advert on and off); and a remote
  transfer ends the moment the engine starts, so auto-record is never held
  up. Starting Transfer → Bluetooth on the device still bumps the camera,
  as before.
- **Transfer → PIN page.** Hold Select for 3 seconds on *Show PIN* to see
  the PIN for 15 seconds, or on *New PIN* to replace it. With the SD card
  soldered in, this (plus the USB drive and the app re-reading it on a local
  Bluetooth start) is how a lost PIN is recovered. If the stored PIN can't
  be read, or isn't four digits, the page says so instead of going blank.
  The Transfer menu now scrolls to fit its fourth row.
- On a transfer started on the device, the page title changes to **PIN sent
  to app!** once the connected app has read the PIN — the first app in
  range isn't necessarily yours.
- BLE commands `AUTH?`, `AUTH:<answer>` and `PINGET` (local start only).

### Changed
- **The PIN is no longer readable over Bluetooth by whoever is connected.**
  `SLIST` leaves `bluetooth_pin` out and `SGET:bluetooth_pin` answers
  `SERR:PROTECTED`; the app reads it with `PINGET` on a local start
  instead. `SSET:bluetooth_pin` only accepts exactly four digits.
- New PINs come from the hardware random number generator instead of
  `random()` seeded with the boot time.
- A stored PIN that isn't exactly four digits is replaced at boot (see it
  under Transfer → PIN), and a settings reset (`SRESET`) now keeps the PIN,
  so an app that resets the logger remotely can still reach it.
- The PIN is no longer printed on the debug serial port.

## [4.2.0] - 2026-12-15

MINOR — new features and fixes, backwards compatible. Track files, log
filenames, the DOVEX layout and the BLE command protocol are unchanged
from 4.1.0; drag sessions add a `race_mode=DRAG` header value through the
same trailing-column scheme `SPRINT` already uses, so older readers simply
ignore it.

**Headline for every user: the SD/watchdog boot fixes.** A firmware
reboot (leaving Bluetooth or USB transfer, an OTA update, the reboot
combo) could hand the next boot to a watchdog that reset it in the middle
of talking to the SD card, leaving the card unresponsive until the unit
was fully powered off — seen in the field as an SD FAULT or a
"not formatted" prompt on a good card. See Fixed. The SD FAULT page now
also shows the boot cause and the card's error code on its last line.

> **Updating from before 4.1.0?** Read the 4.1.0 note below first: that
> release permanently converts the NFC pads to GPIO and reboots once on
> its first boot, and 4.2.0 inherits it. A unit with no LED strip wired
> is otherwise unaffected.

Drag mode (automatic and manual) is live in every build. Entries marked
*(beta channel)* are SensorEgg work, compiled out of the published images
(`BIRDSEYE_ENABLE_SENSOREGG` stays off in release, as does the beta-only
loop profiler).

### Added
- *(beta channel)* **SensorEgg GATT link** (plan 0018): a paired egg is no longer just
  overheard — during races and on the Egg/Camera test pages the logger
  now **connects** as BLE central and consumes the egg's PerchWerks
  Sensor Service: it reads the pod's self-describing channel table
  (nothing egg-specific is hardcoded — a future pod with different
  channels parses with zero logger changes), anchors a clock fit on a
  timed Clock read with a `boot_id` epoch (an egg reboot is detected,
  logged and re-anchored, never silently interleaved), and streams
  acquisition-stamped per-channel sample frames into the exact same
  data surface the beacon feeds — DOVEX columns, race pages and the LED
  behave identically on either transport. The beacon remains the
  unclaimed/disconnected fallback and the pairing transport; while
  streaming, the 44 % scan duty isn't paid at all. EGG TEST shows
  `rf:GATT` and the live MTU. SensorEgg builds run
  `Bluefruit.begin(1, 1)` with deliberately skinny central parameters —
  the camera link still wins every tradeoff, and `SENSOREGG_SLEEP()`
  drops the pod link for transfers and shutdown.
- *(beta channel)* **SensorEgg pairing menu + live-data test page** (plan 0017): a new
  **Egg** row on the main menu (SensorEgg builds only). Pairing is
  window-gated: open the logger's 2-minute capture window, long-press
  the egg's button, and the first egg heard advertising its own pairing
  window is stored — to the new `sensoregg_mac` setting, applied live,
  with the paired page offering Back / Test / Unpair (persist-first,
  exactly like the camera). Unpaired = accept-any, as before. The new
  **EGG TEST** page latches the race-gated scanner on at the desk and
  shows the full live picture: rf link tri-state, protocol version,
  EGT/CJ/AUX/battery, sequence + measured packet rate, PAIR/FAULT
  flags, and the active MAC filter. The camera test page's egg soak
  line works on a desk again (it had silently died when plan 0012
  race-gated the scanner) — entering it latches the egg bench mode too.
  The MAC parse/format/byte-order helpers live in the host-tested
  `sensoregg_protocol` unit.
- **Manual drag mode — the christmas tree** (plan 0016): Drag now asks
  **Automatic or Manual** after the distance. Manual stages like a strip:
  stop, and the LED bar lights a white staging pip, then three yellows at
  the sportsman-tree 500 ms cadence, then green — mirrored on the screen
  as STOP TO STAGE, a big 3…2…1 countdown, and a flashing GO. Moving
  during the yellows is a RED LIGHT foul; sitting still 5 s after green
  is FAILED TO LAUNCH; both flash red and wait for a button, and every
  run ends on a results screen (ET, trap, 0-60, and a new **reaction
  time**) that re-arms on any button. The screen stays pinned to staging
  info for the whole manual session; hold Select 2 s to end it.
  Automatic mode is unchanged.
- **Drag mode** (plan 0015): main menu → **Drag** → pick a distance
  (1/8 Mile, 1000 ft, 1/4 Mile, 1/2 Mile, 1 Mile) and the session starts
  — no track file, no detection. The device stages at a standstill,
  starts the clock rollout-style (11.25 in past the staged position),
  and ends the run at the target distance, reporting ET, trap speed,
  and a 0-60 mph split; it re-arms automatically for the next pass. All
  runs land in one DOVEX session with `race_mode=DRAG` (the laps line is
  the run ETs — same backwards-compatible trailing-column scheme as
  SPRINT). The run state machine is the host-tested `drag_timer` unit.

### Changed
- **CI: static analysis passes on the new runner image.** GitHub moved
  `ubuntu-latest` to 26.04, whose clang-tidy 21 adds
  `portability-avoid-pragma-once` and a stricter pointee
  `misc-const-correctness`; together they failed the job on code that
  had not changed. The firmware headers now use include guards
  (`BIRDSEYE_<NAME>_H`) instead of `#pragma once`, and the one flagged
  `strtok` cursor in `dovex_header.cpp` is `const char*`. No behavior
  change; the simulator's host-only headers are untouched.
- **CI: stale DovesLapTimer-pin notes corrected.** `compile-sketch.yml`
  claimed the release pin could not compile BETA source (no tag carrying
  `CrossingEngine`/`SprintTimer`), and CLAUDE.md said the sim pins the
  library's `BETA` branch. Neither is true any more: `v4.3.0`'s `src/` is
  identical to the library's `BETA`, and the sim defaults to `v4.3.0`,
  overridden to `BETA` only for BETA-targeted builds. Comments and docs
  only — no build behavior changes.
- **CI: the release PR now compiles the release configuration.** The
  flags-off `compile-stock-arm` job builds both boards (it was Sense
  only), and on the BETA → master PR it links the release library pin
  (`v4.3.0`) instead of the library's `BETA` — so that PR compiles
  exactly what `release.yml` will build (release library, no feature
  flags, both boards). Before, BETA source met the pinned library and the
  flags-off non-Sense image for the first time on the tag push.
- **CI: a release tag must match the firmware's own version.** The OTA
  manifest's version is taken from the git tag, but devices report
  `FIRMWARE_VERSION` from `project.h` — tagging `v4.2.0` on a tree still
  saying `4.1.0` published a manifest no updated device could ever
  satisfy, so the companion app would offer the update forever.
  `release.yml` now fails the tag build before anything is built or
  published unless the tag equals `FIRMWARE_VERSION` and `CHANGELOG.md`
  has a `## [x.y.z]` heading for it.

### Fixed
- **Drag mode review fixes** (plans 0015/0016):
  - A GPS fix lost mid-pass and never regained no longer wedges manual
    drag mode. The run stayed "live" forever — the staging screen stuck
    on a ticking ET with every button ignored. A staged or in-flight run
    with no fix for 2 s is now abandoned (RUN ABORTED on the manual
    screen, from which Select-hold exits), and a returning fix starts
    fresh instead of resuming the stale run.
  - Drag mode waits for the GPS time lock, not just a position fix,
    before staging, running the christmas tree or timing a run. Before
    the lock the receiver's placeholder date made the drag clock jump
    when the lock landed — silently killing a run or producing a bogus
    reaction time. The staging screen, the LED search pip and the timer
    now share one "fix + time lock" check.
  - A drag re-stage or completed run (and a completed sprint run) now
    gives the session a full idle allowance again. Re-arming the 3-minute
    grace did not stop an idle timer that had already started, so slow
    queue creep followed by a re-stage could end the session the moment
    the new grace ran out.
  - Manual drag reaction time no longer reads 0–40 ms high. The green
    light was stamped with the last GPS fix's time instead of "now", so
    RT carried up to a whole GPS update period of error, varying run to
    run.
  - Leaving manual drag mode with the Select hold now stops a paired
    Insta360 recording, the same as Stop Logging does. It used to keep
    recording after the session ended.
  - Automatic drag runs after the first show the RPM/speed LED bar again
    instead of a single dim centre pixel (a pace display with nothing to
    pace against).
  - Automatic drag mode no longer records the drive back down the return
    road as a slow run. A finished "run" is discarded only when it both
    heads the opposite way to the last recorded run and was driven at a
    cruise rather than a full-effort acceleration, so real passes —
    including slow ones — still count.
  - Creeping forward slowly after staging no longer produces a short
    drag ET. Rolling past the start point below launch speed now
    re-stages the car; before, the clock started late and counted the
    crept distance toward the run.
- **A soft reboot no longer runs the next boot under a watchdog it can't
  see.** The nRF52 hardware WDT survives `NVIC_SystemReset()` — only a
  pin, brown-out, power-on or System OFF reset clears it — so every
  firmware-initiated reboot (BLE/USB transfer exit, OTA, the SD format
  page, the reboot combo) handed the next boot a ~4 s deadline it never
  fed until the end of `setup()`. A healthy boot fit; a slow SD init
  (SdFat's 2 s ACMD41 timeout, three attempts) did not, and the WDT reset
  the device mid-SD-transaction, leaving a card that firmware cannot reset
  (CS grounded, no power switch) reading as "no FAT volume" on every
  following soft boot. Field signature: a freshly formatted, perfectly
  good card offered for formatting again on every reboot until a power
  cycle. `setup()` now detects a carried-over WDT first thing
  (`wdtBootCheck()`), feeds it between every slow boot step, and
  `wdtSetup()` no longer tries to reconfigure a running (register-locked)
  WDT.
- **The SD format page verifies the mount and says what failed.** After
  `SD.format()` the fresh volume must actually mount before "Format OK"
  and the reboot; a card that formatted but won't mount now stays on the
  page as `Formatted: no mount / Power-cycle the unit` instead of
  rebooting into an identical "Card is not formatted" loop. The confirm
  page's last line now carries the boot cause and SdFat's last card error
  (`boot:WDT err:20`), and the SD FAULT page carries the same, so a
  watchdog-induced loop is visible on the device.
- **The boot SD probe needs consecutive evidence before offering an
  erase.** `SD_SETUP()` re-probes the volume once after a 250 ms settle
  and only declares the card unformatted when the card layer answered
  both times and the volume mounted neither time (host-tested `sd_probe`
  rules); a card that stops answering between probes is treated as dead
  (FAULT, no erase offer), and a volume that mounts on the retry boots
  normally. The recovered-on-probe path also now records the active SPI
  clock it had been leaving at 0.
- **The long SD walks feed the watchdog.** Building the track list opens
  and JSON-parses every file under `/TRACKS` and `/TRACKS/SPRINT` (up to
  200, 8 KB each, at the 2 MHz SPI clock) in one call; it ran unfed, so
  a large track set or a slow card on a soft-reset boot — or right after
  a BLE track upload/delete — could outlast the ~4 s WDT and reset the
  device mid-SD-read, the same wedge the carried-over-WDT fix above
  closes. The track scan now feeds it per file, as do the boot settings
  default check (one file round trip per key), the replay file browser's
  root walk, and the OTA staged-image CRC read-back.
- **`HAS_DEBUG` builds no longer boot-loop without a serial terminal
  after a soft reset.** The `while (!Serial)` wait at the top of
  `setup()` never fed the carried-over watchdog, so with nothing
  attached to the USB port it reset the device every ~4 s. It now feeds
  the WDT while it waits. Developer builds only — shipped images don't
  define `HAS_DEBUG`.
- *(beta channel)* **SensorEgg GATT link can no longer wedge "streaming" with no link**
  (plan 0018 review). If the egg dropped in the instant between the
  bring-up finishing and the main loop committing it, the disconnect was
  overwritten and the logger sat in STREAMING with no connection — the
  scanner held off (a link counted as engaged) and EGT read `---` until
  shutdown or a transfer. The commit now happens only while the staged
  bring-up is still the live one (checked and set atomically), a
  "connected" state with no connection handle is reconciled back to the
  retry path, and a ready flag left over from an earlier bring-up can't
  be consumed by a later one.
- *(beta channel)* **Shutdown and BLE transfer mode can no longer leave a SensorEgg link
  up** (plan 0018 review). If the egg connection was completing inside
  the radio at the moment the logger went to sleep or entered transfer
  mode, the pending-connect cancel was a no-op and the link finished
  coming up afterwards — occupying the radio for the whole transfer
  session or charging park. The logger now drops such a late connection
  the moment it arrives, and ignores the disconnect of a connection it
  never adopted.
- *(beta channel)* **SensorEgg GATT stream no longer holds stale values** (plan 0018
  review). Fields only the beacon carries were kept from the last beacon
  while the stream's frames kept the link "fresh": a thermocouple fault
  seen once could read `*TC FAULT*` for the whole session, and a pod
  without an intake-air channel logged a flat line into `Temp2`. And
  since frames from any channel kept the link alive, an EGT channel that
  stopped while cold-junction frames continued left EGT frozen. Starting
  the stream now clears those fields, and every value goes `nan`/`---`
  as soon as its own channel stops arriving (the 1 s rule for EGT/CJ; a
  slow channel gets one frame of slack at its own rate, e.g. 2 s for a
  1 s intake-air channel).
- *(beta channel)* **A refused SensorEgg connect no longer costs 15 s of silence** (plan
  0018 review). When the radio refused the connection request outright,
  the logger still waited out the full 10 s connect timeout and 5 s
  backoff with the scanner paused, so neither the GATT stream nor the
  beacon fed the EGT readout. It now backs off immediately and resumes
  the scanner.
- *(beta channel)* **SensorEgg GATT frames of any legal size are received, and lost frames
  are visible** (plan 0018 review). The logger's receive slots held only
  32 bytes, so an egg batching more than 11 samples per frame (the spec
  allows 117) had every such frame silently discarded while the link
  looked healthy. Slots now take the largest frame the link can carry
  (244 bytes), the running count of dropped frames shows on EGG TEST as
  `D<n>`, and drops in three consecutive seconds drop the link so the
  beacon takes over instead of streaming into the floor.
- *(beta channel)* **SensorEgg battery over GATT honours the pod's declared scaling**
  (plan 0018 review). The battery channel's raw value was used as a
  percent directly, ignoring the scale/offset the pod's channel table
  declares, so a pod reporting in tenths of a percent would have read as
  "unknown". It now converts like every other channel and clamps to
  0–100.
- *(beta channel)* **A failing SD card is no longer hammered during egg pairing** (plan
  0017 review). When saving a newly captured egg failed, the logger
  retried the settings write on every matching beacon — about ten full
  read-modify-writes of `SETTINGS.json` a second for up to two minutes.
  Retries are now paced at about once a second.

## [4.1.0] - 2026-08-24

MINOR — new settings and device behaviour, backwards compatible with the
caveats below. Track files, the log filenames and the BLE command protocol
are unchanged from 4.0.0, so existing tracks, cards and companion apps
keep working. Two things do change:

- **Stock DOVEX logs drop the three always-`nan` temperature columns** —
  `Temp1`/`Junction1`/`Temp2` are now written only on SensorEgg builds, so
  a stock data row has 13 columns instead of 16. Readers key the data
  section off its own CSV header line, where all three are optional, so
  4.0.0 and 4.1.0 logs both load — but anything that assumed a fixed
  16-column row needs to read the header.
- **RPM changes on any device with `cylinder_count` set above 1** — the
  reading was wrongly divided by the cylinder count and no longer is (see
  Fixed). Devices left at the default of 1 are byte-identical.

> ### Read this before updating
>
> **This release permanently converts the two NFC pads to GPIO, on every
> device, and reboots once while doing it.**
>
> The LED strip stops being a beta-only experiment in 4.1.0 and ships in the
> normal firmware, so a logger lights up the moment someone wires a strip to
> it — no special build. Making those two pads usable as GPIO means writing
> the chip's UICR, and **that write cannot be undone by any later firmware**;
> reversing it needs a full chip erase and a bootloader reflash over USB.
> Your logger does the write the first time it boots after updating, then
> resets itself once so the change takes effect. That single extra reboot
> during the update is expected — nothing is wrong.
>
> This happens whether or not you have LEDs attached, because the firmware
> cannot know. The trade was made deliberately: this hardware does not use
> NFC for anything, the pads are otherwise idle, and requiring a separate
> build to use a headline feature had kept it out of everyone's hands. If you
> have some future use for the NFC pads on your device, **do not install
> 4.1.0.**
>
> With no strip wired, nothing else changes — the pins simply sit there.

The SensorEgg wireless-EGT proof of concept remains beta-only
(`BIRDSEYE_ENABLE_SENSOREGG`, off in the published images), and the new
main-loop CPU profiler is likewise a beta-channel diagnostic
(`BIRDSEYE_ENABLE_PROFILING`, also off in the published images). Everything
else below is live for every user.

### Added
- **NeoPixel LED strip subsystem** (plan 0006) — **now in every build**,
  see the upgrade note above: 11 WS2812 pixels on the NFC
  pads converted to GPIO — 2 status indicators + a 9-px strip with a
  centerline. A global brightness cap (`led_brightness` setting, 0
  disables the LEDs entirely) that no LED can ever exceed; a pace pip
  strip mode (left of center red = slower than best, right green =
  faster) with an RPM scale (green filling to red past halfway toward
  the new `target_rpm` setting) until pace is meaningful; two
  user-assignable status LEDs (see the status-modes entry below); a
  boot animation; and a purple celebration when a session-best sector is
  set. The strip's 5 V boost converter is enabled by its own pin, so
  sleep truly powers the LEDs off. **First boot of a flag-on build
  performs a one-way NFC-pads-to-GPIO conversion (UICR write) and
  resets once.**
- **Assignable LED status modes** — the two status pixels are no longer
  hardcoded. `led_status_left` and `led_status_right` each select one of
  eight modes from the companion app: **Off**, **Target RPM** (the old
  rev flasher), **Target speed**, **GPS** (red no sats / yellow sats but
  no fix / blue fix but no time lock / green locked), **Camera sync**
  (yellow session-running-camera-not-up / flashing blue linked but not
  subscribed / steady blue ready / red recording), **Last lap** and
  **Last sector** (green faster than the previous one, red slower, purple
  a session best), and **EGT** (SensorEgg builds only). The GPS and
  camera modes stay lit on the main menu — they answer "am I ready to
  drive", which is a paddock question. See
  `docs/plans/0013-led-status-modes.md`.
  - The lap and sector indicators compare against the **previous** lap or
    the same sector on the previous lap, deliberately not against the
    session best: a best-based indicator only ever answers purple or red
    and tells you nothing about whether you are improving. Nothing to
    compare against yet renders dark rather than guessing, so lap 1 is
    unlit.
- **A speed bar for sessions with no tachometer.** With the engine
  signal absent the 9-px bar used to sit dark until the first lap
  completed. It now scales against a new **`target_speed_mph`** setting
  (default 60 mph, stored in mph — the app converts for display) until
  pace timing takes over. The speed bar is green all the way up: the RPM
  bar's red band means "approaching the limiter", and there is no
  equivalent hazard in reaching a speed you were aiming for.
- **The purple celebration is now two-stage.** A session-best **sector**
  keeps the 1.6 s animation; a session-best **lap** gets a longer 2.6 s
  version with two wave passes, and outranks a sector celebration when
  both land on the same crossing.
- **LED day/night brightness + a device timezone** (plan 0010): new `utc_offset_min` setting (minutes east of UTC, default 0)
  gives the device a local wall clock, and the LED strip swaps to
  `led_brightness_night` (default 16) between `led_night_start_hour`
  (19) and `led_day_start_hour` (7) — local hours, so 7am is the
  driver's 7am rather than Greenwich's. Setting the two hours equal
  disables the swap. **No DST** — a fixed offset only. **Logged data is
  unchanged and still UTC**: DOVEX timestamps, the header datetime and
  every filename stay exactly as they were, and timezone presentation
  remains the viewing app's job.
- **Overrev alert** (plan 0007): new `overrev_limit` setting (default 0
  = disabled) — past it the whole LED chain flashes red and the tach
  page's `*OVER REV*` header trips, both until RPM falls back below the
  normal `target_rpm`. The target-RPM warning means the engine is at its
  ceiling; the overrev limit says it's broken.
- **Temp1 alert threshold setting** (`temp1_alert_c`, default 650 °C,
  SensorEgg builds only): the `egt` status-LED mode is a tri-state —
  flashing red at/above the limit, off when good, solid blue when there
  is no probe signal.
- **`tach_filter` setting** (default `smooth`, plan 0009): picks the RPM
  estimator, so the tach can be A/B'd against a live engine at the track
  instead of argued about from a plotted log. `smooth` is the new filter
  below; `legacy` is the pre-0009 one, bit for bit, for comparison
  against logs already collected; `raw` turns the estimator off entirely
  so the `rpm` column is exactly what the pickup delivers. Anything
  unrecognised reads as `smooth`.
- **Tach pickup-health line**: with `debug_pages` = `show`, the
  tachometer page's subtext becomes `max:NNNNN S rj:NN` — the estimator
  in force plus the number of inter-pulse periods the outlier gate has
  thrown away this power-cycle. A count that climbs with RPM is ignition
  ringing or missed sparks reaching the ISR, i.e. the pickup rather than
  the filter.
- **GPS-search pip**: in race mode without a full GPS lock the strip shows a green pixel bouncing end-to-end instead of the
  RPM scale, so a not-yet-timing session is visibly "searching".
- **Connection interval + PHY on the Bluetooth transfer page** — a second
  diagnostic line during a transfer (e.g. `15.0ms 2M`) alongside plan 0008's
  rate/SD/PDU/payload line. These are the two throughput levers the central
  decides and the device can only request: an interval of 30 ms instead of
  15 ms is a silent 2x on every download, and a link that ignored the 2M PHY
  request pays double airtime per packet. Live values, so a mid-transfer
  renegotiation shows up.
- **Main-loop CPU profiling (beta channel only)** — a new
  `BIRDSEYE_ENABLE_PROFILING` build flag, off in master and release, on
  in every beta build. It times each subsystem call in `loop()`, rolls
  the result up once a second onto a new **LOOP PROFILE** race page
  (loop rate, mean and worst iteration, and every section's share of the
  last second), and drives **pin 30** as a scope-readable profiling
  output. Groundwork for the nRF52840-vs-nRF5340 board decision and for
  judging what leaving the Arduino core would buy. See
  `docs/plans/0011-loop-cpu-profiling.md`.
  - Timing comes from the Cortex-M4 DWT cycle counter (64 ticks/µs)
    with a `micros()` fallback; the page flags the fallback with a
    leading `*` because at 1 µs resolution the small sections are noise.
  - The stats row shows the mean iteration in microseconds below a
    millisecond. The first hardware run read `999Hz av0.0` — both fields
    had been clamped against the ~250 Hz figure this project's docs had
    long assumed. See `docs/plans/0011-loop-cpu-profiling.md`.
  - **Rollup windows are closed on `millis()`, not on the cycle
    counter.** The DWT counter counts CPU cycles and stops when the core
    halts, so using it to time the window made a "one second" window one
    second of CPU-awake time — inflating the reported loop rate by the
    sleep factor and turning every share into a fraction of awake time
    wearing a wall-time label. All shares are now of real wall time.
  - New **`SLP`** slot on the page: wall time not spent inside `loop()`
    at all — scheduler dispatch, other FreeRTOS tasks and CPU sleep, i.e.
    the actual headroom. Its grid slot came from folding the boot-page
    state machines (`PGE`) into `DSP`. All fourteen slots are shares of
    the same second and sum to ~100%.
  - New host-tested pure unit `loop_profile` holds all the accounting.
  - **A beta image can no longer switch the 5 V LED boost rail.** Pin 30
    is the boost converter's EN line and the profiler takes it, so the
    regulator is left at its hardware default (on) and is never driven
    low — including at sleep, where the level is retained. A beta unit
    left asleep on a battery with a strip wired to it will drain it, and
    if the EN jumper is still connected the profiling toggles will chop
    the rail at loop rate. Bench builds only; prod images are unaffected.
  - On a profiling build the race rotation starts at the profile page,
    which also pulls the two diagnostic pages in regardless of the
    `debug_pages` setting.
- **The browser-sim harness can fake a GPS fix.** A "GPS fix" toggle (plus
  an mph field) streams a deterministic synthetic 25 Hz fix parked on the
  bundled OKC track's start line, so fix-gated flows — most usefully the
  on-device course creator, including its 3 s point-averaging hold — can be
  exercised in the simulator without loading a log file.

### Changed
- **Settings file and JSON document buffers raised 512 -> 1024 bytes**
  (plan 0010), and `setSetting()` now refuses a write it could not read
  back. The settings file was already 436 bytes at 18 keys against a
  511-byte read cap; the four new keys would have pushed it to 543,
  where the file parses as truncated, *every* setting read fails, and
  the boot-time corrupt-file heal quarantines and regenerates it on a
  loop — losing the device's BLE name, PIN and pairing every boot. Costs
  ~1 KB more RAM. **If you add settings keys, check the file size.**
- **RPM spikes are gone from the logged trace** (plan 0009). A plotted
  DOVEX `rpm` column showed spikes of thousands of RPM that the engine
  did not do. The filter was not over-smoothing — it was passing single
  bad edges straight through. Its steady-state gain was ~0.43 and a
  measurement is one inter-pulse period, so an ignition ring clearing the
  3 ms debounce at 3000 RPM reads as 15 000 RPM and moves the output
  ~5000 RPM; a missed spark does the same downward. Three fixes, all in
  the host-tested `tach_filter` unit:
  - An **outlier gate**: a measurement 5 sigma off the estimate is not
    folded in, the estimate coasts. Three *consecutive* rejections is a
    real step change (clutch dump, spin) rather than three coincident bad
    edges, and the third is adopted outright — so an instant
    11 000 → 4000 drop now settles in 80 ms, faster than before.
  - **Measurement noise that knows the RPM.** RPM = K/period, so a fixed
    timing error costs RPM^2/K of RPM error. The old flat noise figure was
    about right at 4000 RPM and far too confident above 8000 — the filter
    trusted its noisiest readings the most, which is why the trace got
    worse the harder the engine worked.
  - **Process noise per second, not per update.** Updates arrive at the
    pulse rate, so the old fixed per-update figure made the filter four
    times looser at 12 000 RPM than at 3000, and looser again whenever an
    SD stall batched several pulses together.
  Modelled over the whole pipeline on a dirty pickup, error against true
  RPM drops from 220–500 RPM standard deviation (worst case 2800–6400) to
  a flat ~20 RPM (worst case under 300) from 1500 to 14 000 RPM. The cost
  is ~90 ms more lag on a 5500 RPM/s pull. Set `tach_filter` to `legacy`
  to get the old behaviour back.
- **Engine dies mid-session** (tach-proven sessions): the pace page shows
  `STOPPED` instead of a still-counting pace, and the LED bar goes dark
  while the status LEDs (temp alert) stay live. Clears on restart.
- **Tach page `*OVER REV*` header** now means actual overrev: it shows
  only when `overrev_limit` is enabled and RPM reaches it (was a
  hardcoded 9999 RPM). The `rev_limit` warning stays on the LED only.
- **Temp status LED flashes red** (was orange), matching the rev
  flasher's alert language.
- **Bluetooth downloads are faster, and now say why when they are not**
  (plan 0008). A 3.3 MB session downloading at 28.8 KB/s on an iPad
  prompted a look at the whole transfer path. Three things were capping
  it, all fixed:
  - The link asks for a bigger link-layer packet (Data Length Extension)
    on connect, but that request can be rejected outright if it collides
    with the 2M PHY request fired a line earlier — and nothing checked or
    retried. An un-extended link splits every notification into ten
    packets. The device now reads back what actually negotiated half a
    second after connecting and re-asks if it did not take.
  - The device asked for a 7.5 ms connection interval, which **iOS is
    required to reject** (Apple's accessory rules set a 15 ms floor),
    leaving the connection on whatever iOS picked — commonly 30 ms, so
    half the transfer opportunities. The device now notices it is slower
    than 15 ms and makes a second request iOS is allowed to accept.
    Centrals already running faster than 15 ms are left alone.
  - Each chunk was read off the SD card immediately before being sent, so
    every packet waited on a disk read and the card was driven in
    244-byte pieces rather than whole sectors. Transfers now read 4 KB
    ahead and send out of memory.
- **The Bluetooth page shows live transfer speed** in KB/s alongside the
  percentage, plus the SD clock, link packet size and payload size in
  force. The old display was a percentage and nothing else, which is why
  a 4x slowdown took a full session to spot. The SD figure is the clock
  actually running, not the one requested — the 8 MHz transfer speed-up
  falls back to 2 MHz if the card refuses it, and that fallback used to
  be silent.
- **`cylinder_count` means the engine's actual cylinder count.** It was
  documented as "cylinders the **pickup sees**", which asked a V8 owner
  to enter `1` in a field labelled Cylinders — a trap that produced wrong
  RPM for anyone who read it literally. It is now descriptive: enter what
  the engine has. Nothing in the RPM path reads it. Above 1 it drives a
  warning, in the settings UI and in the docs, that crank speed is
  **inferred from one cylinder's ignition pulses** — between firings the
  reading is an assumption and a cylinder that drops out reads as a
  stopped engine, which is the known and accepted behaviour of every
  clamp-on inductive tach. No settings-file migration: same keys, same
  defaults, same size.
- **`rev_limit` is now `target_rpm`.** It always was the shift/warning
  point — `overrev_limit` is the real limit — and the old name taught
  the wrong thing to everyone who opened `/SETTINGS.json`. The old key
  only ever shipped on the beta channel during this cycle; a device
  carrying it migrates on first boot — the value is copied into the new
  key, which is confirmed written before the old key is dropped. No user
  action needed, and a tuned value is never lost.
- **The DOVEX `Temp1` / `Junction1` / `Temp2` columns are now written
  only on SensorEgg builds.** Until now they were written on every
  channel, as the literal `nan` on a stock image, so the log shape never
  forked. Stock logs are now 13 data columns and SensorEgg logs 16.
  Readers key the data section off its own CSV header line, where all
  three are optional, so both shapes load — but anything that assumed a
  fixed 16-column row needs to read the header. The `temp1_alert_c`
  setting is likewise SensorEgg-only now.
- The right status LED's default is **EGT** on a SensorEgg build (what it
  did before) and **Last lap** on a stock one.

### Fixed
- **The Bluetooth settings list works again.** Asking the device to
  enumerate its settings (`SLIST` — what the companion app's settings
  screen does) answered a parse error and listed nothing. The nine keys
  added this release took `/SETTINGS.json` from 329 to 538 bytes, and while
  the settings module's own reader was raised to 1024 bytes to suit, a
  *second* copy of that reader inside the Bluetooth code was left at 512 —
  so it read 511 bytes of a 538-byte file and gave up on the truncated
  result. Both are now sized by one shared constant, so they cannot drift
  apart again. Reading and writing individual settings was never affected.
- **A blank or corrupt `led_brightness` no longer looks like dead
  hardware.** Every numeric setting was read with a parser that answers
  "0" for an empty or non-numeric value, and 0 is a real, meaningful
  setting for most of the new keys — for `led_brightness` it means *LEDs
  off, and never even power up the 5 V rail*. A garbled value therefore
  switched the strip off silently instead of falling back to the default,
  as the code always claimed it did. Values are now parsed strictly:
  anything that is not a whole number is rejected and the default stands.
  A deliberate `0` still works exactly as before.
- **The overrev alert no longer strobes when the two RPM limits are set
  close together.** `rev_limit` and `overrev_limit` are validated
  independently, so nothing stopped you setting the overrev limit at or
  below the rev limit. Doing so inverted the alert's release point,
  and the whole LED chain flickered at the frame rate instead of flashing.
- **`STOPPED` on the pace page is no longer cut off.** At the size the page
  draws it, the text needed 144 pixels of a 128-pixel screen, so the final
  letter was clipped on every render.
- **A build with the LED subsystem compiled out now still powers the LED
  rail down.** Such a build does nothing with the LED pins by design — but
  on a board whose pads an earlier LED-enabled build had already converted,
  "nothing" left the boost converter's enable pin undriven, so the 5 V rail
  could stay up through shutdown and drain the battery of a device with no
  power switch. It now holds that pin low, but *only* on a board that has
  already been converted; hardware that never ran an LED-enabled build is
  still never touched. (No shipped 4.1.0 image is built this way — the LED
  subsystem is in all of them — so this protects custom builds and anyone
  rolling one back.)
- **Four menus you could get into but not out of now have a Back/Cancel
  row.** The transfer menu (Bluetooth / USB), the replay session browser,
  and the course creator's first two screens (track prompt, course type)
  offered only forward choices. None of them is the main menu, and the
  idle-shutdown timer only runs there, so none of them timed out either —
  opening one by mistake left the Select + side-button 5 s reboot combo,
  which is not labelled anywhere, as the only way out. Specifically:
  Transfer gains **Back**; the session browser gains a **Back** row after
  the last session (it scrolls into view like any other row); and the
  course creator's track prompt and type picker each gain **Cancel**,
  matching the Cancel/Back every screen deeper in that flow already had.
  The type picker's matters most — entering the creator with no known
  track nearby skips the prompt and lands there, so it was the first
  screen those users saw.
- **Cancelling manual camera-serial entry returns to the camera page.**
  It dropped to the main menu while OK returned to the camera page, so
  backing out of a mistyped character threw you two levels out and made
  the retry a fresh trip through the menu.
- **Exiting USB transfer mode no longer risks a hang + watchdog reset.**
  Leaving the USB drive page (Exit button or cable pull) could wedge the
  device for ~4 seconds and come back via the watchdog instead of the clean
  reboot: the exit path stopped accepting *new* host commands but a
  read/write already in flight kept driving the SD card from the USB task
  while the exit synced the card from the main loop — two tasks on the SPI
  bus at once. The exit now detaches USB first (so host traffic actually
  stops), waits out any callback still running — reads included, which were
  never tracked before — and only then syncs and reboots. The wait is
  watchdog-fed and sized to survive the SD card's own garbage-collection
  stalls.
- **Exiting Bluetooth transfer mode with the button now reboots the device.**
  Only a phone disconnect triggered the auto-reboot; pressing Exit on the
  device dropped back to the menu with any settings changed over Bluetooth
  not yet applied (they only take effect on boot). Both ways out of transfer
  mode — manual exit and peer disconnect — now reboot, matching how USB
  transfer mode has always exited.
- **Browser-sim harness plays 4.0.0 logs again.** The wasm test harness
  filtered DOVEX rows to exactly 13 columns, so logs from 4.0.0 firmware
  (16 columns after the `Temp1`/`Junction1`/`Temp2` additions) injected
  nothing. It now accepts 13+ and reads the stable first 13.
- **RPM on multi-cylinder engines — the cylinder count no longer divides
  it.** Since 4.0.0 the tachometer computed
  `pulses_per_rev = cylinder_count × spark_factor`, which is only correct
  for a pickup clamped on a shared coil or distributor king lead. This
  device has one sense wire and one clamp, and it goes around **one spark
  plug wire** — so it sees one cylinder's ignition however many the engine
  has, and the cylinder term divided RPM by that count. A V8 on a
  traditional magneto, configured honestly as 8 cylinders + single fire,
  read **an eighth** of its real crank speed. RPM is now
  `revs_per_pulse = spark_mode == wasted ? 1.0 : 2.0` — the spark mode
  alone. See `docs/plans/0014-tach-rpm-single-pickup.md`.
  - **BREAKING for anyone who set `cylinder_count` above 1**: their RPM
    changes, because it stops being divided. Logs recorded before this
    release read low by exactly the configured cylinder count. Devices
    left at the default (1 cylinder) are byte-identical.
  - The ISR debounce loses the same term — one wire can't deliver pulses
    faster than the cylinder it wraps fires — so it returns to a flat
    3 ms (6 ms for single-fire) and the ~20 000 RPM ceiling is now
    identical in both spark modes instead of falling with each configured
    cylinder.
- **The right status LED no longer sits solid blue for an entire race on
  a logger without SensorEgg support.** The pixel was hardwired to the
  Temp1 tri-state, whose "no probe signal" state is a solid blue — and on
  a stock build the reading is permanently unavailable, so every shipped
  logger with LEDs fitted showed it from lights-out to chequered flag. A
  build with no probe now renders that mode dark, because there is no
  signal there to be missing.
- **BLE download throughput on SensorEgg (beta) builds** — the SensorEgg
  passive scanner (44% radio duty) ran from boot forever, including through
  every Bluetooth file transfer, where it denied the link's connection-event
  extension and throttled downloads to ~33 KB/s against a 120+ KB/s
  baseline. The scanner is now **race-gated**: it starts when a race session
  begins and stops when the session ends, so the menu, replay, and transfer
  mode never share the radio with a scan window. `BLE_SETUP()` additionally
  quiesces it explicitly so a transfer session carries a guarantee rather
  than an inference. EGT data is unaffected — the Temp pages and the DOVEX
  `Temp1`/`Junction1`/`Temp2` columns are race-only consumers. See
  `docs/plans/0012-download-throughput-regression-deepdive.md`.

## [4.0.0] - 2026-08-10

### Added
- **The camera now works without a tachometer.** Auto-record used to be
  driven entirely by engine RPM, so on a device with no tach pickup a paired
  Insta360 never woke up. Now a race session started from the menu, or by the
  speed trip, drives the camera itself: it wakes at session start and begins
  recording a few seconds after it connects. These sessions end — data
  logging and camera recording together — after **5 minutes below 5 mph**
  (previously the data log ended alone after 60 seconds below 2 mph).
  Tach-equipped devices are unchanged: RPM still runs the whole show,
  including the 30-second engine-off stop — any session on a tach kart
  (menu press, speed trip, push/bump start) is handed to the RPM rules the
  moment real ignition is counted.
- **The diagnostic pages are hidden by default.** The two pages at the front
  of the race rotation (GPS/RF debug counters, and the battery/sats/SD stats
  page) are developer tools, and a new **Debug Pages** setting (editable over
  Bluetooth) now controls them. Out of the box the rotation starts at the
  speed page — a driver only ever sees speed, RPM, and lap pages. Set
  `debug_pages` to `show` to put the diagnostics back. **Note this is a
  behaviour change**: existing devices hide the pages after updating until
  the setting is flipped.
- **A full sprint track can now make room for one more run** (plan 0005).
  A sprint venue re-lays its course every event, so walked courses pile up in
  one track file — and once that file is bigger than the logger can read, the
  track stops being detected at the venue altogether. Until now, walking a
  course onto a full track simply lost it: the screen said `track file full`
  and there was nothing to do about it without a laptop.
  The logger now offers to drop the oldest runs and save. It picks what to drop
  carefully:
  - **Courses you renamed in the app go first**, even if they're the newest —
    a renamed course exists in the app too, so dropping it from the card loses
    nothing. Those are dropped without asking.
  - **A run still carrying the name the logger gave it** (`N260803_1432`) may
    exist nowhere else, so you're asked before it goes.
  - Oldest first within each group.
  Circuit tracks are unaffected: their layouts are all still driven, so there's
  nothing safe to drop and a full one still just says so.
- **The screen can be inverted.** A new **Display Colours** setting, editable
  over Bluetooth, switches the panel between the white-on-black it has always
  used and black-on-lit. Useful in direct sun, where a mostly-dark screen is
  the harder one to read. The default is unchanged, so nothing looks different
  until you ask for it.
- **RPM is now correct on engines that aren't single-cylinder karts**
  (plan 0003). The pickup counts ignition sparks, and the logger treated one
  spark as one revolution — true only for a 2-stroke, or a 4-stroke with
  wasted spark, running one cylinder. On anything else RPM was out by a fixed
  factor: a twin firing every revolution read **double** the real speed.
  Two new settings fix it, editable over Bluetooth:
  - **Spark Mode** — `wasted` (one spark per revolution: 2-stroke, or
    4-stroke wasted spark) or `single` (4-stroke single-fire, one spark per
    two revolutions).
  - **Cylinders** — the cylinders the **pickup can see**, which is not always
    the engine's. A clamp around one plug wire of a twin sees one, so that
    stays at 1; only a shared coil or all-cylinder harness sees them all.
  - The defaults reproduce the old behaviour exactly, so a logger you never
    configure reads identically to before.
  - Knock-on benefit: the RPM thresholds the device acts on — auto-race entry,
    and the camera's wake / start-recording / stop triggers — now mean what
    they say on every engine, instead of firing at half the real RPM on a twin.
  - The ignition-noise debounce follows the setting too, so the higher spark
    rate of a multi-cylinder engine doesn't run into it and read low.

- **Create a course on the device — walk the cones, no laptop** (plan 0002
  §5). New **Create** entry on the main menu: pick the track you're at (or
  start a new one), pick Circuit or Sprint, then capture each timing line by
  standing at the cone and holding for three seconds. Autocross venues
  re-lay their course every event, so this is what makes a sprint course
  authorable at the event instead of the night before on a computer. Circuit
  courses work the same way, with one fewer line to walk.
  - **Points are averaged, not snapshotted.** "Save current pos" collects
    fixes for three seconds — around 75 of them at 25 Hz — and stores the
    mean. You're standing at the cone anyway, so the accuracy is free. Loose
    fixes are dropped, and a hold that can't gather enough usable ones says
    so and asks you to try again rather than quietly writing a bad line.
  - **No typing on the device.** Names are generated from the GPS clock
    (`N260803_1432`, unique to the minute) and are meant to be renamed in
    the web app afterwards — which is also why the whole name fits the
    track browser instead of being cut off.
  - **Save is refused, with the reason, until the course is actually
    usable**: a start line always, a finish line for sprint, and the sector
    rules the web app's editor enforces — so a course written here can
    always be opened and edited there later.
  - **Back is a real undo.** Re-walk one endpoint of a line and change your
    mind, and the stored line is untouched.
  - Adding a course to an existing track rewrites the file through a temp
    copy, so losing power mid-save can't leave a broken track file behind.
  - Needs a GPS fix and time lock, and says so up front rather than at the
    end of a walked course.
- **BLE sprint-track sync — `TSLIST` / `TSGET:` / `TSPUT:` / `TSDEL:`**
  (plan 0002). The four existing track verbs gained `TS`-prefixed twins that
  target `/TRACKS/SPRINT` instead of `/TRACKS`, so sprint courses can be
  pushed and pulled over Bluetooth like circuit tracks — previously the new
  folder was only reachable by USB mass storage. `TSLIST` answers with its
  own `TSFILE:` / `TSEND` tokens so a sprint enumeration can never be mistaken
  for a circuit one; the other three reuse the existing replies. The variants
  share the circuit implementations via a `kind` parameter rather than
  duplicating handlers, and the filename validator stays strict — the target
  folder is chosen by the opcode and never parsed from the wire, so a client
  still cannot path out of the tracks folders.

- **Sprint mode (plan 0002) — point-to-point run timing for autocross /
  hillclimb events** (backwards compatible — MINOR). Sprint tracks live in
  the new `/TRACKS/SPRINT/` SD folder (circuit tracks are untouched); the
  detected track's folder selects the mode automatically. A sprint course
  is a start line + a separate `finish_*` line (+ up to two optional
  sector lines) with a sortable `date_created` stamp — the newest course
  is always loaded (autocross venues re-lay the course every event; the
  host-tested `sprint_select` unit owns the ordering + tiebreak rules).
  Runs are timed by the DovesLapTimer library's new `SprintTimer` (BETA):
  re-crossing the start cancels + restarts a run, finish crossings with no
  active run are ignored, DNF records nothing. Between runs the device
  stays in race mode with every page live — Current Lap and Pace show
  `*waiting*` — and auto-idle becomes engine-aware in sprint (a running
  engine at the start line never ends the session; each completed run
  re-arms the grace period). Run times land in the existing lap history /
  DOVEX laps line ("laps" verbiage is kept everywhere by design).
- **New `race_mode` setting** (`circuit` default / `sprint`): ONLY the
  tiebreak when both a circuit and a sprint track are within detection
  range — `circuit` yields to a sprint track whose newest course was
  created today (event day); `sprint` always prefers the sprint track
  (fixed layouts, e.g. a permanent rally course). Never overrides what is
  actually detected.
- **DOVEX `race_mode` trailing header column** (`CIRCUIT`/`SPRINT`, empty
  = circuit; same backwards-compatible append mechanism as
  `device_name`): a loading helper so the webapp knows to interpret the
  laps line as runs. Also fixed the header parser to preserve empty
  middle fields — the old strtok splitter let a blank column shift every
  later column left.
- **SensorEgg PW-ADV v2 support** (backwards compatible — MINOR). The
  passive observer now accepts the egg's 16-byte v2 payload alongside v1:
  a new aux intake-air thermistor (`Temp2`) and a real battery percent.
  v1 eggs keep working (their `Temp2` parses as `nan`); a v2 frame
  truncated below 16 bytes is rejected as corrupt rather than mis-read
  as v1. The RX path previously truncated captures at 14 bytes — v2
  bytes never reached the parser — and now captures up to the largest
  known layout with per-slot lengths.
- **`Temp2` race page**: second temperature page after Temp1, same
  layout and staleness rules ('---' on stale/v1/invalid), with the egg's
  battery percent as the subtext (`--` when unknown). Beta channel only,
  like the rest of the SensorEgg POC.
- **DOVEX `Temp2` trailing column** (backwards compatible append, same
  mechanism as `device_name` and `Temp1`/`Junction1`): aux intake-air
  temp in °C, literal `nan` on stale link / v1 egg / invalid divider.
  Never causes a GPS row to be skipped; written on every build so the
  format does not fork by channel.

### Changed
- **CI/production builds pass `-DDOVES_DISABLE_DEBUG`** (new DovesLapTimer
  BETA flag): the library's debug strings + print call-sites are dead
  weight on hardware builds (no debug Stream is ever attached) and the
  beta image had crossed 100% of the 320 KB OTA self-flash cap — it was
  already at 98.2% before sprint mode. Dropping the resident debug pipeline
  brings the image back under the cap with headroom instead of moving the
  OTA staging layout. Local IDE debug builds are unaffected (the macro is
  opt-in per build).
- The scan-tuning test's pinned egg advertising interval was stale at
  160 units; the egg de-aliased to 179 units (111.875 ms) — pin updated
  (anti-phase-lock invariants still hold).

### Fixed
- **A corrupted settings file now heals itself instead of poisoning the
  device forever.** A hand-edited `SETTINGS.json` with a typo (or any
  unparseable content) used to make every setting read and write fail
  silently for good — camera pairing gone, names lost — with no on-device
  recovery. The logger now quarantines the bad file to `SETTINGS.json.bad`
  (kept for inspection; an older `.bad` is overwritten) and regenerates a
  fresh default file, at boot and on the first write that hits the
  corruption.
- **A Bluetooth file download can no longer arrive silently corrupted.** If a
  notification stalled for more than a moment (phone screen off, radio
  congestion), the logger dropped that chunk and carried on with the next one
  — the received file ended shorter than promised with no error. The unsent
  chunk is now rewound and resent.
- **Listing a card full of logs no longer crash-reboots the logger
  mid-transfer.** The file listing walked the whole directory in one go and
  a season's worth of logs could outlast the hardware watchdog; it is now
  fed during the walk.
- **The screen now says so when logging dies mid-session.** An SD write
  failure stops logging for the session (the race deliberately continues) —
  but with the diagnostics hidden by default nothing on screen showed it, so
  a bad card could silently cost a whole day's data. The speed page shows a
  `NO LOG` corner flag and the tach page a `** NOT LOGGING **` footer.
- **A dead SD card no longer drains the battery on the fault screen.** The
  FAULT page (card dead at boot, buttons disabled) had no idle timeout, so a
  sealed unit sat there flashing until the pack was flat. It now powers down
  after the same 5-minute idle as the menu.
- **The blue Bluetooth light no longer stays on after the device sleeps.**
  Sleep only tore the radio down when the *file-transfer* page had been used;
  a camera-owned Bluetooth link (or one still mid-disconnect) kept the
  connection LED driven straight into power-off — and the chip keeps pin
  states in that mode, so the light burned all night. Shutdown now quiesces
  the radio unconditionally and forces the LED off as the last step. On beta
  builds the SensorEgg scanner is also stopped at sleep (it previously ran
  through the entire charging park) and restarts on charging resume.
- **A track with many courses no longer disappears from the device.** Track
  files were read and parsed through a 4 KB budget, and a file past it was cut
  mid-JSON: the parse failed, no manifest entry was built, and the track
  silently stopped being detected at the venue — not just losing its extra
  courses, but vanishing entirely. Sprint tracks hit this first, since a sprint
  course carries a finish line plus splits (~528 bytes each) and a venue accrues
  a dated course per event: **eight courses was enough**, below the ten the
  device claims to support. The budget is now 8 KB, which clears ten courses of
  every shape with headroom, and the BLE upload buffer is sized from the same
  constant so the largest track the device can read is also the largest it will
  accept. Costs RAM only (there was 167 KB free), no flash. This raises the
  ceiling rather than removing it — a truncated read now also says so on the
  debug serial instead of failing silently.
- **The crossing animation no longer paints over menus and setup screens.**
  The flag animation shown while the vehicle is inside a timing-line zone was
  gated by a list of pages to *skip*, and that list never grew as pages were
  added — so every screen introduced since got the animation drawn straight
  over it whenever the lap timer said "in the zone". Standing still beside a
  timing line is exactly when you are using those screens, so the camera
  pages, replay browser, transfer menus, the main menu and the course creator
  could all be interrupted by it. It is now shown only on the live racing
  pages, which is the only place it ever meant anything.
- **Leaving a page while moving no longer throws you straight into race
  mode.** Auto-race fires from the main menu above 500 RPM or 10 mph — but it
  was checked the instant the menu appeared, so exiting any page while rolling
  landed on the menu and entered race mode on the very next loop pass, about
  four milliseconds later. The menu was never drawn; from the driver's seat
  the device just did something on its own. Auto-race now waits for the menu
  to have been **settled for three seconds** — nothing arriving, no buttons
  pressed — which also stops it firing while you are actively navigating the
  menu at speed. The ordinary case is untouched: a device parked on the menu
  has been quiet for minutes before you drive off.
- **The GPS status page no longer reads as though a good fix is a bad one.**
  Once a position fix came up, the page said `FIX (time sync)` — which parses
  as a *kind* of fix (a time-only, position-less one) rather than what it
  actually meant: position is good, the clock isn't ready yet. A perfectly
  healthy device looked broken, and the natural response — power-cycling —
  restarts the very countdown being waited on. It now reads `FIX ok  UTC..`,
  and a new line says which milestone is outstanding: `UTC: no date/time`
  while the module has neither, `UTC: resolving <=12m` once it has the date
  and time but not the fully-resolved UTC. That second one is the slow, normal
  case — the receiver has to decode the leap-second parameters out of the GPS
  navigation message, which only repeats every ~12.5 minutes, so a clean fix
  in under a minute followed by several more minutes of waiting is expected,
  not a fault. Weak signal makes it worse: tracking a satellite well enough to
  range off it is a far lower bar than decoding its data bits cleanly.
  - The constellation readout (`Mode:GPS-only`) still occupies that line once
    the clock is locked, so nothing was lost — the diagnostic only takes the
    space while there is something to diagnose.

- **Battery sleep instantly reboot-looped when the tach line idles low.**
  System OFF entry hardcoded the tach wake as `SENSE-LOW` (assuming an
  idle-high line), but the pickup circuit's Schmitt-inverter +
  optocoupler output stage can idle low — DETECT was satisfied the
  moment System OFF was entered and the device reset within a second
  (USB-powered sleep was unaffected: a cable parks in the charging loop
  and never enters System OFF). Runtime RPM counting can't expose the
  polarity — a spark pulse yields one falling edge either way. Shutdown
  now samples the parked tach line (15 reads over ~30 ms, majority vote
  in the host-tested `wake_cause::tachIdleIsHigh()`) and arms SENSE for
  the opposite level; ties/floating inputs keep the original SENSE-LOW.
- **`isnan()` was compiled out of egg paths by `-Ofast`** (the platform
  builds sketches with `-ffinite-math-only`, which constant-folds
  `isnan()` to false). The Temp1 race page rendered `lroundf(NaN)`
  garbage (`-214748`) instead of `---` on a stale link; the DOVEX temp
  columns survived only because `dtostrf(NaN)` happens to emit a string
  the numeric guard rejects into the same `nan` fallback. Egg paths now
  use `isNanF()` (bit-pattern check, `nan_bits.h`) which the optimizer
  cannot fold.

## [3.1.0] - 2026-08-03

Makes room. The self-flash OTA capped images at 320 KB, and the beta image
was at 99% of it — every new feature was fighting the cap. Splitting the
flash evenly raises the ceiling to 408 KiB with no change to how updating
works, so this release is purely "more headroom, same behavior". Nothing
user-facing moves.

**MINOR, not PATCH**: the device now accepts OTA images it would previously
have rejected with `FWERR:SIZE` — backwards-compatible new device behavior.

### Changed
- **OTA image cap raised 320 KiB → 408 KiB by splitting the flash evenly.**
  The app and the OTA staging region share one 820 KiB stretch, and both
  must be able to hold the image — the incoming one is staged up top, then
  copied down over the app — so the largest installable image is half that
  span. The split was lopsided: 320 KiB of staging against 500 KiB of app
  region, which capped OTA at 320 KiB while leaving ~180 KiB of app region
  that no legal image could ever reach. The staging base moves `0xA4000` →
  `0x8E000`, making it 408 KiB of staging against 412 KiB of app. Nothing
  about the apply sequence, the `FW*` protocol, or the CRC changes — only
  two constants, now backed by `static_assert`s for page alignment and
  app-region fit. **No companion-app change is needed**: the web client
  never enforced a cap of its own, it relies on the device's `FWERR:SIZE`.
  - Upgrading to this release is safe from any earlier build: the staging
    location is chosen at apply time from the *installed* firmware's
    constants, so a 3.0.x device stages at the old `0xA4000` and installs
    this one normally. The new app region also ends below that old staging
    base, so a new-layout image can never collide with an old device's
    staging area.
  - **Devices still on 3.0.x keep their own 320 KiB limit** until they take
    this release. A future build larger than 320 KiB cannot be sent to one
    over the air — it would answer `FWERR:SIZE` — and would have to go over
    USB via `FWDFU` → UF2 instead. CI now warns when a build crosses that
    line so the split is visible before release rather than in the field.
- **The crossing animation is generated, not stored — 2,048 B of flash
  reclaimed.** The two "calculating" frames shown while inside a crossing
  zone were hand-stored 1 KB PROGMEM bitmaps, but both were pure block
  patterns: eight 16x16 px cells on the odd row bands, the two frames
  offset by one cell. They are now emitted by the host-tested
  `crossing_pattern` unit and drawn with `fillRect()`. The output is
  proven byte-identical to the bitmaps it replaces —
  `crossing_pattern_test.cpp` pins the original 2 KB as goldens and
  rasterizes the generated rectangles against them, so what shows on the
  device is unchanged. The bird splash stays a real bitmap (it is actual
  artwork, not a pattern). Backported from the beta channel.

## [3.0.2] - 2026-08-03

Ships the **`FWDFU` pre-update**: a device on this build can always be
reflashed over a USB cable, whatever a future image weighs. That matters
because the self-flash OTA caps images at the 320 KB staging region and
the beta image is already at ~99% of it — the planned SD-staged rework
(plan 0004) removes that cap, and this release is the escape hatch that
makes migrating to it safe on sealed units.

### Added
- **`FWDFU` BLE command — reboot into UF2 mass-storage DFU** (additive;
  every existing command keeps its wire behaviour). Sends `FWDFU:OK`,
  then reboots into the stock
  Adafruit/Seeed bootloader's UF2 mode: the device shows up as a USB
  drive and flashing is a drag-and-drop of a `.uf2` file — no web app, no
  nRF Connect, **no OTA image-size cap** (the bootloader writes the app
  region directly; no staging). This is the "pre-update" for the planned
  SD-staged OTA rework: any device updated to a build carrying `FWDFU`
  has a permanent, size-unlimited update path over a USB cable. The
  bootloader itself is unchanged.

### Changed
- Companion web app references updated from HackTheTrack.net to
  [LapWingData.com](https://LapWingData.com) in the README and project
  docs (site rename; no firmware behavior change).

## [3.0.1] - 2026-07-26

### Added
- **Build flag `BIRDSEYE_ENABLE_ONBOARD_CHARGING` (`project.h`), default
  off in every channel.** The hardware now carries an external charging
  circuit — the XIAO's onboard BQ25100 tops out around 100 mA even with
  the HICHG fast-charge pin held, which is too slow to be useful. With the
  flag off the firmware never drives HICHG (the charge IC stays at its
  ~50 mA default and the external circuit owns the battery), and the USB
  charging UX built around that hold is compiled out: a VBUS wake boots
  normally instead of shortcutting to the charge screen, and the main menu
  is no longer pulled into the charging loop after 60 s of inactivity just
  because a cable is plugged in. Setting the flag to `1` restores the
  pre-3.0.1 behavior exactly.
- **Build flag `BIRDSEYE_ENABLE_SENSOREGG` (`project.h`), default off on
  master/release and on in the beta channel.** The wireless-EGT pod is
  still a proof of concept, so it now ships only where POCs belong. With
  the flag off, the passive BLE scanner and the Temp1 race page are
  compiled out and BLE returns to coming up lazily on first
  camera/transfer use instead of at boot (recovering the idle power the
  always-on core costs). `beta.yml` passes
  `-DBIRDSEYE_ENABLE_SENSOREGG=1`, and `compile-sketch.yml` does the same
  for pull requests targeting `BETA`, so the flag-on build is
  compile-checked on the PR rather than first failing at publish time.
- **Simulator oracle diagnostic replay modes.** `birdseye_sim_oracle
  --dovex-noheader <file>` replays a header-less DOVEX log (crashed /
  power-cut session) through the full pipeline, printing live page / race /
  track-detect / course / lap state instead of asserting against header
  laps. `--two-session <file> [break-minutes]` reproduces a whole track
  day — synthetic session 1, auto-idle session end, a parked break with
  deterministic GPS drift, then the real log as session 2 — validating the
  carried-over CourseManager against the log's own header laps (wired into
  CI as `sim_two_session_carryover`).
- **GPS pipeline drop instrumentation.** The ~0.9% dropped-PVT regression
  was invisible on-device (the only signal was the frame-rate readout).
  The GPS serial path now carries permanent lightweight counters: missing
  PVT frames vs the nav-rate expectation (window math in the new
  host-tested `gps_stats` pure unit), worst-case TIMER3 drain deferral in
  µs (hardware timer capture — measures SoftDevice radio-ISR pressure),
  the biggest single-fire drain burst vs the core UART ring capacity, and
  overflow event counts for both the core ring and the 4 KB GPS ring.
  Surfaced on the GPS debug page — now first in the race rotation — with
  a one-line `Drops / Ovf` summary on the GPS stats page. ISR cost is a
  few cycles per fire; ~50 B RAM.
- **SensorEgg wireless EGT (proof of concept).** The logger passively
  scans for the DovesSensorEgg — a wireless thermocouple pod that
  broadcasts EGT + cold-junction temperature in BLE advertising packets
  (protocol `PW-ADV-1`, 14-byte manufacturer data, ~10 Hz). Passive
  observer only: no SCAN_REQ, no connection, no GATT link to the egg, so
  the scanner cannot contend with the Insta360 X4 camera link for TX
  airtime. Pairing is a hardcoded MAC (`SENSOREGG_MAC` in `sensoregg.h`);
  the all-zeros default accepts any egg matching the payload magic (POC:
  exactly one egg exists). Payload parsing + staleness rules live in the
  host-tested `sensoregg_protocol` pure unit.
- **DOVEX columns `Temp1` / `Junction1`** (degC, appended after
  `accel_z`). A stale link (>1 s) or an egg-reported invalid probe logs
  the literal `nan` — a dropout is a visible gap, never a held flat line
  (which would be indistinguishable from real data). Old logs and readers
  are unaffected; the egg fields can never cause a GPS row to be skipped.
- **Temp1 race page** after the tachometer page: big EGT (degC), small
  cold-junction + `rf:` link-status subtext, `---` when the egg is
  silent, `*TC FAULT*` header when the egg reports an open/faulted probe.

### Changed
- **USB behavior with onboard charging disabled (i.e. by default).** A
  cable is now treated as a host/data connection rather than a charge
  session: plugging into a powered-off device boots it normally instead of
  landing straight on the charge screen, and the main menu keeps its full
  5-minute idle window while plugged in. Shutdown still parks in the
  charging loop while VBUS is present regardless of the flag — VBUS is an
  always-armed System OFF wake source on the nRF52840, so powering down
  with the cable in risks an immediate wake-reset loop. That park is a
  hardware constraint, not a charging feature.
- **DOVEX `Temp1` / `Junction1` are written on every build.** With the
  SensorEgg POC compiled out they log the literal `nan`, so logs from the
  master and beta channels have identical column layout.
- **GPS serial pipeline hardened against BLE radio load (dropped-PVT
  fix).** SoftDevice radio interrupts (SensorEgg scan windows, camera
  connection events) can defer the TIMER3 GPS drain; at 57600 baud the
  core's stock 64-byte Serial1 ring gave only ~1 ms of deferral slack
  before bytes were silently lost (~0.9% of 25 Hz PVT frames in the
  field). Two changes: the drain now runs every 5 ms instead of 10
  (`GPS_DRAIN_INTERVAL_US`), and the core ring is grown to 256 bytes via
  a required `-DSERIAL_BUFFER_SIZE=256` build flag (~44 ms of slack;
  +384 B RAM). `project.h` fails the compile with instructions if the
  flag is missing, so a stock IDE build can't silently reintroduce the
  bug — see CONTRIBUTING.md "Local build flags".
- **SensorEgg scan duty reduced 60% → 44% (dropped-PVT fix, part 2).**
  The scanner now listens 40 ms out of every 90 ms (was 60 of 100). The
  wider-than-spec 60 ms window existed to break adv/scan phase-lock, but
  that job moves to the off-100 ms interval: 90 ms scan vs the egg's
  ~100 ms advertising sweeps their relative phase ~10 ms per cycle, so a
  deaf-zone park escapes in under half a second — invisible at the 1 s
  staleness rule. Less radio time in SoftDevice scan windows means less
  deferral of the GPS drain ISR. Camera connection parameters are
  deliberately untouched (we're the peripheral; the X4 dictates the real
  interval, and the 10 Hz GPS heartbeat needs the short interval).
- **Camera recording requires 1500+ RPM sustained for 5 s.** The record
  start gate moved from the 500 RPM wake threshold to a dedicated
  `kRecordRpmThreshold` (1500), held continuously for the full 5 s delay —
  any dip below restarts the clock. Pull-start cranking registers real
  ignition pulses above 500 RPM, which could start a camera recording
  during a failed start; cranking cannot sustain 1500. Camera wake and the
  30 s engine-off stop keep the 500/300 hysteresis band.
- **PVT callback math moved off software doubles.** The nRF52840's FPU
  is single-precision; `double` is software-emulated. The 25 Hz PVT
  callback now computes altitude/speed/HDOP/heading/accuracy as `float`
  reciprocal multiplies (lat/lng stay `double` — 1e-7° needs the
  precision). No logged or displayed digit changes at the precisions
  used; the sim lap oracles reproduce the hardware fixture to the exact
  millisecond. Also deduplicated a triple `toDegMin()` call in the
  camera RMC builder (byte-identical output, golden-pinned).
- **SensorEgg temperatures display in Fahrenheit.** The Temp1 race page
  (big EGT + junction subtext) and the camera bench page's `egg:` soak
  readout now render in °F, converted at display time via the host-tested
  `sensoregg_protocol::celsiusToFahrenheit()`. DOVEX logging is unchanged
  (`Temp1`/`Junction1` stay Celsius). A C/F display setting will follow
  in a later release.
- **BLE core now starts at boot** (was lazy — first camera/transfer use)
  so the SensorEgg scanner is always listening. Idle power draw increases
  accordingly; GATT service registration order is unchanged.

### Fixed
- **Zombie SensorEgg no longer reads as a live link (field incident
  2026-07-19).** BLE radios rebroadcast the last advertising payload
  autonomously, so an egg whose application hangs keeps beaconing frozen
  data at 10 Hz — the logger showed `rf: OK` with a value that never
  updated, and would have logged a flat line indistinguishable from real
  data. The logger now watches the payload's sequence counter (the app's
  only sign of life, via the host-tested wrap-safe
  `sensoregg_protocol::SeqMonitor`): if packets arrive but the sequence
  hasn't advanced within 1 s, readings go NaN (`nan` in the log, `---` on
  the display) and the Temp1 page shows `rf:HUNG` — the egg needs a power
  cycle.
- **Menu idle shutdown ignored button activity.** The 5-minute main-menu
  idle timer read the buttons' `pressed` flags at a point in the loop where
  they are always false (set later by `readButtons()`, cleared by
  `resetButtons()` before the next iteration), so navigating the menu never
  reset the clock and the device powered off 5 minutes after menu entry
  regardless of activity. The timer now anchors on the button debouncer's
  persistent `lastPressed` stamps. Regression-tested by the new
  `--two-session` sim oracle mode in CI (the mid-break shutdown it used to
  cause kept session 2 from ever entering race mode).
- **Track detection silently degraded to Lap Anything when logging started
  first.** `SD_ACCESS_TRACK_PARSE` was denied while `SD_ACCESS_LOGGING`
  held the card — but logging holds it for the entire race session, so any
  boot where the log file was created before the 1 Hz track-detect parse
  (typical tach-wake with a warm GPS) lost course detection for the whole
  session. Track parse / settings reads now nest under the logging hold
  without taking ownership (`sd_access_policy::ownerAfterAcquire`) — they
  run on the same main-loop task with their own file handles, so the
  exclusion never protected anything. Policy change covered by host unit
  tests.
- **Pull-start / engine-kill lockup (field incident 2026-07-19).** A failed
  first start or killing the motor before GPS acquired its time lock left
  the device apparently frozen: pinned to the RPM page, all buttons dead,
  no watchdog reset. Root cause: the GPS-lock hold (which pins the UI while
  a race session waits for a lock to create its log file) latched on any
  tach pulse — pull-cord ignition blips included — and had no engine-off
  release, while its only automatic session-enders were blocked (3-minute
  auto-idle grace, and full auto-idle suppression once the camera was
  recording). Fixes: the hold now releases after 10 s of engine-off (the
  session stays active and navigable), the pinned tach page shows
  `WAITING GPS LOCK..` instead of pinning silently, and auto-idle may end
  a still-fileless session even while the camera records.
- **SensorEgg reception flapping** (1 s of readings, then 1–30 s of
  `NA`/`nan`, seen on the first bench soak). Three scanner fixes: an
  inline manufacturer-ID filter (`filterMSD(0xFFFF)`) so ambient BLE
  packets are rejected inside Bluefruit instead of pausing the scanner
  for a deferred-callback round trip each; a 60 ms scan window (was
  40 ms) plus an off-100 ms egg advertising interval so the equal
  100 ms adv/scan periods can no longer phase-lock the egg into the
  scanner's deaf zone for seconds at a time; and a 30 s self-heal that
  restarts a silently-halted scanner (a lost deferred rx callback
  otherwise kills scanning forever with no error).

## [3.0.0] - 2026-07-17

This release rolls up the entire BETA cycle since `2.2.3`: hands-free
Insta360 X4 camera auto-record, USB mass-storage transfer, a full nRF52
System OFF shutdown/wake redesign, a MyChron-style GPS status boot page,
on-device SD formatting for blank/soldered-in modules, per-device log
labeling, and a complete browser/WASM simulator built from the real
firmware — on top of the code-review hardening and CI supply-chain
pinning that were originally scoped for `2.3.0`. The version is bumped to
**3.0.0** because the sleep model changes to a full power-down, two
user-visible modes are removed (the Wokwi target; the sleep-time periodic
GPS fix), and the BLE file-command protocol adds `BUSY` back-pressure —
all breaking under this project's semver policy.

### Added
- **Insta360 X4 camera auto-record (remote emulation).** The device
  emulates the physical Insta360 GPS Remote as a pure BLE **peripheral**
  to drive an X4 hands-free. Engine start (RPM > 500 held 2 s) wakes a
  paired, powered-off camera with the remote's manufacturer-data
  advertisement carrying the camera's serial — byte-for-byte the genuine
  remote's payload, **X4-confirmed** (captured with nRF Connect and
  replayed to wake a sleeping X4; flags `0x05`, serial at mfg[14..19]).
  The camera connects back to *us* and subscribes to our `ce82` button
  characteristic, and **all** control rides `ce82` notifications exactly
  like the real remote: recording toggles via the shutter button (the FSM
  tracks record state so a mid-session reconnect never blind-toggles), and
  power-off streams the remote's 3-second power hold. Pairing captures the
  camera's 6-character serial (new `camera_serial` setting; manual-entry
  fallback) from the new main-menu **Camera** page, which also has a bench
  **Test** menu (*Wake / Record / Power Off*) with live `R:UP+` / `Adv`
  status. The single BLE peripheral slot is shared with the file-transfer
  service via an explicit `bleOwner`, so a camera link can never trigger
  the transfer auto-reboot; the link is Just-Works bonded; the FSM is a
  telemetry consumer (logs are byte-identical with the feature on or off,
  save the one deliberate 30 s-engine-off log-session end) and BLE comes
  up lazily, so unpaired users pay nothing. The in-camera GPS overlay
  rides the remote channel: a Wireshark capture of the genuine
  remote↔camera link revealed the remote streams GPS on `ce82` at **10 Hz**
  as a (non-standard, signed-longitude) NMEA-RMC frame — so the firmware
  now streams that continuously while the camera is connected (it doubles
  as the remote's liveness heartbeat; status `V` with no fix, never
  silent), golden-tested byte-for-byte against the capture. **GPS still
  logs to SD** exactly as before, independently. All lifecycle timing
  lives in a host-tested pure FSM; the frame bytes in a host-tested
  protocol unit with golden tests.
- **USB mass-storage file transfer.** The Transfer screen now opens a
  submenu offering **Bluetooth** (the existing BLE file-transfer flow,
  unchanged) or **USB**. Choosing USB presents the SD card to a connected
  computer as a standard drive (TinyUSB MSC) for drag-and-drop of track
  files and logs — no companion app required. The drive is opt-in: it only
  enumerates while on the USB page, so normal plug-in/charging is unchanged.
  Exiting USB mode reboots the device so the firmware remounts a clean
  filesystem after host edits. USB transfer holds the SD card exclusively
  via the access mutex (new `SD_ACCESS_USB_MSC` mode), so it cannot collide
  with logging, replay, or BLE.
- **Blank-module first-boot safety.** Aimed at soldered-in SD modules that
  can never be pre-loaded or reformatted on a PC. The `/TRACKS` folder is
  now created automatically when missing (at boot and before a BLE track
  upload) — previously every `TPUT` to a blank card failed with
  `TERR:WRITE_FAIL` until the card was hand-populated. And when the card
  responds but has no mountable FAT volume (factory-blank or corrupted
  filesystem), boot now lands on an **SD format page** instead of the
  dead-end FAULT screen: hold Select for 3 s (live countdown, release
  restarts the window) to format the card FAT16/32 on-device, after which
  the device reboots, mounts the fresh volume, and creates default
  settings — first boot then proceeds normally and tracks can be synced
  over Bluetooth. Five minutes idle on the page powers the device down;
  a dead/absent card still shows the FAULT page.
- **GPS status boot page (MyChron-style).** Every boot now lands on a
  satellite status page after the splash instead of the main menu: the
  top half shows used-in-solution/tracked satellite counts, HDOP, lock
  state, constellation mode and battery;
  the bottom half draws one vertical signal bar per satellite (height =
  carrier-to-noise, from UBX-NAV-SAT). During the page the GPS runs a
  5 Hz status config; leaving it switches to the 25 Hz PVT-only race
  config. The page **holds but never locks**: any button skips it
  immediately, and once a stable lock (position fix + fully-resolved
  time, held 3 s) is acquired it auto-advances. It exits to the main
  menu — or straight into race mode with logging when the engine-start
  (tach) wake booted the device or the engine is running. Five minutes
  with no lock and no engine activity powers the device back down. A GPS
  that fails to initialize is re-probed up to 3 times in the background
  and surfaced as `NOT DETECTED` / `CHECK WIRING` instead of failing
  silently.
- **`device_name` setting to label logs per device.** A new persistent
  setting identifies which unit produced a log — handy when dumping logs
  from a fleet. On first boot (or upgrade) a friendly default is generated
  by picking two of twelve racing-adjacent words at random (e.g.
  `ApexTurbo`); editable on a computer or over BLE like any other setting.
- **`device_name` recorded in the DOVEX header.** The session metadata line
  now carries the logging device's name as a new trailing column. The column
  is appended after `optimal_ms`, so older readers ignore it and the firmware
  reads pre-existing logs (no column) as an empty device name — fully
  backwards compatible with the reserved 1 KB header.
- **Simulator host build (`BirdsEye/sim/`, internal).** The real firmware
  sources now also compile and run on a desktop toolchain under the `SIM`
  flag — one concatenated translation unit against an Arduino/nRF52 shim,
  an in-memory SD card (fixed settings + example track baked in), a
  host-driven virtual clock, and the real DovesLapTimer/CourseManager
  library, with BLE/camera/USB/OTA stubbed out. A new `sim-build` CI
  workflow boots the firmware for 60 virtual seconds and verifies two
  runs are byte-identical, so the `SIM` flag can't silently rot. This is
  the foundation for the browser (WASM) simulator; no firmware behavior
  changes.
- **Simulator pixel-perfect display (internal, sim Phase 2).** The sim
  now renders through the REAL Adafruit display stack (GFX 1.12.6 →
  GrayOLED → SH110X 2.1.14, pinned) with the hardware boundary shimmed at
  the two BusIO device pointers — every framebuffer pixel comes from the
  real `drawPixel()`. Adds a zero-copy framebuffer getter + FNV-1a frame
  hash, a dependency-free PNG frame dumper, and 8 committed golden page
  fixtures (hash + expected page id, captured by walking the real menus)
  that CI verifies on every PR; rendered frames are uploaded as a CI
  artifact. No firmware behavior changes.
- **Simulator inputs + lap-timing oracle (internal, sim Phase 3).** The
  sim now drives the firmware at the same boundaries the hardware uses:
  GPS frames are injected as real `UBX_NAV_PVT_data_t` structs straight
  into `onPVTReceived()` (struct and JSON spellings), the tachometer is
  synthesized pulses through the real falling-edge ISR at exact virtual
  microseconds, and accelerometer traces ride the IMU shim. A CI oracle
  test streams a synthetic constant-speed OKC lap trace — lap period
  exact by construction — through the whole real pipeline (boot GPS
  page → auto race entry → track proximity detection → CourseDetector
  picking "Normal" → DovesLapTimer) and requires every lap within one
  GPS frame (40 ms; observed within 1 ms). The same driver's `--dovex`
  mode replays a hardware-recorded log against its own header lap list.
  The sim's bundled OKC track fixture is now the HackTheTrack object
  format (`courses[]`), so proximity detection and course ranking work.
- **Simulator hardware-session oracle (internal, sim Phase 3b).** A real
  device-recorded OKC session (`sim/fixtures/okc_tillotson_1.dovex`,
  13 laps) is now replayed through the sim in CI and the sim's
  DovesLapTimer must reproduce the lap list from the file's own header —
  it currently matches all 13 hardware lap times to the exact
  millisecond. This is the definitive same-code-same-answer check for
  the simulator's fidelity.
- **Simulator WASM build (internal, sim Phase 4).** The sim now compiles
  to a browser module (`emcmake`; Emscripten 3.1.61 pinned in CI):
  `birdseye-sim.mjs` (stable public wrapper) + `birdseye-sim-core.{mjs,
  wasm}` + `version.json` (firmware sha, DovesLapTimer sha, display-lib
  versions). Full API contract v1 in `BirdsEye/sim/API.md` — framebuffer
  view + FNV-1a hash, JSON PVT injection, RPM synthesis, state/version
  JSON, VFS readFile/listFiles, and a true-fresh-boot async `reset()`
  (module re-instantiation). A standalone `test.html` harness boots the
  firmware in a browser and replays real `.dovex` files; a node smoke
  test gates CI (`sim wasm build` job) and the dist folder is uploaded
  as the `birdseye-sim-wasm` artifact. The wasm module renders
  byte-identically to the native golden fixtures (same frame hashes).
  Artifacts are vendored into DovesDataViewer (`public/sim/`).
- **Simulator boot-sequence capture (internal, sim).** `sim_init()` now
  records deduplicated framebuffer keyframes (with virtual timestamps)
  at every in-`setup()` `delay()` boundary — the splash and boot pages
  that were previously invisible to the host because `setup()` runs as
  one call. Exposed as `getBootFrames()` in the wasm API (contract v1
  addition) so the viewer can play the real power-on sequence.

### Changed
- **Sleep is now a full shutdown (nRF52 System OFF).** Replacing the
  software sleep loop, the device tears everything down and powers off
  to µA-level System OFF; a tachometer pulse (engine start), any button,
  or plugging in USB wakes it with a fresh boot, making a power switch
  unnecessary. The engine-start wake boots through the GPS status page
  and auto-enters race mode; wake cause is decoded from the reset-reason
  and GPIO latch registers. **Charging is the one exception**: while USB
  power is present the device stays in a live charging loop (software
  holds the fast-charge pin) — screen on for 10 s then dark, any button
  fully wakes to the main menu, and unplugging powers off. USB connected
  on the main menu now enters the charging loop after 60 s of button
  inactivity (previously immediate sleep), so the device remains usable
  for replay/transfer while plugged in.
- **Camera auto-record is a simple, RPM-driven lifecycle.** Recording is
  not gated on a GPS lock and does not stop on a speed+engine combo
  with a cooldown/power-off tail. Instead: the engine starting wakes+connects
  the camera; ~5 s of sustained RPM starts recording (one shutter); 30 s of
  engine-off (RPM only — a stationary but running grid idle keeps rolling)
  stops recording (one shutter) **and** ends+saves the race log session,
  returning to the menu. The camera then enters a **watching** state — it
  stays on and connected, so a brief on-track stall recovers straight back
  into recording when RPM returns — and powers off only when the device
  sleeps. GPS still streams to the camera the whole time (voided RMC until a
  lock, real data after). While the camera is recording, the speed-based log
  auto-idle yields to it; with no camera paired, logging is unchanged.
- **SD SPI clock raised during file transfers.** While a BLE or USB
  mass-storage transfer is active the SD card is clocked at 8 MHz (4x the
  normal 2 MHz), reverting to 2 MHz afterward. Transfers only happen parked
  with the motor off, so the ignition-EMI rationale for the slow clock doesn't
  apply — this lifts the USB drag-and-drop ceiling from ~250 KB/s. Falls back
  to 2 MHz automatically if the fast re-init fails.
- **GPS boot connection hardening.** Boot now sends the u-blox
  backup-mode wake byte before probing (a module left in backup mode by
  the shutdown wakes correctly), probes the configured 57600 baud first
  (warm boots connect near-instantly; the old fixed 2.25 s boot delay is
  only paid when nothing answers), and validates that PVT data actually
  flows within 5 s of boot — recovering via the existing baud-recovery
  ladder if the module answered the probe but was silently misconfigured.
- **CI now controls which DovesLapTimer the firmware is built against.**
  Builds targeting (or running on) the `BETA` branch track the library's own
  `BETA` branch, so the two beta channels move together; `master` CI and the
  release/tag builds pin a known-good tag instead of floating on
  the library's default-branch tip. Bump the pin deliberately when a new
  library release is validated — this release moves that pin from `v4.1.0`
  to **`v4.2.0`**.
- **Simulator flag renamed: the old Wokwi define is now `SIM`** at every
  site, ahead of the browser/WASM simulator work. All conditional behavior
  carries over unchanged (bare-SdFat type, smaller JSON buffer, WDT skip, fixed battery
  voltage, plain-reset shutdown), except the dead Wokwi GPS setup branch
  (`myGNSS.begin(gpsStream)` at 19200), whose body is now a placeholder
  that just sets `gpsInitialized = true` — the simulator will inject PVT
  data via the real `onPVTReceived()` callback instead. `SIM` is never
  defined in normal firmware builds; no hardware behavior changes.
- **SIM builds now use the hardware's 4 KB track JSON buffer** (was a
  1 KB Wokwi-era carve-out inside `#ifdef SIM`). The smaller buffer
  silently truncated real track files, breaking track parsing in the
  simulator; hardware builds are byte-for-byte unaffected (always 4 KB).

### Removed
- **(Breaking) Wokwi simulator files** (`BirdsEye/diagram.json`,
  `BirdsEye/libraries.txt`) — they described a dead Wokwi/Arduino-Mega
  target with the wrong display (SSD1306 vs the shipped SH1106G) and the
  wrong GPS library (Adafruit NMEA vs SparkFun UBX). A WASM simulator
  built from the real firmware replaces them.
- **(Breaking) 24-hour periodic GPS fix during sleep** — nothing runs
  during System OFF to schedule it; the GPS warm-starts on wake instead.
- **RPM sleep-wake latch (`tachHavePeriod` / `TACH_SLEEP()`)** —
  superseded by the tach pin's GPIO SENSE wake from System OFF.

### Fixed
- **Boot hang on "Initializing..."** introduced by the GPS boot probe
  ladder: it called `Serial1.end()` before the port had ever been opened,
  and the nRF52 core's `Uart::end()` spin-waits on stop events a
  never-enabled UART can't produce — hanging `setup()` forever (before
  the watchdog is armed). Baud switches now go through a guard that only
  closes a port we actually opened.
- **Watchdog resets from the GPS status page** (device reboots a few
  seconds after boot): the GPS connection probes and the baud-recovery
  path could block past the ~4 s hardware watchdog. A failing
  `myGNSS.begin()` is 3 internal ping retries at the library's 1100 ms
  default (~3.3 s, un-pettable), and a recovery on a slow-responding
  module ran up to 11 back-to-back VALSET/ACK exchanges with no pets at
  all. All probes now use a 550 ms maxWait (halving worst-case blocking)
  and every blocking GPS exchange in the probe/recovery/reconfigure
  paths is bracketed by watchdog pets. The status page also shows an
  uptime readout so any remaining reboot can be timed against the GPS
  watchdog (5 s) and re-detect retry (10 s) schedules.
- **Camera record state is confirmed from the camera, not just believed.**
  The shutter is a stateful toggle, so a lost or mistimed frame used to
  *invert* our belief and stop a live recording (or start one in the paddock).
  A Wireshark capture of the genuine remote link showed the camera reports its
  state implicitly through its `0x10` display-string frame — a live
  `.HH:MM:SS` timer while recording, the mode/battery string when idle (the
  `0x02` status word is not reliable). The firmware now parses that timer and
  **reconciles** its record belief against it: on reconnect it adopts the
  camera's real state instead of blind-toggling, and if the camera reports
  idle while we think we're recording it re-asserts the shutter once. The
  belief is preserved (not cleared) whenever the camera is unreachable, so a
  dropped link mid-session can never invert on reconnect. The bench **Test**
  page gains a `rec:yes/no` state (the camera's own timer; `rec:--` when there
  is no fresh observation) and a `G:SYNC` / `G:V`
  GPS indicator so the link can be verified end-to-end. (Parser is golden-
  tested in the `insta360_protocol` unit; the reconcile in the `camera_fsm`
  unit.)
- **Camera powers off on sleep instead of running all night.** Entering
  sleep armed the streamed power-off hold and then immediately disconnected —
  but the loop parks on sleep, so the hold was never serviced and *zero*
  power-off frames were sent. Sleep entry now streams the hold synchronously
  (feeding the watchdog) before dropping the link.
- **A nearby paired camera no longer reboots the logger out of a transfer
  session.** The radio has one address, so a bonded X4 can connect to the
  transfer advert and get routed as "the phone"; its sub-second drop hit the
  transfer auto-reboot, kicking the user out of Bluetooth/USB transfer
  repeatedly. The reboot is now gated on the peer actually having used the
  file/settings/OTA service — a camera that only vets our GATT and leaves is
  ignored. Relatedly, exiting Bluetooth no longer leaves a stale transfer
  advert on air (`restartOnDisconnect` is disarmed before the teardown
  disconnect), which had let a phone reconnect into a mute session and
  blocked camera auto-record until a power cycle.
- **A camera that connects but never subscribes no longer loops forever.**
  The ce82 subscribe-timeout re-advertised without counting attempts, so a
  stale bond (encryption never comes up) span connect→timeout→re-advertise
  indefinitely. It is now bounded — after a few cycles the FSM gives up back
  to IDLE.
- **Camera Pair/Test menus scroll the right way.** The new pages render a
  static top-to-bottom list like the main menu, but weren't in the
  direction-reversal set, so the first "down" press wrapped to the last item
  (once landing on Unpair). They now move with the buttons.
- **ce82 subscription is cached off the hot loop.** The subscription check was
  a SoftDevice round-trip called ~500×/s (per loop + per GPS tick); it is now
  latched from the CCCD callback (with a low-rate re-read to catch a bonded
  peer's silent sys-attr restore), keeping the 25 Hz logging loop clear.
- **Camera Power Off streams the held-button frame — decoded from a
  live remote capture.** A genuine remote's ce82 traffic (nRF Connect,
  2026-07-10) showed two things we had wrong: the button frame's byte[4]
  is a running sequence counter the remote steps by 2 with every frame
  (we hardcoded `0x00`), and **power-off is a held button** — the remote
  streams the 3-second-hold frame continuously (fresh seq each) until the
  camera powers off, rather than sending one frame. We now stream the
  hold non-blockingly for ~3.5 s (or until the camera drops the link,
  which is it powering off), with a per-frame sequence counter. ce82 is
  also now NOTIFY-only, matching the captured remote's GATT. (The
  captured shutter/mode/power-tap frames confirm our other button byte
  patterns exactly.)
- **Camera Power Off no longer fails silently — ce82 sends honor the
  camera's subscription and report failures.** The power-off button frame
  was a fire-and-forget notify behind two invisible gates: it returned
  silently with no remote link, and a notification to a camera that never
  wrote the ce82 CCCD (or subscribed for *indications* rather than
  notifications) was discarded by the stack while the UI showed nothing.
  ce82 sends now pick notify vs indicate from the actual subscription,
  return a real result, and the bench-test menu shows *why* a Power Off
  failed ("run Connect first" / "camera not subscribed" / "rejected by
  stack"). The test page's R status gains a `+` when the camera has
  subscribed to buttons (`R:UP+` = deliverable; `R:UP` = connected but
  ignoring us), and ce82 CCCD writes are traced to serial for bench
  diagnosis.
- **Wake advert matched byte-for-byte to the genuine GPS Remote —
  X4-confirmed ground truth.** A real remote was captured with nRF
  Connect against the camera, and replaying its advertisement from a
  phone woke the sleeping X4 — making the packet authoritative rather
  than reference-derived. Our transmission differed by exactly one byte:
  the Flags AD is `0x05` (LE Limited Discoverable + BR/EDR Not
  Supported), not the `0x1A` inherited from the ESP32 replication. The
  scan response now also matches the real remote (Appearance 0x0180
  "remote control" + name — previously name only), and the paired
  camera-mode connectable advert is unified onto this same
  remote-identity packet (it is the only advert a genuine remote ever
  transmits, and what the camera's reconnect scan expects) — the
  invented name+service advert is now used only for the unpaired pairing
  flow, where no serial exists yet for the manufacturer block.
- **Camera wake advert was garbled on air by a BLE core bug — all adverts
  now transmit as fixed 31-byte packets.** Bluefruit 0.21.0 (the version
  in the Seeed board package; fixed upstream in Adafruit 1.7.0) freezes
  the advertising packet lengths at whatever the FIRST advert of the
  boot carried (`_start()` uses a function-local static), so any later
  advert of a different length went out truncated or with a stale tail —
  a malformed PDU every receiver silently discards while the API reports
  success. In practice: after the 28-byte connect advert ran once, the
  31-byte Insta360 wake advert lost its last 3 bytes on air and could
  never wake the camera. Every advert (transfer, camera wake, camera
  connectable) is now zero-padded to exactly 31+31 bytes (spec-legal)
  via a shared `bleAdvFinalizePadded()` before start, making the frozen
  length always correct. The wake path also skips (with a debug note)
  when the camera already holds the peripheral slot, instead of failing
  the connectable start with `NRF_ERROR_CONN_COUNT`. *Camera-side note
  from research:* on the X4, Bluetooth Wakeup is armed only when
  **QuickCapture is OFF** — with QuickCapture on, the powered-down
  camera's radio never scans and no beacon can wake it.
- **Camera R-link diagnosis + bench advert re-arm.** The camera has been
  observed connecting to the remote service intermittently — sometimes
  dropping faster than the display refresh, invisibly. R-link connects
  and disconnects (with the HCI reason code, which says who ended the
  link and why) are now traced to serial, and in the bench-test menu the
  connectable remote advert automatically re-arms whenever the R-link is
  down — the camera retries on its own schedule and could previously
  only reconnect if the tester pressed Connect at the right moment.
- **Main menu scrolls — the Camera entry is reachable again.** The 4-item
  main menu was drawn as four full-height rows filling the panel's nominal
  64 px exactly, and the last row (Camera) was cut off on real hardware.
  The menu now shows a 3-row window that follows the selection (same
  pattern as the replay file list) with a `v more` scroll hint on the
  spare bottom line.
- **USB mass-storage exit no longer risks truncating a host write.** Exiting
  USB mode syncs the card and reboots, but `setUnitReady(false)` only stops
  *new* SCSI commands — a `WRITE10` already in flight keeps calling the write
  block callback on the USB task. The exit now waits (bounded to 1 s) for the
  write callback to go quiet before syncing and resetting, so a reset can't
  cut an in-progress `writeSectors()` and leave a truncated file or an
  inconsistent FAT.
- **Selecting USB storage with no cable plugged in no longer reboots the
  device.** `USB_MSC_ENABLE()` had no VBUS precondition and the parked USB
  loop reads "VBUS absent" as "cable pulled" on its first iteration, so
  choosing USB before plugging in instantly reset the unit. USB mode now
  requires VBUS: the menu shows "Plug in USB cable first!" instead of
  entering (and the enable path bails defensively too, taking no SD lock and
  not enumerating).
- **USB mass-storage no longer races the host for the SD card.** While the
  drive was mounted the main loop kept running `GPS_LOOP()`,
  `trackDetectionLoop()`, auto-idle, etc., so the firmware and the host PC
  could both drive the FAT — corruption was prevented only as a side effect
  of the access mutex denying those acquires, not by design. The loop now
  parks while `usbMscActive` (mirroring the BLE branch): GPS/tach/lap/SD
  processing is skipped entirely, only the Exit button and the status page
  are serviced, so the host owns the card uncontested.
- **Unplugging the USB cable now exits mass-storage mode.** Previously the
  only way out was the on-device Exit button; pulling the cable (the natural
  way to "finish") left the device stuck `usbMscActive` — holding the
  `SD_ACCESS_USB_MSC` lock and the EMI-unsafe 8 MHz SD clock indefinitely,
  so a subsequent drive would silently fail to log. The parked loop now
  watches VBUS and reboots out of USB mode when the cable is removed.
- **Simulator: center button in race mode now switches pages** (pace
  while moving, best lap when stopped) exactly like the hardware. The
  old Wokwi-era `#ifdef SIM` carve-out toggled panel inversion instead —
  invisible in the simulator (inversion happens in the panel, not the
  framebuffer), so the button read as dead. Hardware behavior unchanged;
  the now-unused `displayInverted` global is removed.
- **I2C bus recovery no longer risks a reboot loop.** `i2cBusRecover()`
  re-inits Wire and the OLED over I2C, which can block if ignition EMI is
  still glitching the bus — and it never fed the watchdog, so the recovery
  routine itself could trip the 4 s WDT and reset, then re-trigger on the
  next boot. It now pets the watchdog before each blocking re-init step
  (matching the GPS baud-recovery hardening), and `safeDisplayUpdate()`
  recovers a hung bus immediately instead of waiting one more (also-slow)
  frame.
- **Logging init aborts cleanly if the SD card drops mid-header.** The DOVEX
  1 KB header pre-fill ignored each `write()` return, so a card dropping
  sectors during log creation could leave a truncated header region while
  the firmware still marked logging ready and streamed rows into it. The
  pre-fill now verifies every write and aborts the open (retrying next
  second) on a short write.
- **A mid-session SD write failure now tries to save the lap times.** When a
  data-row write fails (typical of a failing card/tray), logging stops
  cleanly as before — but the reserved header is now written first, so the
  session's lap list and best/optimal times survive instead of being lost
  with the session.
- **`buildTrackList()` now arbitrates SD access.** The track-list/manifest
  rebuild walked the `/TRACKS` directory with raw SdFat calls and no access
  mutex, the lone SD consumer that didn't — leaving a window where a BLE
  track upload/delete completing during a logging teardown could touch SdFat
  from two tasks. It now holds `SD_ACCESS_TRACK_PARSE` for the walk and
  checks the directory open.
- **Track detection no longer throttles the whole main loop.** The manifest
  scan (O(N) software-double haversine, several ms at the 200-entry ceiling)
  was gated only on `gpsData.fix`, which stays true between PVT updates — so
  it ran every ~250 Hz loop iteration instead of "every GPS fix" as
  documented, dragging the loop rate down while hunting for a track. The
  scan is now throttled to 1 Hz, which is still instant at driving pace.
- **Tach ring buffer can no longer be lapped during SD stalls.** The pulse
  ISR advanced the ring head unconditionally; an SD GC stall (the documented
  100 ms–2 s, the same reason the GPS serial ring exists) at racing RPM
  overruns the 16-entry buffer, breaking the ring invariant and producing a
  confident-but-wrong RPM that was logged to CSV and fed the >500 RPM
  auto-race trigger. The ISR now checks full and drops the pulse instead,
  flagging the gap so `TACH_LOOP()` discards the one period spanning it —
  the Kalman estimate coasts briefly rather than going silently wrong. The
  filter math itself moved to the host-tested `tach_filter` pure unit.
- **GPS baud recovery no longer risks tripping the 4 s hardware watchdog.**
  `GPS_BAUD_RECOVERY()` can block for up to three ~1.1 s module probes plus
  ~500 ms of delays — against a genuinely hung GPS that out-waited the WDT,
  causing a reset → re-setup → recovery → reset boot loop. It now pets the
  watchdog before each blocking probe (same treatment `fwStageToFlash()`
  already had).
- **Sleep mode actually sleeps now.** The tach ISR latched `tachHavePeriod`
  on the first engine pulse since boot and nothing ever cleared it, so every
  sleep entry (long-press, 5-min menu idle, USB) instantly bounced through
  the RPM-wake path back into race mode **with logging enabled** — the
  device would silently start a new session and drain the pack overnight.
  `enterSleepMode()` now calls the new `TACH_SLEEP()`, which re-arms the
  wake trigger and drops stale ring-buffer/Kalman state; the next *real*
  pulse still RPM-wakes straight into race mode as designed. (Superseded
  within this release by the full System OFF shutdown, above.)
- **Lap times under 100 ms-fraction rendered wrong on the live pages.** The
  current-lap, best-lap, and optimal-lap pages appended the millisecond
  zero-padding *after* the value, so `1:23.007` displayed as `1:23.700` (a
  693 ms error), and the lap-history list did no padding at all (`1:5.7`).
  All six divergent inline copies of the ms → `M:SS.mmm` math are replaced
  by one host-tested `lap_format` unit; the replay page's already-correct
  rendering is unchanged, and the lap list now shows zero-padded
  `M:SS.mmm`. (Cosmetic side effect: once a lap passes one minute the
  big-font live pages now zero-pad the seconds — `1:05.007` rather than the
  old `1: 5.007` — same field width, so the column stays stable.)

### Security
- **SD card arbitration race fixed — a BLE client in radio range could
  corrupt the card.** `acquireSDAccess()` was a non-atomic check-then-set on
  a shared flag, and several BLE commands (`LIST`, `GET:`, `DELETE:`,
  `TLIST`, `TGET:`) ran SdFat directly in the Bluefruit callback task —
  concurrently with the main loop's 25 Hz session logging. Overlapping
  commands could close a file mid-read, delete the file being streamed
  (`DELETE:` took no lock at all), or interleave two SdFat operations:
  FAT corruption, lost session logs, or an SPI wedge. Now: lock
  transitions are atomic (FreeRTOS critical section; the grant/deny table
  is the new host-tested `sd_access_policy` unit), all five commands are
  deferred to `BLUETOOTH_LOOP()` on the main loop like the
  settings/track/OTA commands already were, directory listings hold the
  lock for the whole walk, and `DELETE` takes the lock and refuses with
  `BUSY` while a transfer is streaming. Protocol impact: commands that
  arrive while another file command is still queued now get the existing
  `BUSY` / `TERR:BUSY` replies instead of executing concurrently.

## [2.2.3] - 2026-06-10

### Added
- **The OLED now shows a full-screen "UPDATING FIRMWARE / Do not power off"
  notice during an OTA apply.** The apply blocks the main loop (UI frozen) and
  ends in a reboot; previously the screen just sat on a stale page with no
  indication anything was happening. The notice stays up through staging and
  the swap until the new firmware boots and repaints; on a failed apply the
  normal 3 Hz display refresh replaces it automatically.
- **Beta OTA manifest now lists each variant's `.uf2`** (`builds[model].uf2`).
  The `.uf2` was already published to `beta/`, just not referenced — exposing
  it makes drag-and-drop bootloader (DFU-mode) recovery easy when an OTA fails.
- **Firmware OTA apply emits `FWDBG:*` breadcrumbs** (`APPLY`, `VBAT=<mv>`,
  `STAGE`, `ERASE=<pages>`, `ERASED`) over the status characteristic so a stall
  before `FWAPPLIED` can be pinpointed from the web app's raw notification log
  — apply entered? battery reading seen? staging/erase reached? The up-front
  staging-region erase is several seconds with no progress notify (and may run
  while BLE is still connected), so it is bracketed explicitly.
- **Beta / nightly firmware channel.** A new `beta` CI workflow builds both
  XIAO nRF52840 variants on every push to the `BETA` branch and publishes them
  to a `beta/` subtree on `gh-pages` — a second OTA channel that lives
  alongside the production one at the Pages root (the deploy's `keep_files`
  keeps the two from clobbering each other). No GitHub Release and no version
  tag are cut; these are throwaway debug builds you flash from your phone via
  DovesDataViewer's beta channel while at the track. `beta/manifest.json`
  mirrors the prod manifest shape (so the web client reuses one parser) plus
  `channel`, `commit`, and `branch` markers, and points at `beta/` asset URLs.
  Retention is **latest-only** — a single flat `beta/` slot, overwritten each
  push (no per-build history, unlike prod's `firmware/<version>/`).

### Fixed
- **Device now boots straight into the new firmware after an OTA apply
  (no more manual power-cycle).** The apply arms the bootloader-recovery
  magic (`GPREGRET = 0xA8`, OTA-DFU) before the destructive swap, but never
  cleared it on success — so after the RAM flasher's reset the bootloader saw
  the magic and parked in BLE DFU mode instead of booting the freshly
  installed app (blank/stale screen, odd USB device on the PC; a manual
  power-cycle cleared the register, which is why it booted fine afterwards).
  The RAM flasher now clears `GPREGRET` after a successful copy, immediately
  before its reset. An interrupted swap never reaches that line, so the
  recovery net is unchanged.
- **Firmware OTA self-flash swap never took effect — `FWAPPLIED` but still the
  old image after reboot.** The apply disabled the SoftDevice (`sd_softdevice_
  disable()`) with the web app *still connected* and ignored the return code.
  The SoftDevice won't cleanly disable while a link is up, so it stayed partly
  active, flash remained SoftDevice-protected, and the RAM flasher's raw NVMC
  erase/copy silently no-opped — but the final `SCB->AIRCR` reset still fired,
  rebooting into the intact old application. The apply now **disconnects the
  central and waits for the link to close** before disabling the SoftDevice,
  and **checks the disable return** — on failure it resets toward the armed
  bootloader-recovery flag instead of running a swap that can't write.
- **Firmware OTA apply was aborted by the BLE disconnect, so the update never
  installed.** After `FWAPPLY`, the web app disconnects to hand the device off
  to self-flash — but `BLUETOOTH_LOOP()` ran its disconnect teardown (which
  calls `fwReset()` to abort the OTA, then `NVIC_SystemReset()`) *before*
  `FW_OTA_LOOP()`, where the apply actually runs. So a disconnect at that point
  discarded the staged image and rebooted into the **old** firmware (reported
  as "applied OK, rebooted, still the old version"). The disconnect teardown
  now detects an in-flight apply (`fwApplyRequested()`) and skips both the abort
  and the reboot, leaving the install to `FW_OTA_LOOP()`, which owns its own
  reset. The SoftDevice is still up at that point, so the SD→flash staging and
  CRC re-verify proceed normally with the radio already gone.

### Changed
- **`FIRMWARE_VERSION` can now be overridden at build time.** `project.h`
  stringizes an optional `-DFIRMWARE_VERSION_OVERRIDE=<token>` build flag, so a
  beta build self-reports its exact commit over BLE as `<base>-beta.<gitsha>`
  (e.g. `2.2.2-beta.abcdef0`) — read the version off a device and you know
  precisely which nightly is on it. A normal build (prod release, plain IDE,
  `compile-sketch` CI) leaves the flag undefined and uses the literal base
  version, so nothing changes for production. The OTA image descriptor's
  `version` field was widened 16 → 32 bytes to hold the longer beta strings.

## [2.2.2] - 2026-06-08

### Fixed
- **`FIRMWARE_VARIANT` now follows the board you select in the Arduino IDE.**
  Previously, only the CI/release flags (`-DBIRDSEYE_BOARD_SENSE` /
  `-DBIRDSEYE_BOARD_NONSENSE`) set the variant; a plain IDE build with neither
  flag always reported `"sense"` regardless of the selected board, so a
  non-Sense unit flashed from the IDE mislabeled itself in its BLE DIS Model
  Number (and thus to the OTA update check). `project.h` now derives the
  variant from the Seeeduino core's `ARDUINO_Seeed_XIAO_nRF52840[_Sense]` board
  macro when no explicit build flag is present. The explicit CI flags still
  take precedence, and an unknown board still defaults to `"sense"`.

## [2.2.1] - 2026-06-08

### Changed
- **Firmware OTA: the target variant is now declared in the `FWBEGIN`
  handshake instead of inferred from the image bytes.** The command gains a
  third field — `FWBEGIN:<size>,<crc32>,<variant>` — where `<variant>` is the
  target board variant (`sense` / `nonsense`) that the web app derives
  authoritatively from the device's own DIS Model Number. The firmware
  compares it (case-insensitively) to its compile-time `FIRMWARE_VARIANT` and
  replies `FWERR:VARIANT` *before any upload* on a mismatch. The old image-byte
  scan at `FWAPPLY` (which misfired `FWERR:VARIANT` on correct sense→sense
  flashes) has been removed; the embedded image descriptor is retained for
  forensics only. **Breaking:** a web client that still sends the two-field
  `FWBEGIN:<size>,<crc32>` is rejected — the web side updates in lockstep.

## [2.2.0] - 2026-06-08

### Fixed
- **Logging no longer starts before the GPS has a real time lock.** File
  creation was gated only on `day > 0`, so before the module resolved UTC it
  would create a log named from its placeholder date (e.g.
  `20210307_0000.dovex`). That name was identical on every boot and, once a
  write was interrupted, the half-written file could no longer be reopened —
  producing a "Error saving log" fault that reproduced on every reboot. File
  creation now requires the module's `validDate + validTime + fullyResolved`
  flags, and `fix` now also requires `gnssFixOK`.

### Changed
- **Logging failures never drop out of race mode.** When a session is running
  with the engine turning but no GPS lock yet, the device now pins the user to
  the tachometer and waits, then begins logging and resumes normal race-mode
  navigation the moment a valid lock arrives. A failed log-file open is
  retried (throttled to 1 Hz) instead of faulting, and a mid-session write
  failure stops logging while the race continues — none of these show the
  full-screen "Please Reboot Device" fault anymore.
- Sketch sources moved into the `BirdsEye/` subfolder so the folder name
  matches `BirdsEye.ino` (Arduino IDE / arduino-cli requirement).
- DOVEX header read/write now goes through a single tested
  `dovex_header::format()` / `parse()` implementation. On-disk format is
  unchanged (byte-for-byte compatible with existing `.dovex` files).

### Added
- **SD-staged firmware OTA over the custom BLE file service.** Because
  Chrome's Web Bluetooth blocklist bans the Nordic legacy DFU service that
  `BLEDfu` exposes (and our sealed units have no pins to install a
  web-allowed Secure-DFU bootloader), the firmware can now update *itself*:
  the DovesDataViewer web app streams the new image to the SD card over the
  existing `0x1820` file service, the firmware CRC-32 verifies it, copies it
  into a free internal-flash region, and a RAM-resident flasher swaps it into
  the application region and resets. New `FW*` command/response protocol on
  `0x2A3E`/`0x2A40`: `FWBEGIN:<size>,<crc>` → `FWCRC:<crc>` handshake,
  `FWPUT:<size>` → `FWREADY` + raw chunks → `FWDONE` →
  `FWOK:<crc>`/`FWERR:<reason>`, then `FWAPPLY` → `FWSTAGE:<pct>` →
  `FWAPPLIED`. CRC is CRC-32/IEEE-802.3 (zlib), lowercase 8-char hex; the new
  host-tested `crc32` pure unit pins it to the web client's algorithm. The
  apply path is guarded by a battery-voltage check (`FWERR:BATTERY`), an
  embedded variant/magic check (`FWERR:VARIANT`), an in-flash CRC re-verify
  before the app region is ever erased, and a GPREGRET bootloader-recovery
  flag so an interrupted swap leaves the unit re-flashable over BLE. The
  request characteristic max length was raised to 244 to carry ~240-byte
  image chunks. See `docs/plans/0000-firmware-ota-phase0.md` for the apply-strategy
  decision and the hardware spikes that gate it. (The previously added
  `BLEDfu` buttonless Secure DFU service remains registered for the one-time
  fleet-migration push via the nRF Connect mobile app.)
- **OTA manifest now publishes the raw app image + its CRC-32.** The release
  workflow extracts `BirdsEye.ino.bin` from each variant's DFU `.zip`,
  publishes it next to the `.zip`, and adds `appBin`, `appCrc32`
  (CRC-32/IEEE-802.3, lowercase 8-char hex), and `appSize` to each
  `manifest.json` build entry. This is the authoritative checksum for the
  SD-staged OTA: the web client can download `appBin` directly (no client-side
  unzip), send `FWBEGIN:<appSize>,<appCrc32>`, and the device's `FWOK:<crc>`
  must equal `appCrc32` — build pipeline, web app, and firmware all agree on
  one value. Additive/backwards-compatible with the existing `dfuZip` field.
- **Over-the-air (OTA) firmware updates.** The firmware now registers the
  buttonless Secure DFU service (`BLEDfu`), so a companion (DovesDataViewer
  over Web Bluetooth) can reboot the board into the bootloader's Nordic
  Secure DFU mode and flash a new image without a physical reset
  double-tap. The bootloader validates the signed/CRC'd DFU package before
  writing, so a corrupt or mismatched image is rejected rather than
  bricking the board.
- Firmware version reporting over BLE via the standard Device Information
  Service (`BLEDis`, 0x180A / Firmware Revision 0x2A26). Lets the companion
  read the installed version and compare it against the latest GitHub
  release to decide whether an update is available. Version is defined once
  as `FIRMWARE_VERSION` in `project.h` (starting at `2.0.0`). The DIS model
  string encodes the board variant (`BirdsEye-sense` / `BirdsEye-nonsense`,
  selected by the per-FQBN build flag `-DBIRDSEYE_BOARD_SENSE` /
  `-DBIRDSEYE_BOARD_NONSENSE`) so the companion fetches the matching OTA
  package.
- Release builds now cover **both XIAO nRF52840 variants** (Sense and
  non-Sense). The release workflow builds a matrix and publishes per-board
  `.hex` / `.uf2` / `.zip` assets named `BirdsEye-sense.*` and
  `BirdsEye-nonsense.*`; the `.zip` is the Secure DFU package used for OTA.
  `compile-sketch` CI also builds both variants.
- OTA update manifest published to GitHub Pages. On a version tag the
  release workflow pushes the DFU packages plus a stable `manifest.json`
  (latest version + per-variant download URLs, keyed by the DIS model
  string) to the `gh-pages` branch. The companion reads it from the Pages
  URL — which serves with permissive CORS, unlike raw release-asset URLs —
  to check for updates and fetch the matching image. Older versions are
  retained under `firmware/<version>/` for rollback.
- Host-side unit test harness (doctest + CMake) covering the pure-logic
  units: haversine distance, GPS time/epoch math, GPS sample validation,
  and the DOVEX header format/parse. Runs in CI on every push.
- `clang-tidy` static analysis in CI (bugprone / performance / portability
  / clang-analyzer families, warnings-as-errors) over the host-buildable
  units.
- Flash-size budget gate in CI: the build fails if the firmware uses more
  than 90% of available program flash, protecting OTA-update headroom.
- Self-hosted code coverage: a `coverage` CI job runs `gcovr` over the
  host-testable units, gates on a (currently low) line-coverage floor,
  publishes a live shields.io badge via an orphan `badges` branch, and
  posts a per-PR coverage summary comment. No third-party coverage service
  is used.
- `compile-sketch` and `arduino-lint` CI workflows for the Seeed XIAO
  nRF52840 Sense, plus status badges in the README.
- Per-module `.h` headers documenting each subsystem's public interface.

### Removed
- **(Breaking)** The legacy `ENABLE_NEW_UI` compile path and everything it
  gated: the manual track/location/direction selection menus, the
  `DovesLapTimer`-direct flow, legacy `.dove`/`.nmea` streamed replay, and
  the `use_legacy_csv` setting. The device now always uses the "Just Drive"
  auto-detect flow and DOVEX logging.

### Security
- BLE filename validation: every BLE command that carries a filename
  (`GET`, `DELETE`, `TGET`, `TPUT`, `TDEL`) is now checked for path
  traversal (`..`, leading `.`), path separators, and FAT-unsafe
  characters before any SD-card access. Rejected with `ERROR` /
  `NOT_FOUND` (file commands) or `TERR:BAD_NAME` (track commands).

## [1.0.0] - 2024

Initial tagged release. Core capabilities:

- 25 Hz GPS lap timing with optional 2/3-sector support (DovesLapTimer).
- "Just Drive" auto track/course detection via CourseManager, with a
  Lap Anything waypoint fallback.
- DOVEX crash-safe logging with a reserved 1 KB session header and
  instant on-device replay.
- RPM via inductive tachometer (Kalman-filtered), g-force via the onboard
  LSM6DS3 IMU.
- 8+ OLED display pages, Bluetooth LE file download / settings / track
  sync, and a low-power sleep mode.

[Unreleased]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v4.1.0...HEAD
[4.1.0]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v4.0.0...v4.1.0
[4.0.0]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v3.1.0...v4.0.0
[3.1.0]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v3.0.2...v3.1.0
[3.0.2]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v3.0.1...v3.0.2
[3.0.1]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v3.0.0...v3.0.1
[3.0.0]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v2.2.3...v3.0.0
[2.2.3]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v2.2.2...v2.2.3
[2.2.2]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v2.2.1...v2.2.2
[2.2.1]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v2.2.0...v2.2.1
[2.2.0]: https://github.com/TheAngryRaven/DovesDataLogger/compare/v1.0.0...v2.2.0
[1.0.0]: https://github.com/TheAngryRaven/DovesDataLogger/releases/tag/v1.0.0
