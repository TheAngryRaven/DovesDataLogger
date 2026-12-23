#ifndef BIRDSEYE_LED_MODES_H
#define BIRDSEYE_LED_MODES_H

#include <stdint.h>

#include "led_frame.h"

///////////////////////////////////////////
// LED STRIP MODES + STATUS LED ACTIONS
// The decision math behind what the 9-px strip and the two status LEDs
// show. Three pieces:
//
//  - Pace pip: a single pixel that walks left/right of the centerline by
//    the live pace delta (activeTimerPaceDifference(), ms per METER,
//    positive = slower than best). Slower = LEFT of center in red,
//    faster = RIGHT in green, on-pace = dim white centerline only.
//  - Scale: a generic left-fill bar (ScaleSpec) — RPM against the rev
//    limit today, temperatures later. Lit pixels past a fill fraction
//    render the high color ("red past the halfway mark").
//  - Status actions: each status LED is driven by a StatusAction POD —
//    source + threshold + hysteresis + flash rate. This table IS the
//    phase-2 assignability hook: user settings will parse into the same
//    PODs; evalStatus() never changes.
//
// Pure logic — no Arduino headers — so it is exercised by host tests.
///////////////////////////////////////////

namespace led_modes {

// ---- Pace pip ----------------------------------------------------------

// Pace delta (ms/m) that pins the pip to the end pixel. 4 steps per
// side, so one pixel step = 0.25 ms/m. On a ~1.2 km kart lap 1.0 ms/m
// is ~1.2 s/lap — a pin-the-needle delta. The OLED pace page treats
// -1.0 as "notably faster", consistent with this.
constexpr float kPaceFullScaleMsPerM = 1.0f;

// Half a pixel step: inside this the driver is "on pace" and only the
// centerline shows.
constexpr float kPaceDeadbandMsPerM = 0.125f;

// Centerline brightness (pre-cap): visible as a reference mark without
// competing with the pip.
constexpr uint8_t kPaceCenterLevel = 64;

struct PacePip {
  int stripIndex;  // 0..8 strip-relative; kStripCenter = on pace
  led_frame::Rgb color;
};

// Map a pace delta to pip position + color. Positive (slower) walks LEFT
// from center in red; negative (faster) walks RIGHT in green; |pace| <=
// deadband parks on the center in white. Clamps at the end pixels.
PacePip pacePip(float paceMsPerM);

// Render the full 9-px strip: dim white centerline + the pip.
void renderPace(float paceMsPerM, led_frame::Rgb out[led_frame::kStripCount]);

// Whether the strip should show the pace pip at all (else it falls
// through to the RPM/speed scale). Needs a started race with a completed
// lap/run to pace against, a run in progress in the run-based modes
// (sprint, drag — between runs there is nothing to pace), AND a mode
// that actually HAS a pace reference. Drag has none (its pace accessor
// is hard-wired 0.0), so every drag run — automatic or manual — gets
// the scale; before this was a pure function, only manual drag was
// excluded and automatic runs 2+ showed nothing but the dim centerline
// (review D6).
struct PaceGate {
  bool raceStarted = false;
  int  laps = 0;                 // completed laps / runs
  bool runMode = false;          // sprint or drag
  bool runActive = false;        // meaningful only in runMode
  bool hasPaceReference = true;  // false in drag mode
};
bool paceValid(const PaceGate& g);

// ---- Generic scale (RPM now, temps later) ------------------------------

struct ScaleSpec {
  float min;  // fill starts here (0 lit)
  float max;  // full bar
  // Lit pixels at/past this FILL FRACTION of the bar render highColor
  // instead of lowColor.
  float redFrac;
  led_frame::Rgb lowColor;
  led_frame::Rgb highColor;
};

// User spec for the RPM bar: "starts green, towards a defined revlimit
// starts turning red past the halfway mark".
constexpr float kRpmRedFrac = 0.5f;

// The SPEED bar (plan 0013) has NO red band. The RPM bar's red half
// means "approaching the limiter — back off"; there is no equivalent
// hazard in approaching your target speed, and painting the same nine
// pixels red for the thing you were aiming at inverts their meaning.
// renderScale()'s redFrom becomes kStripCount, which no lit index ever
// reaches, so the bar is green all the way up. The "you got there"
// signal is a full bar, plus the `speed` status-LED mode.
constexpr float kSpeedRedFrac = 1.0f;

// Left-fill: lit count = round(fraction * 9), value clamped into
// [min, max]. Unlit pixels are off.
void renderScale(float value, const ScaleSpec& spec,
                 led_frame::Rgb out[led_frame::kStripCount]);

// ---- Status LED actions ------------------------------------------------

// What feeds an action. Phase 2 grows this enum as sources appear; the
// sketch glue owns mapping Source -> live value + validity.
enum class Source : uint8_t {
  kNone = 0,
  kRpm,
  kEgtC,
  kSpeedMph,
};

// One status LED's assignment. POD on purpose: the phase-2 settings
// parser fills these from SETTINGS.json; nothing else changes.
struct StatusAction {
  Source source;
  float threshold;   // fires at/above
  float clearBelow;  // releases below (hysteresis; must be < threshold)
  led_frame::Rgb color;
  uint16_t flashHalfPeriodMs;  // half-period of the on/off flash
  // Shown (solid) while the source is invalid/NaN — kOff for a source
  // whose absence means nothing (RPM reads 0, never NaN), a color for
  // one whose absence IS information (temp probe dropout -> blue).
  led_frame::Rgb invalidColor;
};

// Per-LED latch state, owned by the caller.
struct StatusState {
  bool active = false;
};

// EGT alert default: ~1200 F, a typical 2T kart EGT ceiling — the
// compiled-in default behind the `temp1_alert_c` setting. The clear
// point sits kEgtClearDeltaC below whatever threshold is configured;
// hysteresis keeps the flasher from chattering on sensor noise.
constexpr float kEgtAlertC = 650.0f;
constexpr float kEgtClearDeltaC = 20.0f;

// Rev flasher clears at this fraction of the threshold — deep enough
// that filter jitter at the limiter doesn't strobe the latch.
constexpr float kRevClearFrac = 0.97f;

constexpr uint16_t kRevFlashHalfPeriodMs = 100;  // urgent
constexpr uint16_t kEgtFlashHalfPeriodMs = 250;  // noticeable, calmer

// Speed target (plan 0013). GPS speed noise is roughly absolute in mph,
// not proportional, so the release point is a fixed delta below the
// threshold rather than kRevClearFrac's percentage. Reaching a target
// is good news, not an alarm, so it flashes at the calmer EGT rate.
constexpr float kSpeedClearDeltaMph = 2.0f;
constexpr uint16_t kSpeedFlashHalfPeriodMs = 250;

// Is a flash in its ON phase right now? THE single definition of flash
// phase — evalStatus() uses it, and so does any mode that flashes
// without a threshold latch (led_status' camera mode). A half-period of
// 0 means solid: a rate of zero is a configuration, not a divide-by-zero.
bool flashOn(uint32_t nowMs, uint16_t halfPeriodMs);

// Evaluate one action. valid=false (stale/NaN input — the glue decides,
// isNanF-guarded) releases the latch and shows the action's
// invalidColor (solid): a stale source must never keep an alert
// flashing (house rule: never latch stale data), but its absence can
// still be shown. Flash phase derives from nowMs so all timing is
// host-testable.
led_frame::Rgb evalStatus(const StatusAction& a, StatusState& s, float value,
                          bool valid, uint32_t nowMs);

// ---- GPS-search pip ------------------------------------------------------

// Full round-trip time of the bouncing pip (end -> end -> back).
constexpr uint32_t kSearchBouncePeriodMs = 1600;

// One green pixel bouncing 0<->8 as a triangle wave of elapsed time —
// the race strip's "GPS not locked yet" state. Pure function of tMs.
void renderSearchPip(uint32_t tMs, led_frame::Rgb out[led_frame::kStripCount]);

}  // namespace led_modes

#endif  // BIRDSEYE_LED_MODES_H
