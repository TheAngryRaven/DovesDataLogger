#ifndef BIRDSEYE_DISPLAY_PAGES_H
#define BIRDSEYE_DISPLAY_PAGES_H

// Build feature flags (BIRDSEYE_ENABLE_SENSOREGG below). Included here
// rather than left to Arduino's .ino concatenation so the declarations and
// their definitions can never disagree about which pages exist.
#include "project.h"

///////////////////////////////////////////
// DISPLAY PAGES MODULE
// Per-page render functions. Each is called from displayLoop() in
// display_ui.cpp/.ino based on currentPage. No I/O outside of display
// writes (and read-only reads of shared GPS / timer / battery state).
///////////////////////////////////////////

// Menu / chrome.
void displayPage_boot();
void displayPage_gps_status();
void displayPage_main_menu();
void displayPage_bluetooth();
void displayPage_transfer_menu();
void displayPage_transfer_pin();
void displayPage_usb_storage();
void displayPage_pair_camera();
void displayPage_camera_test();
void displayPage_camera_serial_entry();
#if BIRDSEYE_ENABLE_SENSOREGG
void displayPage_pair_egg();  // egg pairing / paired-status (plan 0017)
void displayPage_egg_test();  // egg bench/live-data page (plan 0017)
#endif
void displayPage_internal_fault();
void displayPage_internal_warning();
void displayPage_sd_format();
void displayPage_sd_format_progress(const __FlashStringHelper* line1,
                                    const __FlashStringHelper* line2);
void displayPage_sleep_charging();

// Drag mode (plan 0015) — the distance picker, the shared trap/0-60
// results subtext used by the lap-time and best-lap pages, and the one
// seconds.hundredths split renderer both 0-60 readouts share.
void displayPage_drag_distance();
void displayPage_drag_mode();     // Automatic / Manual / Back (plan 0016)
void displayPage_drag_staging();  // the pinned manual-staging screen
void displayPrintDragStats(float trapMph, unsigned long split60Ms);
void displayPrintSplitSeconds(unsigned long ms);

// Replay flow (DOVEX instant replay).
void displayPage_replay_file_select();
void displayPage_replay_results();
void displayPage_replay_exit();

// On-device course creator (plan 0002 §5) — track prompt, type picker,
// line menu, per-line points, and the averaging capture screen.
void displayPage_course_track();
void displayPage_course_type();
void displayPage_course_lines();
void displayPage_course_line();
void displayPage_course_point();
void displayPage_course_prune();

// Live racing pages.
void displayPage_gps_stats();
void displayPage_gps_speed();
void displayPage_tachometer();
#if BIRDSEYE_ENABLE_SENSOREGG
void displayPage_sensorTemp();   // only built with the SensorEgg POC enabled
void displayPage_sensorTemp2();  // v2 aux intake-air temp (same gating)
#endif
void displayPage_gps_lap_time();
void displayPage_gps_pace();
void displayPage_gps_best_lap();
void displayPage_optimal_lap();
void displayPage_gps_lap_list();
void displayPage_gps_debug();

#if BIRDSEYE_ENABLE_PROFILING
// Loop CPU profile (plan 0011, beta only) — first page of the race
// rotation on a profiling build. See the definition for the layout.
void displayPage_profile();
#endif

// Stop-logging confirmation.
void displayPage_stop_logging();
void displayPage_stop_logging_confirm();

// Animated overlay shown while DovesLapTimer is mid-crossing.
void displayCrossing();

#endif  // BIRDSEYE_DISPLAY_PAGES_H
