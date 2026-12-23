#ifndef BIRDSEYE_TACHOMETER_H
#define BIRDSEYE_TACHOMETER_H

///////////////////////////////////////////
// TACHOMETER MODULE
// Falling-edge ISR on D0 timestamps every pulse into a 16-entry ring
// buffer. TACH_LOOP() drains the buffer, computes mean inter-pulse
// period, and feeds the result through a 1D Kalman filter. The
// filtered RPM is published in tachLastReported.
///////////////////////////////////////////

#include <stdint.h>

// Latest filtered RPM (rounded). Written by TACH_LOOP, read by
// display/logging — volatile so cross-context reads are coherent.
// (The engine-start wake from shutdown is NOT this module's job anymore:
// System OFF wakes on the tach pin's GPIO SENSE, and the boot decodes it
// from the LATCH register — see wake_cause.)
extern volatile int tachLastReported;

// ISR — must have C-style linkage for attachInterrupt().
void TACH_COUNT_PULSE();

// Drain ring buffer, update Kalman estimate, apply engine-stop timeout.
// Call once per main-loop iteration (~250 Hz).
void TACH_LOOP();

// Count of inter-pulse periods the outlier gate rejected this power-cycle
// (plan 0009). Pickup-health diagnostic for the tach page's debug line;
// nothing behaves differently on it.
uint16_t tachRejectedPeriods();

#endif  // BIRDSEYE_TACHOMETER_H
