#ifndef WHEEL_H
#define WHEEL_H

#include <Arduino.h>
#include <Joystick.h>
#include <avr/io.h>
#include <avr/interrupt.h>
#include "Config.h"
#include "Utils.h"

#if WHEEL

// Encoder Pins
// Using pins 0 and 1 (INT2 and INT3 on ATmega32u4) for direct AVR hardware interrupt support
// This provides lower latency and reduced overhead compared to Arduino's attachInterrupt()
#define ENCODER_PIN_A 0  // INT2 hardware interrupt
#define ENCODER_PIN_B 1  // INT3 hardware interrupt
// Encoder Limits
#define ENCODER_TICKS_PER_TURN 2400
#define ENCODER_MIN_VALUE -3600 // One Full rotation is 2400
#define ENCODER_MAX_VALUE 3600
// Hard cap at +-10 turns (double 5-turn / 1800-deg spin) to prevent int16_t overflow
#define ENCODER_POSITION_LIMIT (ENCODER_TICKS_PER_TURN * 10)
#if (ENCODER_POSITION_LIMIT > 30000) || (ENCODER_MAX_VALUE > ENCODER_POSITION_LIMIT) || (ENCODER_MIN_VALUE < -ENCODER_POSITION_LIMIT)
#error "Encoder limits exceed int16_t ENCODER_POSITION_LIMIT"
#endif

// Expose position for diagnostics
extern volatile int16_t currentPosition;

#if FFB
#define MAX_FORCES 250 // Testing revealed Force MAX values is 250
#define MAX_ENDPOINT_FORCES 500
#define ENDSTOP_WIDTH_TICKS 100 // Width of the endstop deadband in encoder ticks
#define SELFCENTER_ON 0
#define SELFCENTER_FORCE 50 // Constant force applied toward center when FFB is inactive (tuning required)
#define SELFCENTER_DEADZONE 20 // Deadzone around center to prevent noise/oscillation (in encoder units)
void Handle_forces_Idle(void);
#endif

void Wheel_begin();
void Wheel_update(int16_t wheelValue);

// Non-atomic read and clamp to +-ENCODER_POSITION_LIMIT: caller must keep interrupts disabled (e.g. top of TIMER3_COMPA_vect before sei()).
int16_t Get_CurrentPosition(void);

// Wheel computes target forces but does not directly control motor.
// All motor control flows through ACS712 via ACS712_setTargetFromForce().

// Debug report function (opaque pointer, actual type defined in DebugManager.h)
#if DEBUG
struct DebugTelemetry_t;
void Wheel_reportDebug(struct DebugTelemetry_t *tel);
#endif

#endif // WHEEL

#endif // WHEEL_H
