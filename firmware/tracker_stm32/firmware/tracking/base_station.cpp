/*
 * base_station.cpp
 *
 *  See base_station.h.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "base_station.h"
#include <math.h>

// IEEE-754 half precision -> float.
static float half_to_float(uint16_t h) {
	const uint32_t sign = (h >> 15) & 1;
	const int32_t  exp  = (h >> 10) & 0x1F;
	const uint32_t mant = h & 0x3FF;
	float v;
	if (exp == 0) {
		v = ldexpf((float)mant / 1024.0f, -14);          // subnormal
	} else if (exp == 0x1F) {
		v = mant ? NAN : INFINITY;
	} else {
		v = ldexpf(1.0f + (float)mant / 1024.0f, exp - 15); // normal
	}
	return sign ? -v : v;
}

bool BaseStationInfo::parse(const uint8_t *p, uint16_t len) {
	if (len < 31) return false;   // protocol v4/v5: 31 bytes, v6: 33 bytes
	auto u16 = [&](int o) { return (uint16_t)(p[o] | (p[o + 1] << 8)); };
	auto f16 = [&](int o) { return half_to_float(u16(o)); };

	// Fields are interleaved per rotor: fcal_0_x at the lower offset, fcal_1_x
	// right after it (NOT all of rotor 0 then all of rotor 1).
	fw = u16(0);
	id = (uint32_t)p[2] | ((uint32_t)p[3] << 8) |
	     ((uint32_t)p[4] << 16) | ((uint32_t)p[5] << 24);

	rotor[0].phase    = f16(6);   rotor[1].phase    = f16(8);
	rotor[0].tilt     = f16(10);  rotor[1].tilt     = f16(12);
	// p[14] = sys_unlock_count
	hw = p[15];
	rotor[0].curve    = f16(16);  rotor[1].curve    = f16(18);
	accel[0] = (int8_t)p[20];
	accel[1] = (int8_t)p[21];
	accel[2] = (int8_t)p[22];
	rotor[0].gibphase = f16(23);  rotor[1].gibphase = f16(25);
	rotor[0].gibmag   = f16(27);  rotor[1].gibmag   = f16(29);

	mode   = (len >= 33) ? p[31] : 0xFF;
	faults = (len >= 33) ? p[32] : 0;
	valid = true;
	return true;
}

namespace lighthouse_angle {

static constexpr float PI_F         = 3.14159265358979f;
static constexpr float TIMER_HZ     = 100000000.0f;        // 100 MHz capture clock
static constexpr float ROTOR_HZ     = 60.0f;               // V1 rotor speed
static constexpr float RAD_PER_TICK = 2.0f * PI_F * ROTOR_HZ / TIMER_HZ;
static constexpr float CENTER_TICKS = 400000.0f;           // ~4000 us = on-axis (0 rad)

float rawAngleRad(uint32_t dt_ticks) {
	return ((float)dt_ticks - CENTER_TICKS) * RAD_PER_TICK;
}

float calibratedAngleRad(uint32_t dt_ticks, const RotorCal &cal) {
	// First-order correction: remove the per-rotor phase offset only.
	return rawAngleRad(dt_ticks) - cal.phase;
}

// libsurvive Gen-1 forward model (port of reproject_axis in lighthouse_gen1.py):
// the angle a base MEASURES for a point, given that rotor's factory calibration.
static float reprojectAxis(float v, float o, float Z, const RotorCal &c) {
	float ang = PI_F * 0.5f - atan2f(v, Z);
	float mag = sqrtf(v * v + Z * Z);
	ang -= c.phase;
	float s = (mag > 1e-9f) ? (c.tilt * o / mag) : 0.0f;
	if (s >  1.0f) s =  1.0f;
	if (s < -1.0f) s = -1.0f;
	ang -= asinf(s);
	ang -= cosf(c.gibphase + ang) * c.gibmag;
	float oa = atan2f(o, Z);
	ang += c.curve * oa * oa;
	return ang - PI_F * 0.5f;
}

// If the firmware's sweep-angle sign is opposite libsurvive's, flip this to -1.
// Validate by the host ray-gap: the correct sign makes the gap DROP.
static constexpr float MEAS_SIGN = 1.0f;

void calibratedAngles(uint32_t dt0, uint32_t dt1, const RotorCal &c0, const RotorCal &c1,
                      float &a0, float &a1) {
	// Full Gen-1 calibration: invert the distortion (phase+tilt+gibbous+curve) to
	// recover the two UNDISTORTED bearings. tilt/curve couple the two axes, so we
	// solve both together by fixed-point on the exact forward model. Output =
	// atan2(X,Z) / atan2(Y,Z); the host turns them into a ray (tan(a)).
	const float m0 = MEAS_SIGN * rawAngleRad(dt0);
	const float m1 = MEAS_SIGN * rawAngleRad(dt1);
	float bx = -m0, by = m1;                       // reproject(bx,by) ~ (-bx, +by)
	for (int it = 0; it < 6; it++) {
		const float X = tanf(bx), Y = tanf(by);
		const float px = reprojectAxis( X, Y, 1.0f, c0);   // predicted measured, axis 0
		const float py = reprojectAxis(-Y, X, 1.0f, c1);   // axis 1 (note -Y, like libsurvive)
		bx += (px - m0);                            // d(px)/d(bx) ~ -1
		by -= (py - m1);                            // d(py)/d(by) ~ +1
	}
	a0 = bx; a1 = by;
}

} // namespace lighthouse_angle
