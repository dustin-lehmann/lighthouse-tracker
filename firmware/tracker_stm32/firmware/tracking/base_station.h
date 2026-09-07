/*
 * base_station.h
 *
 *  Lighthouse V1 base station info: parses the 33-byte OOTX payload into the
 *  factory calibration, and converts a sync->sweep time (dt) into an angle.
 *
 *  OOTX V1 payload layout (little-endian, half-precision floats):
 *    0  u16  fw_version
 *    2  u32  id (serial)
 *    6  f16  fcal[0].phase     8 f16 fcal[0].tilt
 *    10 u8   unlock_count     11 u8  hw_version
 *    12 f16  fcal[0].curve
 *    14 i8   accel_x  15 i8 accel_y  16 i8 accel_z
 *    17 f16  fcal[0].gibphase 19 f16 fcal[0].gibmag
 *    21 f16  fcal[1].phase    23 f16 fcal[1].tilt    25 f16 fcal[1].curve
 *    27 f16  fcal[1].gibphase 29 f16 fcal[1].gibmag
 *    31 u8   mode             32 u8  faults
 *
 *  Index [0]/[1] are the two rotors (sweep axes). A sweep's axis bit selects
 *  which rotor's calibration applies.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_BASE_STATION_H_
#define FIRMWARE_TRACKING_BASE_STATION_H_

#include <stdint.h>

struct RotorCal {
	float phase    = 0.0f; // angle offset (rad)
	float tilt     = 0.0f; // plane tilt
	float curve    = 0.0f; // curvature
	float gibphase = 0.0f; // "gibbous" sinusoid phase
	float gibmag   = 0.0f; // "gibbous" sinusoid magnitude
};

struct BaseStationInfo {
	bool     valid = false;
	uint32_t id = 0;
	uint16_t fw = 0;
	uint8_t  hw = 0;
	uint8_t  mode = 0;
	int8_t   accel[3] = { 0, 0, 0 };
	RotorCal rotor[2];

	// Parse a 33+ byte OOTX payload. Returns false if too short.
	bool parse(const uint8_t *payload, uint16_t len);
};

namespace lighthouse_angle {

// Nominal geometry: 100 MHz timer, V1 rotor at 60 Hz, on-axis sweep ~4000 us
// after sync. Exact phase is refined per-rotor by the OOTX calibration.
float rawAngleRad(uint32_t dt_ticks);
float calibratedAngleRad(uint32_t dt_ticks, const RotorCal &cal);

// Full Gen-1 calibration: recover BOTH undistorted bearings for a base from its
// two sweep dt's (tilt/curve couple the axes, so they're solved together). Output
// angles are atan2(X,Z)/atan2(Y,Z) — feed tan() to build the ray on the host.
void calibratedAngles(uint32_t dt0, uint32_t dt1, const RotorCal &c0, const RotorCal &c1,
                      float &a0, float &a1);

} // namespace lighthouse_angle

#endif /* FIRMWARE_TRACKING_BASE_STATION_H_ */
