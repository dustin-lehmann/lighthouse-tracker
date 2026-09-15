/*
 * base_station.h
 *
 *  Lighthouse V1 base station info: parses the 33-byte OOTX payload into the
 *  factory calibration, and converts a sync->sweep time (dt) into an angle.
 *
 *  OOTX V1 payload layout (little-endian, half-precision floats; per-rotor fields
 *  are INTERLEAVED -- rotor 0 then rotor 1 for each field; nairol/LighthouseRedox
 *  "Base Station Info Block"):
 *    0x00 u16  fw_version        bits 15..6 firmware, bits 5..0 protocol version
 *    0x02 u32  id (serial)
 *    0x06 f16  fcal[0].phase     0x08 f16 fcal[1].phase
 *    0x0A f16  fcal[0].tilt      0x0C f16 fcal[1].tilt
 *    0x0E u8   sys.unlock_count  0x0F u8  hw_version
 *    0x10 f16  fcal[0].curve     0x12 f16 fcal[1].curve
 *    0x14 i8   accel_x  0x15 i8 accel_y  0x16 i8 accel_z
 *    0x17 f16  fcal[0].gibphase  0x19 f16 fcal[1].gibphase
 *    0x1B f16  fcal[0].gibmag    0x1D f16 fcal[1].gibmag
 *    0x1F u8   mode (0=A, 1=B/"b" master, 2=C)   (protocol >= 6 only)
 *    0x20 u8   faults                            (protocol >= 6 only; v4/v5 = 31 bytes)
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
	uint8_t  mode = 0xFF;    // 0xFF = not transmitted (protocol v4/v5)
	uint8_t  faults = 0;
	int8_t   accel[3] = { 0, 0, 0 };
	RotorCal rotor[2];

	// Parse a 31+ byte OOTX payload (33 for protocol >= 6). Returns false if too short.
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
