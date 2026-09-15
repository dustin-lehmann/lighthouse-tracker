/*
 * base_tracker.h
 *
 *  Base-station identity + calibration across ALL sensors. HAL-free (host-testable).
 *
 *  Each LighthouseSensor only knows SLOTS (first/second sync of a cycle), and
 *  slots are per sensor: a sensor that sees only the slave calls it slot 0, the
 *  same slot index another sensor uses for the master. Mapping slots to bases
 *  with one global table therefore attributes such a sensor's sweeps -- and
 *  factory calibration -- to the wrong base. This class resolves identity per
 *  sensor instead:
 *
 *    - cycles with both syncs: slot 0 = master = role A, slot 1 = slave = role B
 *      (TDM order, certain, no serial needed);
 *    - cycles with one sync ("solo"): the sensor decodes that base's own OOTX
 *      stream and uses its serial; role = whichever of A/B has that serial.
 *
 *  OOTX is decoded on every sensor (three streams per sensor: master, slave,
 *  solo), so identity and calibration no longer depend on sensor 0 being lit.
 *  Base calibration is stored by SERIAL. Role serials are learned from paired
 *  streams (authoritative); a base only ever seen solo is placed by its OOTX
 *  mode field (1 = "b" master -> A, otherwise B).
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_BASE_TRACKER_H_
#define FIRMWARE_TRACKING_BASE_TRACKER_H_

#include <stdint.h>
#include "lighthouse_sensor.h"
#include "ootx_decoder.h"
#include "base_station.h"

class BaseTracker {
public:
	static constexpr int MAX_SENSORS = 8;
	static constexpr int MAX_BASES   = 4;  // distinct serials remembered

	// What happened to OOTX while handling one event (for logging by the caller).
	struct Report {
		bool     frame_ok   = false;
		bool     frame_bad  = false;
		bool     new_base   = false;   // first valid frame for this serial
		bool     role_change = false;  // a role (A/B) got a new serial
		uint8_t  sensor     = 0;
		uint8_t  chan       = 0;       // 0 master, 1 slave, 2 solo
		uint32_t serial     = 0;
		const OOTXDecoder *decoder = nullptr;  // valid for this call only
	};

	void   reset();
	void   resetSensor(int sensor);   // sensor (re)configured: drop its streams/measurements
	Report onEvent(int sensor, const LighthouseSensor::Event &ev, uint32_t now_ms);

	// Role 0 = A (master), 1 = B (slave).
	uint32_t roleSerial(int role) const { return role_serial_[role & 1]; }
	const BaseStationInfo *roleInfo(int role) const { return find(role_serial_[role & 1]); }
	const BaseStationInfo *find(uint32_t serial) const;

	// Latest phase-corrected sweep angle (rad) for sensor/role/axis. False if no
	// measurement within fresh_ms or the role's calibration is not known yet.
	bool angle(int sensor, int role, int axis, uint32_t now_ms, uint32_t fresh_ms, float &rad) const;
	// Raw dt (ticks) of the latest measurement, 0 if none.
	uint32_t lastDt(int sensor, int role, int axis) const { return meas_[sensor][role & 1][axis & 1].dt; }

	int   numBases() const { return n_bases_; }
	const BaseStationInfo &base(int k) const { return bases_[k]; }

	// Diagnostics
	uint32_t framesOk()      const { return frames_ok_; }
	uint32_t framesBad()     const { return frames_bad_; }
	uint32_t droppedSolo()   const { return dropped_solo_; }  // solo sweeps without known identity
	uint32_t soloSerial(int sensor) const { return solo_serial_[sensor]; }

private:
	struct Meas { uint32_t dt = 0; uint32_t ms = 0; bool valid = false; };

	void setRole(int role, uint32_t serial, bool authoritative, Report &rep);
	BaseStationInfo *store(const BaseStationInfo &info, bool &is_new);

	OOTXDecoder     ootx_[MAX_SENSORS][3];
	uint32_t        solo_serial_[MAX_SENSORS] = {};
	Meas            meas_[MAX_SENSORS][2][2];
	BaseStationInfo bases_[MAX_BASES];
	int             n_bases_ = 0;
	uint32_t        role_serial_[2] = { 0, 0 };
	bool            role_auth_[2]   = { false, false };  // learned from a paired stream
	uint32_t        frames_ok_ = 0, frames_bad_ = 0, dropped_solo_ = 0;
};

#endif /* FIRMWARE_TRACKING_BASE_TRACKER_H_ */
