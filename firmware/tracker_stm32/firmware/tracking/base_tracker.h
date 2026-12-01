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
 *  Base calibration is stored by SERIAL. A base only ever seen solo is placed by
 *  its OOTX mode field (1 = "b" master -> A, otherwise B).
 *
 *  Robustness against a single misbehaving sensor:
 *    - Role VOTES: a paired OOTX frame is a vote "role r = serial". A role is set
 *      after ROLE_VOTES_SET votes and replaced only after ROLE_VOTES_REPLACE net
 *      votes (votes for the current holder count against a challenger), so one
 *      sensor with a wrong cycle order cannot flip A/B.
 *    - PHASE reference per timebase (sensors whose capture timestamps share one
 *      timer): paired cycles give the master sync time and the master->slave
 *      offset. A reference is only moved by consistent updates; two different
 *      sensors disagreeing re-seed it. A sensor whose paired cycles contradict the
 *      reference is untrusted: its paired frames do not vote and its paired sweeps
 *      are dropped. Solo sweeps are attributed from timing immediately (no wait
 *      for an OOTX frame), and a stale solo serial is corrected at once. Sensors
 *      without a fresh reference in their timebase fall back to the OOTX serial.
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
		// Sweep accepted by this event (its role is resolved). Ticks in THIS sensor's
		// timebase; the caller maps sweep_sync_t to a common clock if needed.
		bool     sweep        = false;
		uint8_t  sweep_role   = 0;     // 0 = A (master), 1 = B (slave)
		uint8_t  sweep_axis   = 0;     // rotor 0/1
		uint8_t  sweep_src    = 0;     // role from: 0 paired TDM order, 1 phase reference, 2 solo serial
		uint32_t sweep_sync_t = 0;     // start of the sync this sweep was measured against
		uint32_t sweep_dt     = 0;     // sweep center - sync start
		uint32_t sweep_width  = 0;     // sweep pulse width
	};

	void   reset();
	void   resetSensor(int sensor);   // sensor (re)configured: drop its streams/measurements
	// Sensors reporting timestamps from the same timer share a timebase (0..MAX_TIMEBASES-1).
	void   setTimebase(int sensor, uint8_t timebase);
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
	uint32_t phaseMismatches() const { return phase_mismatch_; }  // sweeps dropped: order contradicts phase reference
	uint32_t rejectedVotes()   const { return rejected_votes_; }  // paired frames from untrusted sensors
	bool     sensorTrusted(int sensor) const { return trusted_[sensor]; }

	static constexpr int      MAX_TIMEBASES      = 2;
	static constexpr uint8_t  ROLE_VOTES_SET     = 2;      // votes to assign an empty role
	static constexpr uint8_t  ROLE_VOTES_REPLACE = 3;      // net votes to replace a held role
	static constexpr int32_t  PHASE_TOL_TICKS    = 15000;  // 150 us around the expected sync phase
	static constexpr uint32_t PHASE_STALE_MS     = 250;    // reference unusable after this long

private:
	struct Meas { uint32_t dt = 0; uint32_t ms = 0; bool valid = false; };
	struct Vote { uint32_t serial = 0; uint8_t votes = 0; };
	struct PhaseRef {
		bool     valid = false;
		uint32_t t_master = 0;       // last master sync start (ticks, this timebase)
		int32_t  slave_off = 0;      // master -> slave sync offset (ticks)
		uint32_t ms = 0;             // wall clock of last consistent update
		uint8_t  contra_mask = 0;    // sensors that contradicted since last consistent update
	};

	void setRole(int role, uint32_t serial, bool authoritative, Report &rep);
	void vote(int role, uint32_t serial, Report &rep);
	bool updatePhase(int sensor, uint32_t t_master, int32_t slave_off, uint32_t now_ms);
	int  phaseRole(int sensor, uint32_t sync_t, uint32_t now_ms) const;   // 0, 1, or -1 unknown
	void clearRoleMeasurements(int role);
	BaseStationInfo *store(const BaseStationInfo &info, bool &is_new);

	OOTXDecoder     ootx_[MAX_SENSORS][3];
	uint32_t        solo_serial_[MAX_SENSORS] = {};
	Meas            meas_[MAX_SENSORS][2][2];
	BaseStationInfo bases_[MAX_BASES];
	int             n_bases_ = 0;
	uint32_t        role_serial_[2] = { 0, 0 };
	bool            role_auth_[2]   = { false, false };  // learned from a paired stream
	Vote            challenger_[2];
	uint8_t         timebase_[MAX_SENSORS] = {};
	PhaseRef        phase_[MAX_TIMEBASES];
	uint32_t        last_slot0_t_[MAX_SENSORS] = {};
	bool            have_slot0_[MAX_SENSORS] = {};
	bool            trusted_[MAX_SENSORS] = { true, true, true, true, true, true, true, true };
	uint32_t        frames_ok_ = 0, frames_bad_ = 0, dropped_solo_ = 0;
	uint32_t        phase_mismatch_ = 0, rejected_votes_ = 0;
};

#endif /* FIRMWARE_TRACKING_BASE_TRACKER_H_ */
