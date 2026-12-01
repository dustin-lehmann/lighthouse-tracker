/*
 * base_tracker.cpp
 *
 *  See base_tracker.h.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "base_tracker.h"

// Timestamps are 100 MHz ticks (same as LighthouseSensor). Three V1 cycles are
// exactly 2 500 000 ticks (1/40 s), which keeps the 120 Hz cycle arithmetic integer.
static constexpr int64_t CYCLE3_TICKS = 2500000;

// Residual of a tick difference to the nearest whole number of cycles, in ticks
// (range about +-4.2 ms). Valid for |d| < 2^31 ticks (21 s).
static int32_t cycleResidual(int32_t d) {
	const int64_t d3 = (int64_t)d * 3;
	const int64_t k  = (d3 >= 0) ? (d3 + CYCLE3_TICKS / 2) / CYCLE3_TICKS
	                             : -((-d3 + CYCLE3_TICKS / 2) / CYCLE3_TICKS);
	return (int32_t)((d3 - k * CYCLE3_TICKS) / 3);
}

static inline int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

static int popcount8(uint8_t v) {
	int n = 0;
	while (v) { n += v & 1; v >>= 1; }
	return n;
}

// Member-wise (no temporary: the object is several kB, too large for the MCU stack).
void BaseTracker::reset() {
	for (int i = 0; i < MAX_SENSORS; i++) resetSensor(i);
	for (int k = 0; k < MAX_BASES; k++) bases_[k] = BaseStationInfo();
	n_bases_ = 0;
	role_serial_[0] = role_serial_[1] = 0;
	role_auth_[0] = role_auth_[1] = false;
	challenger_[0] = challenger_[1] = Vote();
	for (int t = 0; t < MAX_TIMEBASES; t++) phase_[t] = PhaseRef();
	frames_ok_ = frames_bad_ = dropped_solo_ = 0;
	phase_mismatch_ = rejected_votes_ = 0;
}

void BaseTracker::setTimebase(int sensor, uint8_t timebase) {
	if (sensor < 0 || sensor >= MAX_SENSORS || timebase >= MAX_TIMEBASES) return;
	timebase_[sensor] = timebase;
}

void BaseTracker::resetSensor(int sensor) {
	if (sensor < 0 || sensor >= MAX_SENSORS) return;
	for (int c = 0; c < 3; c++) ootx_[sensor][c].reset();
	solo_serial_[sensor] = 0;
	have_slot0_[sensor] = false;
	trusted_[sensor] = true;
	for (int r = 0; r < 2; r++)
		for (int a = 0; a < 2; a++)
			meas_[sensor][r][a] = Meas();
}

void BaseTracker::clearRoleMeasurements(int role) {
	for (int i = 0; i < MAX_SENSORS; i++)
		for (int a = 0; a < 2; a++)
			meas_[i][role & 1][a] = Meas();
}

// Paired cycle of one sensor: master sync at t_master, slave slave_off later.
// Moves the timebase's reference only if consistent; re-seeds it when two
// different sensors contradicted it without a consistent update in between.
// Returns whether this sensor agrees with the reference (= trusted).
bool BaseTracker::updatePhase(int sensor, uint32_t t_master, int32_t slave_off, uint32_t now_ms) {
	PhaseRef &p = phase_[timebase_[sensor]];
	const bool stale = !p.valid || (now_ms - p.ms) > PHASE_STALE_MS;
	if (!stale) {
		const int32_t r = cycleResidual((int32_t)(t_master - p.t_master));
		if (iabs(r) <= PHASE_TOL_TICKS && iabs(slave_off - p.slave_off) <= PHASE_TOL_TICKS) {
			p.t_master = t_master;
			p.slave_off += (slave_off - p.slave_off) / 8;
			p.ms = now_ms;
			p.contra_mask = 0;
			return true;
		}
		p.contra_mask = (uint8_t)(p.contra_mask | (1u << sensor));
		if (popcount8(p.contra_mask) < 2) return false;
	}
	p.valid = true;                      // (re-)seed from this sensor
	p.t_master = t_master;
	p.slave_off = slave_off;
	p.ms = now_ms;
	p.contra_mask = 0;
	return true;
}

// Which base a sync at sync_t belongs to, from the timebase's reference:
// 0 master, 1 slave, -1 unknown (no fresh reference or phase matches neither).
int BaseTracker::phaseRole(int sensor, uint32_t sync_t, uint32_t now_ms) const {
	const PhaseRef &p = phase_[timebase_[sensor]];
	if (!p.valid || (now_ms - p.ms) > PHASE_STALE_MS) return -1;
	const int32_t r = cycleResidual((int32_t)(sync_t - p.t_master));
	if (iabs(r) <= PHASE_TOL_TICKS) return 0;
	if (iabs(r - p.slave_off) <= PHASE_TOL_TICKS) return 1;
	return -1;
}

// A verified OOTX frame from a paired stream is one vote "role = serial".
// Votes for the current holder weaken a challenger, so a single sensor with a
// wrong cycle order is outvoted by the others instead of flipping the role.
void BaseTracker::vote(int role, uint32_t serial, Report &rep) {
	role &= 1;
	Vote &c = challenger_[role];
	if (role_serial_[role] == serial) {
		role_auth_[role] = true;
		if (c.votes) c.votes--;
		return;
	}
	if (c.serial != serial) { c.serial = serial; c.votes = 0; }
	if (c.votes < 255) c.votes++;
	const uint8_t need = (role_serial_[role] != 0 && role_auth_[role]) ? ROLE_VOTES_REPLACE : ROLE_VOTES_SET;
	if (c.votes >= need) {
		setRole(role, serial, true, rep);
		c = Vote();
	}
}

const BaseStationInfo *BaseTracker::find(uint32_t serial) const {
	if (serial == 0) return nullptr;
	for (int k = 0; k < n_bases_; k++)
		if (bases_[k].valid && bases_[k].id == serial) return &bases_[k];
	return nullptr;
}

BaseStationInfo *BaseTracker::store(const BaseStationInfo &info, bool &is_new) {
	is_new = false;
	for (int k = 0; k < n_bases_; k++)
		if (bases_[k].id == info.id) { bases_[k] = info; return &bases_[k]; }
	is_new = true;
	if (n_bases_ < MAX_BASES) { bases_[n_bases_] = info; return &bases_[n_bases_++]; }
	// Table full: replace an entry that is not currently assigned to a role.
	for (int k = 0; k < MAX_BASES; k++)
		if (bases_[k].id != role_serial_[0] && bases_[k].id != role_serial_[1]) { bases_[k] = info; return &bases_[k]; }
	bases_[0] = info;
	return &bases_[0];
}

void BaseTracker::setRole(int role, uint32_t serial, bool authoritative, Report &rep) {
	role &= 1;
	const int other = 1 - role;
	if (role_auth_[role] && !authoritative && role_serial_[role] != serial) return;
	if (role_serial_[role] != serial) {
		if (role_serial_[role] != 0) clearRoleMeasurements(role);   // old base's data must not survive
		role_serial_[role] = serial;
		rep.role_change = true;
	}
	if (authoritative) role_auth_[role] = true;
	if (role_serial_[other] == serial) {     // one base cannot hold both roles
		clearRoleMeasurements(other);
		role_serial_[other] = 0;
		role_auth_[other]   = false;
		challenger_[other]  = Vote();
		rep.role_change = true;
	}
}

BaseTracker::Report BaseTracker::onEvent(int sensor, const LighthouseSensor::Event &ev, uint32_t now_ms) {
	Report rep;
	rep.sensor = (uint8_t)sensor;
	if (sensor < 0 || sensor >= MAX_SENSORS) return rep;

	if (ev.kind == LighthouseSensor::Kind::Sync) {
		// Paired cycle (second sync within 600 us of this sensor's first) -> phase evidence.
		if (ev.base_valid && ev.base == 0) {
			last_slot0_t_[sensor] = ev.t_start;
			have_slot0_[sensor]   = true;
		} else if (ev.base_valid && ev.base == 1 && have_slot0_[sensor]) {
			const int32_t off = (int32_t)(ev.t_start - last_slot0_t_[sensor]);
			trusted_[sensor] = updatePhase(sensor, last_slot0_t_[sensor], off, now_ms);
		}
		for (uint8_t b = 0; b < ev.n_ootx; b++) {
			const int chan = (int)ev.ootx[b].chan;
			if (chan == (int)LighthouseSensor::Role::Solo && ev.solo_reset) {
				ootx_[sensor][2].reset();          // a different base may be visible now
				solo_serial_[sensor] = 0;
			}
			OOTXDecoder &dec = ootx_[sensor][chan];
			const OOTXDecoder::Result r = dec.addBit(ev.ootx[b].bit);
			if (r == OOTXDecoder::Result::FrameBad) {
				frames_bad_++;
				rep.frame_bad = true;
				rep.chan = (uint8_t)chan;
				rep.decoder = &dec;
			} else if (r == OOTXDecoder::Result::FrameOK) {
				BaseStationInfo info;
				if (!info.parse(dec.payload(), dec.length())) continue;
				frames_ok_++;
				bool is_new = false;
				store(info, is_new);
				rep.frame_ok = true;
				rep.new_base = rep.new_base || is_new;
				rep.chan = (uint8_t)chan;
				rep.serial = info.id;
				rep.decoder = &dec;
				if (chan == (int)LighthouseSensor::Role::Master || chan == (int)LighthouseSensor::Role::Slave) {
					// Frame content is CRC-verified, but the master/slave ORDER comes from
					// this sensor's cycle view -> only trusted sensors vote.
					if (trusted_[sensor]) vote(chan, info.id, rep);
					else rejected_votes_++;
				} else {
					solo_serial_[sensor] = info.id;
					if (info.id != role_serial_[0] && info.id != role_serial_[1]) {
						// Never seen paired: place by the base's own mode (1 = "b" = TDM master).
						int want = (info.mode == 1) ? 0 : 1;
						if (role_auth_[want] && role_serial_[want] != 0) want = 1 - want;
						if (!(role_auth_[want] && role_serial_[want] != 0))
							setRole(want, info.id, false, rep);
					}
				}
			}
		}
		return rep;
	}

	if (ev.kind == LighthouseSensor::Kind::Sweep && ev.angle_valid) {
		// Start time of the sync this sweep was measured against.
		const uint32_t sync_t = ev.t_start + ev.width_ticks / 2 - ev.dt_ticks;
		const int pr = phaseRole(sensor, sync_t, now_ms);
		int role;
		uint8_t src;
		if (ev.role == LighthouseSensor::Role::Master || ev.role == LighthouseSensor::Role::Slave) {
			role = (ev.role == LighthouseSensor::Role::Master) ? 0 : 1;
			src = 0;
			if (!trusted_[sensor] || (pr >= 0 && pr != role)) { phase_mismatch_++; return rep; }
		} else if (pr >= 0) {
			// Solo sensor with a fresh reference: identity from timing, immediately.
			role = pr;
			src = 1;
			const uint32_t sn = solo_serial_[sensor];
			if (sn != 0 && sn == role_serial_[1 - role]) {   // it still believes it sees the other base
				ootx_[sensor][2].reset();
				solo_serial_[sensor] = 0;
			}
		} else {
			const uint32_t sn = solo_serial_[sensor];
			if (sn != 0 && sn == role_serial_[0])      role = 0;
			else if (sn != 0 && sn == role_serial_[1]) role = 1;
			else { dropped_solo_++; return rep; }    // identity unknown -> never guess
			src = 2;
		}
		Meas &m = meas_[sensor][role][ev.axis & 1];
		m.dt = ev.dt_ticks;
		m.ms = now_ms;
		m.valid = true;

		rep.sweep        = true;
		rep.sweep_role   = (uint8_t)role;
		rep.sweep_axis   = (uint8_t)(ev.axis & 1);
		rep.sweep_src    = src;
		rep.sweep_sync_t = sync_t;
		rep.sweep_dt     = ev.dt_ticks;
		rep.sweep_width  = ev.width_ticks;
	}
	return rep;
}

bool BaseTracker::angle(int sensor, int role, int axis, uint32_t now_ms, uint32_t fresh_ms, float &rad) const {
	if (sensor < 0 || sensor >= MAX_SENSORS) return false;
	const Meas &m = meas_[sensor][role & 1][axis & 1];
	if (!m.valid || (now_ms - m.ms) >= fresh_ms) return false;
	const BaseStationInfo *info = roleInfo(role);
	if (!info) return false;
	rad = lighthouse_angle::calibratedAngleRad(m.dt, info->rotor[axis & 1]);
	return true;
}
