/*
 * base_tracker.cpp
 *
 *  See base_tracker.h.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "base_tracker.h"

// Member-wise (no temporary: the object is several kB, too large for the MCU stack).
void BaseTracker::reset() {
	for (int i = 0; i < MAX_SENSORS; i++) resetSensor(i);
	for (int k = 0; k < MAX_BASES; k++) bases_[k] = BaseStationInfo();
	n_bases_ = 0;
	role_serial_[0] = role_serial_[1] = 0;
	role_auth_[0] = role_auth_[1] = false;
	frames_ok_ = frames_bad_ = dropped_solo_ = 0;
}

void BaseTracker::resetSensor(int sensor) {
	if (sensor < 0 || sensor >= MAX_SENSORS) return;
	for (int c = 0; c < 3; c++) ootx_[sensor][c].reset();
	solo_serial_[sensor] = 0;
	for (int r = 0; r < 2; r++)
		for (int a = 0; a < 2; a++)
			meas_[sensor][r][a] = Meas();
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
		role_serial_[role] = serial;
		rep.role_change = true;
	}
	if (authoritative) role_auth_[role] = true;
	if (role_serial_[other] == serial) {     // one base cannot hold both roles
		role_serial_[other] = 0;
		role_auth_[other]   = false;
		rep.role_change = true;
	}
}

BaseTracker::Report BaseTracker::onEvent(int sensor, const LighthouseSensor::Event &ev, uint32_t now_ms) {
	Report rep;
	rep.sensor = (uint8_t)sensor;
	if (sensor < 0 || sensor >= MAX_SENSORS) return rep;

	if (ev.kind == LighthouseSensor::Kind::Sync) {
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
				if (chan == (int)LighthouseSensor::Role::Master) {
					setRole(0, info.id, true, rep);
				} else if (chan == (int)LighthouseSensor::Role::Slave) {
					setRole(1, info.id, true, rep);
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
		int role;
		if (ev.role == LighthouseSensor::Role::Master)      role = 0;
		else if (ev.role == LighthouseSensor::Role::Slave)  role = 1;
		else {
			const uint32_t sn = solo_serial_[sensor];
			if (sn != 0 && sn == role_serial_[0])      role = 0;
			else if (sn != 0 && sn == role_serial_[1]) role = 1;
			else { dropped_solo_++; return rep; }    // identity unknown -> never guess
		}
		Meas &m = meas_[sensor][role][ev.axis & 1];
		m.dt = ev.dt_ticks;
		m.ms = now_ms;
		m.valid = true;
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
