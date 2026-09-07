/*
 * lighthouse_sensor.cpp
 *
 *  See lighthouse_sensor.h.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "lighthouse_sensor.h"

void LighthouseSensor::reset() {
	have_prev_ = false;
	have_any_sync_ = false;
	last_sync_t_ = 0;
	have_sync_[0] = have_sync_[1] = false;
	n_sync_ = n_sweep_ = 0;
	base_seen_[0] = base_seen_[1] = false;
	base_syncs_[0] = base_syncs_[1] = 0;
	base_sweeps_[0] = base_sweeps_[1] = 0;
	last_dt_[0][0] = last_dt_[0][1] = last_dt_[1][0] = last_dt_[1][1] = 0;
}

LighthouseSensor::Event LighthouseSensor::feedEdge(uint32_t t) {
	Event ev;

	if (!have_prev_) {       // first edge: just anchor the timeline
		prev_t_ = t;
		have_prev_ = true;
		return ev;
	}

	const uint32_t interval = t - prev_t_;   // wraps correctly (uint32 timer)
	const uint32_t start    = prev_t_;       // rising edge of a high pulse
	prev_t_ = t;

	if (interval > PULSE_MAX)
		return ev;           // idle gap between pulses -> nothing to emit

	// ---- SYNC pulse ---------------------------------------------------------
	if (interval >= SYNC_MIN && interval <= SYNC_MAX) {
		// Decode the 3-bit code from the pulse width (rounded).
		int32_t num  = (int32_t)interval - (int32_t)SYNC_BASE_TICKS;
		int     code = (int)((num + (int32_t)SYNC_STEP_TICKS / 2) / (int32_t)SYNC_STEP_TICKS);
		if (code < 0) code = 0;
		if (code > 7) code = 7;
		// Sync code bit layout (code = skip*4 + data*2 + axis):
		//   bit0 = axis  : rotor X/Y, alternates every cycle
		//   bit1 = data  : the OOTX data bit (slow, framed -> base info)
		//   bit2 = skip  : this base sits out (does not sweep) this cycle
		const uint8_t axis = code & 1;
		const uint8_t data = (code >> 1) & 1;
		const uint8_t skip = (code >> 2) & 1;

		// First sync after a long gap = base A (new cycle); a sync ~400 us after
		// the previous one = base B.
		int base;
		if (have_any_sync_ && (start - last_sync_t_) < INTER_SYNC_MAX) {
			base = 1;                 // base B
		} else {
			base = 0;                 // base A -> start of a new cycle
			have_sync_[1] = false;    // clear stale B from the previous cycle
		}
		have_any_sync_ = true;
		last_sync_t_   = start;

		have_sync_[base]  = true;
		sync_t_[base]     = start;
		sync_axis_[base]  = axis;
		sync_skip_[base]  = skip;

		n_sync_++;
		base_seen_[base] = true;
		base_syncs_[base]++;

		ev.kind = Kind::Sync;
		ev.width_ticks = interval;
		ev.code = (uint8_t)code;
		ev.axis = axis;
		ev.skip = skip;
		ev.data = data;
		ev.base = (uint8_t)base;
		ev.base_valid = true;
		return ev;
	}

	// ---- SWEEP pulse --------------------------------------------------------
	if (interval >= SWEEP_MIN && interval <= SWEEP_MAX) {
		n_sweep_++;
		ev.kind = Kind::Sweep;
		ev.width_ticks = interval;

		// The sweeping base this cycle is the one whose sync had skip == 0.
		int sb = -1;
		if (have_sync_[0] && sync_skip_[0] == 0) sb = 0;
		else if (have_sync_[1] && sync_skip_[1] == 0) sb = 1;

		if (sb >= 0) {
			const uint32_t dt = start - sync_t_[sb];
			ev.base = (uint8_t)sb;
			ev.base_valid = true;
			ev.axis = sync_axis_[sb];
			ev.dt_ticks = dt;
			ev.angle_valid = true;
			base_sweeps_[sb]++;
			last_dt_[sb][sync_axis_[sb] & 1] = dt;
		}
		return ev;
	}

	return ev; // out-of-range pulse -> ignore
}
