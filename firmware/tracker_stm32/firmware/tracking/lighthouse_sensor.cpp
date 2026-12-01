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
	*this = LighthouseSensor();
}

// Assign the slot-0 data bit of the PREVIOUS cycle to the solo channel (that
// cycle had no slot-1 sync). Flags solo_reset when a new solo run starts: after
// a paired cycle, after a long gap, or when the sync phase jumped by ~400 us --
// which means the single visible base is now the OTHER one.
void LighthouseSensor::resolvePendingSolo(Event &ev) {
	if (!pending_valid_) return;
	bool reset_run = !solo_run_;
	if (solo_run_) {
		const uint32_t d = pending_t_ - solo_ref_t_;
		const uint32_t k = (d + CYCLE_TICKS / 2) / CYCLE_TICKS;
		if (k == 0 || k > SOLO_MAX_GAP_CYC) {
			reset_run = true;
		} else {
			int64_t r = (int64_t)d - (int64_t)k * (int64_t)CYCLE_TICKS;
			if (r < 0) r = -r;
			if (r > (int64_t)SOLO_JUMP_TICKS) reset_run = true;
		}
	}
	ev.ootx[ev.n_ootx].chan = Role::Solo;
	ev.ootx[ev.n_ootx].bit  = pending_bit_;
	ev.n_ootx++;
	if (reset_run) ev.solo_reset = true;
	solo_run_      = true;
	solo_ref_t_    = pending_t_;
	pending_valid_ = false;
}

static inline int32_t roundDiv(int32_t a, int32_t b) {
	return (a >= 0) ? (a + b / 2) / b : -((-a + b / 2) / b);
}

// Update one hypothesis' penalty RATE (x65536) toward 1 (penalized) or 0 (clean).
// Gain 1/min(n, tau): a running mean while warming up (no start-up bias), then an
// exponential average with time constant tau updates.
static inline void scoreStep(int32_t &sc, bool penalty, uint32_t n, uint32_t tau) {
	const int32_t target = penalty ? 65536 : 0;
	const int32_t g = (int32_t)((n < tau) ? (n ? n : 1) : tau);
	sc += (target - sc) / g;
}

// Code a width decodes to under step-index hypothesis k (unclamped).
int32_t LighthouseSensor::codeUnder(int slot, uint32_t width, int k) const {
	return roundDiv((int32_t)width - (center_[slot] + k * SYNC_STEP_TICKS), SYNC_STEP_TICKS);
}

// Switch the step index only when another one is clearly better (hysteresis).
// After a switch, re-center: move center_ onto the chosen lattice point and shift
// the scores with it, so the selection is always index 0 with +-K_MAX steps of
// headroom however far the absolute width drifts over time.
void LighthouseSensor::selectK(int slot) {
	int32_t *sc = k_score_[slot];
	int best = K_MAX;
	for (int i = 0; i < K_N; i++)
		if (sc[i] + K_HYST < sc[best]) best = i;
	const int k = best - K_MAX;
	if (k == 0) return;
	center_[slot] += k * SYNC_STEP_TICKS;
	int32_t shifted[K_N];
	for (int i = 0; i < K_N; i++) {
		const int j = i + k;
		shifted[i] = (j >= 0 && j < K_N) ? sc[j] : 32768;  // unseen index: assume 50 % penalty
	}
	for (int i = 0; i < K_N; i++) sc[i] = shifted[i];
}

// Per sync, two stages:
//  1) FAST: follow the lattice phase. The residual of the width to the nearest
//     lattice point (center + n*step) is always within +-step/2, so center_ can
//     be pulled continuously -- it follows any drift of the absolute width
//     (distance, incidence) without ever needing to know the code.
//  2) SLOW: which lattice point is code 0 (step index k). A hypothesis is
//     penalized when the width would decode below code 0 or above code 7; a
//     wrong k hits this for every code-0 (or code-7) pulse. Because center_
//     tracks drift, the correct k stays constant and can use long memory.
void LighthouseSensor::trackSync(int slot, uint32_t width) {
	if (sync_n_[slot] < 0xFFFF) sync_n_[slot]++;
	const int32_t r = (int32_t)width - center_[slot];
	const int32_t e = r - roundDiv(r, SYNC_STEP_TICKS) * SYNC_STEP_TICKS;
	center_[slot] += e / CENTER_GAIN;
	for (int i = 0; i < K_N; i++) {
		const int32_t c = codeUnder(slot, width, i - K_MAX);
		scoreStep(k_score_[slot][i], c < 0 || c > 7, sync_n_[slot], K_TAU);
	}
	selectK(slot);
}

// Structural evidence, once per single-sync cycle that contains a sweep: the
// only visible base must have skip == 0. This bounds k from the other side in a
// single-base room, where codes >= 4 (skip) never occur and range evidence alone
// cannot tell the correct index from one a step too low.
void LighthouseSensor::scoreSoloSweep() {
	for (int i = 0; i < K_N; i++) {
		int32_t c = codeUnder(0, sync_w_[0], i - K_MAX);
		if (c < 0) c = 0;
		if (c > 7) c = 7;
		scoreStep(k_score_[0][i], ((c >> 2) & 1) != 0, sync_n_[0], K_TAU);
	}
	selectK(0);
}

LighthouseSensor::Event LighthouseSensor::feedEdge(uint32_t t) {
	// assumes no edge so need to identify if gap or pulse
	Event ev;

	if (!have_prev_) {       // first edge: just anchor the timeline
		prev_t_ = t;
		have_prev_ = true;
		return ev;
	}

	const uint32_t interval = t - prev_t_;   // wraps correctly (uint32 timer)
	const uint32_t start    = prev_t_;       // rising edge of a high pulse
	prev_t_ = t;

	if (interval > PULSE_MAX) {
		expect_gap_ = false; // long dark gap -> the next interval is light
		return ev;
	}
	// Light and dark alternate. Right after a pulse, a SHORT interval is the dark
	// gap to the next pulse (e.g. two flashes < 200 us apart) -- without this it
	// would be decoded as a phantom sync/sweep. Every long gap resynchronizes, so
	// a dropped edge costs at most one cycle.
	if (expect_gap_) {
		expect_gap_ = false;
		return ev;
	}
	expect_gap_ = true;      // this interval is a pulse; the next one is dark

	ev.t_start = start;

	// ---- SYNC pulse ---------------------------------------------------------
	if (interval >= SYNC_MIN && interval <= SYNC_MAX) {
		// First sync after a long gap = slot 0 (new cycle); a sync ~400 us after
		// the previous one = slot 1.
		const int slot = (have_any_sync_ && (start - last_sync_t_) < INTER_SYNC_MAX) ? 1 : 0;

		// Decode the 3-bit code relative to the tracked window center.
		trackSync(slot, interval);
		sync_w_[slot] = interval;
		int code = (int)codeUnder(slot, interval, 0);   // selected index is always 0 (see selectK)
		if (code < 0) code = 0;
		if (code > 7) code = 7;
		// Sync code bit layout (code = skip*4 + data*2 + axis):
		//   bit0 = axis  : rotor X/Y, alternates every sweeping cycle
		//   bit1 = data  : the OOTX data bit (slow, framed -> base info)
		//   bit2 = skip  : this base sits out (does not sweep) this cycle
		const uint8_t axis = code & 1;
		const uint8_t data = (code >> 1) & 1;
		const uint8_t skip = (code >> 2) & 1;

		if (slot == 0) {
			// New cycle. A still-pending slot-0 bit means the previous cycle had
			// no slot-1 sync -> it was a solo cycle.
			resolvePendingSolo(ev);
			have_sync_[1] = false;    // clear stale slot 1 from the previous cycle
			cycle_bad_    = false;
			best_sweep_w_ = 0;
			solo_scored_  = false;
			pending_valid_ = true;
			pending_bit_   = data;
			pending_t_     = start;
		} else {
			// Both syncs seen: slot 0 = master, slot 1 = slave.
			if (pending_valid_) {
				ev.ootx[ev.n_ootx].chan = Role::Master; ev.ootx[ev.n_ootx].bit = pending_bit_; ev.n_ootx++;
				pending_valid_ = false;
			}
			ev.ootx[ev.n_ootx].chan = Role::Slave; ev.ootx[ev.n_ootx].bit = data; ev.n_ootx++;
			solo_run_ = false;
			// Exactly one base sweeps per cycle.
			if (have_sync_[0] && sync_skip_[0] == skip) {
				cycle_bad_ = true;
				n_inconsistent_++;
			}
		}

		// A base sweeping in two consecutive cycles must alternate its rotor.
		if (skip == 0) {
			if (have_sweep_sync_[slot]) {
				const uint32_t d = start - sweep_sync_t_[slot];
				if (d > CYCLE_TICKS - CYCLE_TOL_TICKS && d < CYCLE_TICKS + CYCLE_TOL_TICKS &&
				    sweep_sync_axis_[slot] == axis) {
					cycle_bad_ = true;
					n_inconsistent_++;
				}
			}
			have_sweep_sync_[slot] = true;
			sweep_sync_t_[slot]    = start;
			sweep_sync_axis_[slot] = axis;
		}

		have_any_sync_ = true;
		last_sync_t_   = start;

		have_sync_[slot]  = true;
		sync_t_[slot]     = start;
		sync_axis_[slot]  = axis;
		sync_skip_[slot]  = skip;

		n_sync_++;
		base_seen_[slot] = true;
		base_syncs_[slot]++;

		ev.kind = Kind::Sync;
		ev.width_ticks = interval;
		ev.code = (uint8_t)code;
		ev.axis = axis;
		ev.skip = skip;
		ev.data = data;
		ev.base = (uint8_t)slot;
		ev.base_valid = true;
		return ev;
	}

	// ---- SWEEP pulse --------------------------------------------------------
	if (interval >= SWEEP_MIN && interval <= SWEEP_MAX) {
		n_sweep_++;
		ev.kind = Kind::Sweep;
		ev.width_ticks = interval;

		// Single-sync cycle with a sweep in the window -> evidence for the offset.
		if (have_sync_[0] && !have_sync_[1] && !solo_scored_) {
			const uint32_t dt0 = start + interval / 2 - sync_t_[0];
			if (dt0 >= DT_MIN && dt0 <= DT_MAX) {
				scoreSoloSweep();
				solo_scored_ = true;
			}
		}

		// The sweeping base this cycle is the one whose sync had skip == 0.
		int sb = -1;
		if (have_sync_[0] && sync_skip_[0] == 0) sb = 0;
		else if (have_sync_[1] && sync_skip_[1] == 0) sb = 1;

		if (sb >= 0 && !cycle_bad_ && sync_n_[sb] >= SYNC_WARMUP) {
			// Time the laser plane at the CENTER of the pulse: the plane has a
			// finite thickness, so the rising edge is early by width/2, and the
			// width changes with distance and incidence angle.
			const uint32_t center = start + interval / 2;
			const uint32_t dt = center - sync_t_[sb];
			// Must fall inside the sweep window (rejects a stale sync reference
			// after a missed sync), and a reflection is weaker (narrower) than
			// the direct hit -> keep the widest pulse of the cycle.
			if (dt >= DT_MIN && dt <= DT_MAX && interval > best_sweep_w_) {
				best_sweep_w_ = interval;
				ev.base = (uint8_t)sb;
				ev.base_valid = true;
				ev.axis = sync_axis_[sb];
				ev.dt_ticks = dt;
				ev.angle_valid = true;
				ev.role = have_sync_[1] ? (sb == 0 ? Role::Master : Role::Slave) : Role::Solo;
				base_sweeps_[sb]++;
				last_dt_[sb][sync_axis_[sb] & 1] = dt;
			}
		}
		return ev;
	}

	n_reject_++;
	return ev; // out-of-range pulse -> ignore
}
