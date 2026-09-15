/*
 * lighthouse_sensor.h
 *
 *  Per-sensor Lighthouse V1 pulse decoder. Consumes the raw, both-edge envelope
 *  timestamps produced by one TS4231 and turns them into classified pulses:
 *
 *    - SYNC pulses: width encodes 3 bits {skip, data, axis}. Two syncs occur per
 *        cycle when both bases are visible, ~400 us apart -> master then slave.
 *    - SWEEP pulses: the laser line crossing the sensor. The base that is
 *        sweeping this cycle is the one whose sync had skip == 0; the angle is
 *        encoded in (sweep CENTER - that base's sync start).
 *
 *  Pulses are extracted by classifying each inter-edge interval by DURATION
 *  (short = a light pulse, long = the dark gap between pulses), plus light/dark
 *  alternation: after a pulse, the next short interval is a dark gap (two
 *  flashes closer than PULSE_MAX would otherwise create a phantom pulse). Every
 *  long gap resynchronizes, so a dropped edge costs at most one cycle and no
 *  rise/fall polarity is assumed.
 *
 *  Sync width decoding: nominal lengths are 62.5 + code*10.417 us, but the
 *  ABSOLUTE width seen through a TS4231 is not reliable. nairol/LighthouseRedox
 *  ("Light Emissions") gives the nominal lengths as MAXIMA with the real pulse
 *  in the 10.417 us window ending there; a receiver can also stretch pulses, and
 *  the width changes with distance and incidence angle. Rounding around a fixed
 *  reference is therefore wrong by up to half a step depending on hardware and
 *  pose, and a half-step error flips the axis bit (for some codes skip/data too)
 *  of every pulse in half of each window. Instead, per slot:
 *    - the window lattice phase (width modulo one step) is tracked continuously,
 *      so drift of the absolute width is followed;
 *    - which lattice point is code 0 (an integer step index) is chosen from
 *      long-memory evidence: widths that would decode outside 0..7, and -- in
 *      single-sync cycles that contain a sweep -- a sync that would decode as
 *      skip=1 although someone swept.
 *  Sweeps are not reported until a slot has seen SYNC_WARMUP syncs.
 *
 *  Cycle structure is used as a cross-check: in a cycle with both syncs exactly
 *  one base sweeps (skips differ), and the sweeping base alternates its axis
 *  between consecutive cycles. Sweeps in a cycle that fails a check are dropped.
 *
 *  Base identity: this layer only knows SLOTS (0 = first sync of the cycle). In
 *  a cycle with both syncs, slot 0 is the master and slot 1 the slave (TDM
 *  order). In a cycle with a single sync the base is ambiguous (Role::Solo) --
 *  identity must then come from that base's own OOTX serial. OOTX data bits are
 *  therefore emitted per channel (master / slave / solo), resolved one sync
 *  later, so a consumer can decode each base's OOTX stream from ANY sensor.
 *
 *  Angle scaling (ticks -> radians) is left to base_station; this layer reports
 *  the raw sync->sweep delta in timer ticks.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_LIGHTHOUSE_SENSOR_H_
#define FIRMWARE_TRACKING_LIGHTHOUSE_SENSOR_H_

#include <stdint.h>

class LighthouseSensor {
public:
	enum class Kind : uint8_t { None, Sync, Sweep };

	// Which base a sweep / OOTX bit belongs to.
	//   Master, Slave: cycle had both syncs -> identity is certain (TDM order).
	//   Solo: cycle had one sync -> the visible base is unknown; use its OOTX serial.
	enum class Role : uint8_t { Master = 0, Slave = 1, Solo = 2 };

	struct OotxBit {
		Role    chan = Role::Solo;
		uint8_t bit  = 0;
	};

	// One decoded pulse, returned by feedEdge() when an interval completes one.
	struct Event {
		Kind     kind        = Kind::None;
		uint32_t width_ticks = 0;
		uint32_t t_start     = 0;   // rising-edge timestamp (ticks)
		// SYNC fields:
		uint8_t  code = 0, axis = 0, skip = 0, data = 0;
		// base slot: for SYNC = which sync (0=first,1=second); for SWEEP = sweeping slot
		uint8_t  base       = 0;
		bool     base_valid = false;
		// OOTX bits resolved by this sync (0..2; the slot-0 bit is resolved when the
		// cycle's slot-1 sync arrives, or at the next cycle if there is none).
		uint8_t  n_ootx = 0;
		OotxBit  ootx[2];
		bool     solo_reset = false; // SYNC: start of a new solo run -> reset solo OOTX/identity
		// SWEEP fields:
		uint32_t dt_ticks    = 0;    // sweep CENTER - sweeping base's sync_start
		bool     angle_valid = false;
		Role     role        = Role::Solo;
	};

	void  reset();
	Event feedEdge(uint32_t t);  // feed one capture timestamp (in capture order)

	// --- aggregate stats (for status output) ---
	uint32_t syncs()  const { return n_sync_; }
	uint32_t sweeps() const { return n_sweep_; }
	uint32_t rejectedPulses() const { return n_reject_; }      // width outside sync/sweep ranges
	uint32_t inconsistentCycles() const { return n_inconsistent_; } // skip/axis cross-check failed
	// Tracked sync window center for code 0, in 0.1 us (for status/diagnostics).
	uint32_t syncCenterUs10(int slot) const { return (uint32_t)center_[slot & 1] / 10; }
	bool     syncLocked(int slot) const { return sync_n_[slot & 1] >= SYNC_WARMUP; }
	bool     baseSeen(int b)    const { return base_seen_[b & 1]; }
	uint32_t baseSyncs(int b)   const { return base_syncs_[b & 1]; }
	uint32_t baseSweeps(int b)  const { return base_sweeps_[b & 1]; }
	// Last sync->sweep time for a given SLOT and rotor axis (ticks; 0 = none yet).
	// Slot, not base identity -- see Event::role for identity.
	uint32_t lastDt(int slot, int axis) const { return last_dt_[slot & 1][axis & 1]; }

private:
	// Timer = 100 MHz -> 100 ticks/us, 1 tick = 10 ns.
	static constexpr uint32_t TICKS_PER_US = 100;
	// Width ranges. Shortest legal sync is j0 at 52.08 us; allow margin for the
	// tracked center to drift down. Sweeps must stay below the sync range.
	static constexpr uint32_t SYNC_MIN  =  44 * TICKS_PER_US; // 44 us
	static constexpr uint32_t SYNC_MAX  = 145 * TICKS_PER_US; // 145 us
	static constexpr uint32_t SWEEP_MIN =  30;                // 0.3 us
	static constexpr uint32_t SWEEP_MAX =  42 * TICKS_PER_US; // 42 us
	static constexpr uint32_t PULSE_MAX = 200 * TICKS_PER_US; // above = idle gap
	static constexpr uint32_t INTER_SYNC_MAX = 600 * TICKS_PER_US; // master->slave spacing
	// SYNC width: code c occupies center +- step/2 + c*step. center starts at the
	// nairol j0 window center (62.5 us - step/2) and is tracked per slot.
	static constexpr int32_t  SYNC_STEP_TICKS   = 1042;   // 10.4167 us
	static constexpr int32_t  SYNC_CENTER0      = 5729;   // 57.29 us
	static constexpr int32_t  CENTER_GAIN       = 16;     // lattice phase tracking: 1/16 per sync
	static constexpr int      K_MAX             = 2;      // step index hypotheses -2..+2
	static constexpr int      K_N               = 2 * K_MAX + 1;
	static constexpr uint32_t K_TAU             = 512;    // step index evidence memory (~4 s per slot)
	static constexpr int32_t  K_HYST            = 656;    // switch index if penalty rate lower by 1 %
	static constexpr uint16_t SYNC_WARMUP       = 128;    // syncs per slot before sweeps are trusted (~1 s)
	// Cycle timing
	static constexpr uint32_t CYCLE_TICKS       = 833333; // 8333.33 us (120 Hz)
	static constexpr uint32_t CYCLE_TOL_TICKS   = 30000;  // 300 us: "next cycle" tolerance
	static constexpr uint32_t SOLO_JUMP_TICKS   = 20000;  // 200 us: master/slave sync phase differ by ~400 us
	static constexpr uint32_t SOLO_MAX_GAP_CYC  = 120;    // > 1 s without solo sync -> new run
	static constexpr uint32_t DT_MIN = 1000 * TICKS_PER_US;   // sweep window 1222..6777 us + margin
	static constexpr uint32_t DT_MAX = 7000 * TICKS_PER_US;

	void resolvePendingSolo(Event &ev);
	void    trackSync(int slot, uint32_t width);
	void    scoreSoloSweep();
	void    selectK(int slot);
	int32_t codeUnder(int slot, uint32_t width, int k) const;

	// pulse extraction
	bool     have_prev_ = false;
	uint32_t prev_t_    = 0;
	bool     expect_gap_ = false;  // next short interval is dark (set after each pulse, cleared by long gaps)

	// sync width lattice tracking (per slot)
	int32_t  center_[2]  = { SYNC_CENTER0, SYNC_CENTER0 };  // code-0 window center (ticks)
	int32_t  k_score_[2][K_N] = {};                          // penalty rate x65536 per step index
	uint16_t sync_n_[2]  = { 0, 0 };
	uint32_t sync_w_[2]  = { 0, 0 };  // this cycle's sync widths (ticks)
	bool     solo_scored_ = false;    // structural evidence already taken this cycle

	// per-cycle sync bookkeeping
	bool     have_any_sync_ = false;
	uint32_t last_sync_t_   = 0;
	bool     have_sync_[2]  = { false, false };
	uint32_t sync_t_[2]     = { 0, 0 };
	uint8_t  sync_axis_[2]  = { 0, 0 };
	uint8_t  sync_skip_[2]  = { 0, 0 };
	bool     cycle_bad_     = false;   // cross-check failed -> drop this cycle's sweep
	uint32_t best_sweep_w_  = 0;       // widest sweep accepted this cycle (reflection gate)

	// axis alternation check (per slot): last sweeping sync
	bool     have_sweep_sync_[2] = { false, false };
	uint32_t sweep_sync_t_[2]    = { 0, 0 };
	uint8_t  sweep_sync_axis_[2] = { 0, 0 };

	// OOTX bit resolution
	bool     pending_valid_ = false;   // slot-0 bit not yet assigned to a channel
	uint8_t  pending_bit_   = 0;
	uint32_t pending_t_     = 0;
	bool     solo_run_      = false;   // last resolved bit was Solo
	uint32_t solo_ref_t_    = 0;       // sync time of last solo bit

	// stats
	uint32_t n_sync_       = 0;
	uint32_t n_sweep_      = 0;
	uint32_t n_reject_     = 0;
	uint32_t n_inconsistent_ = 0;
	bool     base_seen_[2]   = { false, false };
	uint32_t base_syncs_[2]  = { 0, 0 };
	uint32_t base_sweeps_[2] = { 0, 0 };
	uint32_t last_dt_[2][2]  = { { 0, 0 }, { 0, 0 } }; // [slot][axis]
};

#endif /* FIRMWARE_TRACKING_LIGHTHOUSE_SENSOR_H_ */
