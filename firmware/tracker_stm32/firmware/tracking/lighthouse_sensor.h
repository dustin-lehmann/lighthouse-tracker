/*
 * lighthouse_sensor.h
 *
 *  Per-sensor Lighthouse V1 pulse decoder. Consumes the raw, both-edge envelope
 *  timestamps produced by one TS4231 and turns them into classified pulses:
 *
 *    - SYNC pulses (62.5..135 us): width encodes 3 bits {skip, axis, data}.
 *        Two syncs occur per cycle, ~400 us apart -> base A then base B.
 *    - SWEEP pulses (1..35 us): the laser line crossing the sensor. The base
 *        that is sweeping this cycle is the one whose sync had skip == 0; the
 *        angle is encoded in (sweep_start - that base's sync_start).
 *
 *  Pulses are extracted by classifying each inter-edge interval by DURATION
 *  (short = a high pulse, long = the idle gap between pulses). This is self-
 *  synchronizing and robust to an occasional dropped edge -- no rise/fall parity
 *  to lose.
 *
 *  Angle scaling (ticks -> degrees) is left to a later calibration step; this
 *  layer reports the raw sync->sweep delta in timer ticks.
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

	// One decoded pulse, returned by feedEdge() when an interval completes one.
	struct Event {
		Kind     kind        = Kind::None;
		uint32_t width_ticks = 0;
		// SYNC fields:
		uint8_t  code = 0, axis = 0, skip = 0, data = 0;
		// base index: for SYNC = which sync (0=A,1=B); for SWEEP = sweeping base
		uint8_t  base       = 0;
		bool     base_valid = false;
		// SWEEP fields:
		uint32_t dt_ticks    = 0;   // sweep_start - sweeping base's sync_start
		bool     angle_valid = false;
	};

	void  reset();
	Event feedEdge(uint32_t t);  // feed one capture timestamp (in capture order)

	// --- aggregate stats (for status output) ---
	uint32_t syncs()  const { return n_sync_; }
	uint32_t sweeps() const { return n_sweep_; }
	bool     baseSeen(int b)    const { return base_seen_[b & 1]; }
	uint32_t baseSyncs(int b)   const { return base_syncs_[b & 1]; }
	uint32_t baseSweeps(int b)  const { return base_sweeps_[b & 1]; }
	// Last sync->sweep time for a given base and rotor axis (ticks; 0 = none yet).
	uint32_t lastDt(int base, int axis) const { return last_dt_[base & 1][axis & 1]; }

private:
	// Timer = 100 MHz -> 100 ticks/us, 1 tick = 10 ns.
	static constexpr uint32_t TICKS_PER_US = 100;
	static constexpr uint32_t SYNC_MIN  =  55 * TICKS_PER_US; // 55 us
	static constexpr uint32_t SYNC_MAX  = 145 * TICKS_PER_US; // 145 us
	static constexpr uint32_t SWEEP_MIN =  30;                // 0.3 us
	static constexpr uint32_t SWEEP_MAX =  50 * TICKS_PER_US; // 50 us
	static constexpr uint32_t PULSE_MAX = 200 * TICKS_PER_US; // above = idle gap
	static constexpr uint32_t INTER_SYNC_MAX = 600 * TICKS_PER_US; // A->B spacing
	// SYNC width = 62.5 us + code * 10.4167 us  (code = 0..7)
	static constexpr uint32_t SYNC_BASE_TICKS = 6250; // 62.5 us
	static constexpr uint32_t SYNC_STEP_TICKS = 1042; // ~10.4167 us

	// pulse extraction
	bool     have_prev_ = false;
	uint32_t prev_t_    = 0;

	// per-cycle sync bookkeeping
	bool     have_any_sync_ = false;
	uint32_t last_sync_t_   = 0;
	bool     have_sync_[2]  = { false, false };
	uint32_t sync_t_[2]     = { 0, 0 };
	uint8_t  sync_axis_[2]  = { 0, 0 };
	uint8_t  sync_skip_[2]  = { 0, 0 };

	// stats
	uint32_t n_sync_       = 0;
	uint32_t n_sweep_      = 0;
	bool     base_seen_[2]   = { false, false };
	uint32_t base_syncs_[2]  = { 0, 0 };
	uint32_t base_sweeps_[2] = { 0, 0 };
	uint32_t last_dt_[2][2]  = { { 0, 0 }, { 0, 0 } }; // [base][axis]
};

#endif /* FIRMWARE_TRACKING_LIGHTHOUSE_SENSOR_H_ */
