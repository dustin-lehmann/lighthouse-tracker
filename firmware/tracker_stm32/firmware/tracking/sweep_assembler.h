/*
 * sweep_assembler.h
 *
 *  Groups the per-diode sweeps of one Lighthouse V1 cycle into one block
 *  (one base station, one rotor, all diodes it hit) for MsgSweep. HAL-free
 *  (host-testable).
 *
 *  Each sensor reports its sweep separately, and the main loop drains the sensors
 *  one after another, so the diodes of one cycle arrive interleaved with those of
 *  neighbouring cycles. A block is keyed by (role, axis, sync time): a sweep joins
 *  an open block when role and axis match and its sync lies within GROUP_TICKS of
 *  the block's sync (all diodes of one cycle refer to the same sync of the
 *  sweeping base; consecutive cycles are 8.33 ms apart). A block is closed once the
 *  common clock is CLOSE_TICKS past its sync: the sweep window ends 6.78 ms after
 *  the sync, the rest is margin for main-loop latency. Sweeps that arrive for a
 *  cycle that was already closed are counted as late and dropped.
 *
 *  All times are in ONE common timebase (the caller maps TIM5 to TIM2 time).
 */

#ifndef FIRMWARE_TRACKING_SWEEP_ASSEMBLER_H_
#define FIRMWARE_TRACKING_SWEEP_ASSEMBLER_H_

#include <stdint.h>

class SweepAssembler {
public:
	static constexpr int      MAX_DIODES  = 5;
	static constexpr int      OPEN_SLOTS  = 4;        // cycles assembled at the same time
	static constexpr int      READY_SLOTS = 8;        // finished blocks waiting to be sent
	static constexpr uint32_t GROUP_TICKS = 100000;   // 1 ms: same cycle if the syncs are this close
	static constexpr uint32_t CLOSE_TICKS = 1000000;  // 10 ms after the sync: cycle complete

	// Flag set on a block in which one diode was hit twice (the wider pulse is kept).
	static constexpr uint8_t  FLAG_DUPLICATE = 1u << 4;   // = SWEEP_DUPLICATE in messages.h

	struct Block {
		uint32_t t_sync = 0;              // sync of the sweeping base (common timebase)
		uint8_t  role   = 0;              // 0 = A (master), 1 = B (slave)
		uint8_t  axis   = 0;              // rotor 0/1
		uint8_t  valid  = 0;              // bit i = diode i hit
		uint8_t  flags  = 0;              // OR of the per-diode flags (+ FLAG_DUPLICATE)
		uint32_t dt[MAX_DIODES]    = {};  // sweep center - own sync start (ticks)
		uint16_t width[MAX_DIODES] = {};  // sweep pulse width (0.1 us)
	};

	void reset();

	// One accepted sweep of diode `diode`. t_sync in the common timebase; dt and
	// width_ticks in ticks; flags = caller's per-diode flag bits (ORed into the block).
	void add(int diode, int role, int axis, uint32_t t_sync, uint32_t dt, uint32_t width_ticks,
	         uint8_t flags);

	// Close every open block whose cycle is over at common time `now` (oldest first).
	void poll(uint32_t now);
	// Close all open blocks regardless of time (end of a test run).
	void flush();

	// Next finished block, oldest first. False if none.
	bool pop(Block &out);

	// Diagnostics
	uint32_t blocksClosed() const { return closed_; }
	uint32_t lateSweeps()   const { return late_; }      // arrived after their cycle was closed
	uint32_t overflows()    const { return overflow_; }  // ready queue full -> block dropped
	uint32_t forcedCloses() const { return forced_; }    // all open slots busy -> oldest closed early

private:
	struct Open { bool used = false; Block b; };

	void closeSlot(int k);
	int  oldestSlot(bool only_expired, uint32_t now) const;

	Open     open_[OPEN_SLOTS];
	Block    ready_[READY_SLOTS];
	int      r_head_ = 0, r_count_ = 0;
	bool     have_last_ = false;
	uint32_t last_closed_t_ = 0;     // sync time of the newest closed block
	uint32_t closed_ = 0, late_ = 0, overflow_ = 0, forced_ = 0;
};

#endif /* FIRMWARE_TRACKING_SWEEP_ASSEMBLER_H_ */
