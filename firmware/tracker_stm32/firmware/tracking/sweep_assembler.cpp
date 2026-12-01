/*
 * sweep_assembler.cpp
 *
 *  See sweep_assembler.h. Time comparisons use signed differences so that the
 *  32-bit timer wrap (42.9 s at 100 MHz) is handled.
 */

#include "sweep_assembler.h"

static inline int32_t sdiff(uint32_t a, uint32_t b) { return (int32_t)(a - b); }

void SweepAssembler::reset() {
	for (Open &o : open_) o = Open();
	r_head_ = 0; r_count_ = 0;
	have_last_ = false; last_closed_t_ = 0;
	closed_ = 0; late_ = 0; overflow_ = 0; forced_ = 0;
}

void SweepAssembler::add(int diode, int role, int axis, uint32_t t_sync, uint32_t dt,
                         uint32_t width_ticks, uint8_t flags) {
	if (diode < 0 || diode >= MAX_DIODES) return;
	role &= 1; axis &= 1;

	// A cycle that is already closed (and sent) cannot take more diodes.
	if (have_last_ && sdiff(t_sync, last_closed_t_) < (int32_t)GROUP_TICKS) { late_++; return; }

	int k = -1;
	for (int i = 0; i < OPEN_SLOTS; i++) {
		const Open &o = open_[i];
		if (!o.used || o.b.role != role || o.b.axis != axis) continue;
		const int32_t d = sdiff(t_sync, o.b.t_sync);
		if (d > -(int32_t)GROUP_TICKS && d < (int32_t)GROUP_TICKS) { k = i; break; }
	}
	if (k < 0) {                                       // new cycle -> free slot
		for (int i = 0; i < OPEN_SLOTS; i++) if (!open_[i].used) { k = i; break; }
		if (k < 0) {                                   // all busy: close the oldest early
			const int old = oldestSlot(false, 0);
			// This sweep may itself be older than every open cycle -> it is late.
			if (sdiff(t_sync, open_[old].b.t_sync) < 0) { late_++; return; }
			forced_++;
			closeSlot(old);
			k = old;
			if (have_last_ && sdiff(t_sync, last_closed_t_) < (int32_t)GROUP_TICKS) { late_++; return; }
		}
		open_[k].used = true;
		open_[k].b = Block();
		open_[k].b.t_sync = t_sync;
		open_[k].b.role = (uint8_t)role;
		open_[k].b.axis = (uint8_t)axis;
	}

	Block &b = open_[k].b;
	const uint32_t w10 = width_ticks / 10;             // ticks (10 ns) -> 0.1 us
	const uint16_t w = (uint16_t)(w10 > 0xFFFFu ? 0xFFFFu : w10);
	const uint8_t bit = (uint8_t)(1u << diode);
	if (b.valid & bit) {                               // second hit this cycle (reflection?)
		b.flags |= FLAG_DUPLICATE;
		if (w <= b.width[diode]) { b.flags |= flags; return; }
	}
	b.valid |= bit;
	b.dt[diode] = dt;
	b.width[diode] = w;
	b.flags |= flags;
}

int SweepAssembler::oldestSlot(bool only_expired, uint32_t now) const {
	int best = -1;
	for (int i = 0; i < OPEN_SLOTS; i++) {
		if (!open_[i].used) continue;
		if (only_expired && sdiff(now, open_[i].b.t_sync) <= (int32_t)CLOSE_TICKS) continue;
		if (best < 0 || sdiff(open_[i].b.t_sync, open_[best].b.t_sync) < 0) best = i;
	}
	return best;
}

void SweepAssembler::closeSlot(int k) {
	Open &o = open_[k];
	if (!o.used) return;
	o.used = false;
	if (!have_last_ || sdiff(o.b.t_sync, last_closed_t_) > 0) {
		last_closed_t_ = o.b.t_sync;
		have_last_ = true;
	}
	closed_++;
	if (r_count_ >= READY_SLOTS) { overflow_++; return; }
	ready_[(r_head_ + r_count_) % READY_SLOTS] = o.b;
	r_count_++;
}

void SweepAssembler::poll(uint32_t now) {
	for (int k = oldestSlot(true, now); k >= 0; k = oldestSlot(true, now)) closeSlot(k);
}

void SweepAssembler::flush() {
	for (int k = oldestSlot(false, 0); k >= 0; k = oldestSlot(false, 0)) closeSlot(k);
}

bool SweepAssembler::pop(Block &out) {
	if (r_count_ == 0) return false;
	out = ready_[r_head_];
	r_head_ = (r_head_ + 1) % READY_SLOTS;
	r_count_--;
	return true;
}
