/*
 * lighthouse_decode_test.cpp
 *
 *  Host-side regression test for the Lighthouse V1 decode chain
 *  (LighthouseSensor -> OOTXDecoder -> BaseStationInfo -> BaseTracker).
 *  No hardware: synthesizes the TS4231 envelope edges of two TDM base stations
 *  (100 MHz ticks, as captured on the STM32) and scores the decoder against
 *  ground truth. Lives OUTSIDE the CubeIDE project on purpose (it has a main()).
 *
 *  Emission model (nairol/LighthouseRedox, ashtuchkin/vive-diy-position-sensor):
 *    cycle 8333.3 us; master sync at 0, slave sync at +410 us; 4-phase TDM
 *    (master axis 0, master axis 1, slave axis 0, slave axis 1); sync width =
 *    (3000 + 500*code) / 48 us MINUS a shortening that depends on the receiver
 *    and pose (negative = stretched); sweep centered at sync + 4000 us + angle.
 *
 *  Build + run:  make -C firmware/host_test
 */

#include "tracking/lighthouse_sensor.h"
#include "tracking/ootx_decoder.h"
#include "tracking/base_station.h"
#include "tracking/base_tracker.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static const double US = 100.0, CYCLE_US = 1e6 / 120.0, SLAVE_OFF_US = 410.0;
static const uint32_t SERIAL[2] = { 0xEA0E39C9, 0xF9AEECB4 };

static double syncMaxUs(int code) { return (3000.0 + 500.0 * code) / 48.0; }

static uint32_t crc32(const uint8_t *d, uint32_t n) {
	uint32_t c = 0xFFFFFFFFu;
	for (uint32_t i = 0; i < n; i++) {
		c ^= d[i];
		for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(c & 1)));
	}
	return ~c;
}

// Continuous OOTX bitstream for a v6 info block (33 bytes). Payload is mostly zero
// on purpose: few '1' data bits is the hard case for the width decoder (code 7 rare).
static std::vector<uint8_t> ootxBits(uint32_t serial, uint8_t mode) {
	uint8_t p[33];
	memset(p, 0, sizeof(p));
	p[0] = 0x06; p[1] = 0x6D;
	for (int i = 0; i < 4; i++) p[2 + i] = (serial >> (8 * i)) & 0xFF;
	p[6] = 0x3D; p[7] = 0x25;   // fcal[0].phase ~ small half-float
	p[31] = mode;
	std::vector<uint8_t> bytes = { 33, 0 };
	for (int i = 0; i < 33; i++) bytes.push_back(p[i]);
	bytes.push_back(0);
	const uint32_t c = crc32(p, 33);
	for (int i = 0; i < 4; i++) bytes.push_back((c >> (8 * i)) & 0xFF);
	std::vector<uint8_t> bits(17, 0);
	bits.push_back(1);
	int n = 0;
	for (uint8_t b : bytes)
		for (int k = 7; k >= 0; k--) {
			bits.push_back((b >> k) & 1);
			if (++n % 16 == 0) bits.push_back(1);
		}
	return bits;
}

struct Scenario {
	const char *name;
	double shortening_us;   // systematic, below nominal max (negative = stretched)
	double noise_us;        // per-pulse gaussian sigma
	double drift_us;        // +- sinusoidal drift of the shortening
	double drift_period_s;
	double ramp_us;          // linear change of the shortening over the whole run
	bool   single_base_room; // only the master exists (never skips)
	bool   see[5][2];        // per-sensor visibility of master/slave (first half of run)
	bool   swap_s3;          // sensor 3 swaps master<->slave visibility at half time
	bool   fault_s2;         // sensor 2: misses master sync, sees a spurious copy of the slave sync 200 us later
};

struct Result {
	long sweeps = 0, attributed = 0, wrong = 0;
	long used_s3 = 0, sweeps_s3 = 0;
	long sweeps_faulty = 0, attributed_faulty = 0;   // sensor with injected fault: must not add wrong data
	uint32_t ootx_ok = 0;
	uint32_t role_changes = 0;      // role (A/B) assignment changes reported by the tracker
	long     role_wrong_cycles = 0; // cycles where an assigned role holds the wrong serial
	bool roles_ok = false;
};

static Result run(const Scenario &sc, int seconds) {
	const int NS = 5;
	std::mt19937 rng(42);
	std::uniform_real_distribution<double> U(0, 1);
	std::normal_distribution<double> N(0, 1);
	std::vector<uint8_t> bits[2] = { ootxBits(SERIAL[0], 1), ootxBits(SERIAL[1], 2) };
	size_t bitpos[2] = { 0, 0 };
	static LighthouseSensor dec[NS];
	static BaseTracker tr;
	for (auto &d : dec) d.reset();
	tr.reset();
	tr.setTimebase(4, 1);   // like the hardware: sensor 4 is captured by a different timer (TIM5)

	Result res;
	const int ncyc = 120 * seconds;
	for (int c = 0; c < ncyc; c++) {
		const uint32_t now_ms = (uint32_t)(c * 1000.0 / 120.0);
		const int phase = sc.single_base_room ? (c % 2) : (c % 4);
		const int sweeping = phase >> 1, axis = phase & 1;
		const double shortening = sc.shortening_us +
			(sc.drift_us != 0 ? sc.drift_us * sin(2 * M_PI * c / (120.0 * sc.drift_period_s)) : 0.0) +
			sc.ramp_us * c / ncyc;
		int code[2];
		for (int b = 0; b < 2; b++) {
			const int skip = (b != sweeping), data = bits[b][bitpos[b]++ % bits[b].size()];
			code[b] = skip * 4 + data * 2 + axis;
		}
		const double t0 = 1000.0 + c * CYCLE_US;
		const double base_t = t0 + (sweeping ? SLAVE_OFF_US : 0);
		const double center = base_t + 4000.0 + (U(rng) - 0.5) * 1.6 / (2 * M_PI * 60.0) * 1e6;

		for (int r = 0; r < 2; r++)
			if (tr.roleSerial(r) != 0 && tr.roleSerial(r) != SERIAL[r]) res.role_wrong_cycles++;
		for (int i = 0; i < NS; i++) {
			bool vis[2] = { sc.see[i][0], sc.see[i][1] };
			if (sc.swap_s3 && i == 3 && c >= ncyc / 2) { bool t = vis[0]; vis[0] = vis[1]; vis[1] = t; }
			if (sc.single_base_room) vis[1] = false;
			struct P { double t, w; int kind, b; };
			std::vector<P> ps;
			for (int b = 0; b < 2; b++)
				if (vis[b] && !(sc.fault_s2 && i == 2 && b == 0))
					ps.push_back({ t0 + (b ? SLAVE_OFF_US : 0),
					               syncMaxUs(code[b]) - shortening - 0.4 * i + N(rng) * sc.noise_us, 0, b });
			if (sc.fault_s2 && i == 2 && vis[1])   // spurious second sync: copy of the slave's pulse, 200 us later
				ps.push_back({ t0 + SLAVE_OFF_US + 200.0, syncMaxUs(code[1]) - shortening - 0.8 + N(rng) * sc.noise_us, 2, 1 });
			if (vis[sweeping]) {
				const double w = 10 + 20 * U(rng);
				ps.push_back({ center + 30 * i - w / 2, w, 1, sweeping });
			}
			for (const P &p : ps) {
				dec[i].feedEdge((uint32_t)llround(p.t * US));
				const LighthouseSensor::Event ev = dec[i].feedEdge((uint32_t)llround((p.t + p.w) * US));
				const uint32_t before[2] = { tr.lastDt(i, 0, ev.axis), tr.lastDt(i, 1, ev.axis) };
				const BaseTracker::Report rp = tr.onEvent(i, ev, now_ms);
				if (rp.role_change) res.role_changes++;
				if (p.kind != 1) continue;   // syncs (0) and spurious syncs (2) are not scored
				const bool faulty = sc.fault_s2 && i == 2;
				if (faulty) res.sweeps_faulty++; else res.sweeps++;
				if (i == 3) res.sweeps_s3++;
				if (!ev.angle_valid) continue;
				for (int r = 0; r < 2; r++)
					if (tr.lastDt(i, r, ev.axis) == ev.dt_ticks && before[r] != ev.dt_ticks) {
						if (faulty) res.attributed_faulty++; else res.attributed++;
						if (i == 3) res.used_s3++;
						const double dt_err_us = ev.dt_ticks / US - (p.t + p.w / 2 - (t0 + (p.b ? SLAVE_OFF_US : 0)));
						if (r != p.b || ev.axis != axis || fabs(dt_err_us) > 0.05) res.wrong++;
					}
			}
		}
	}
	res.ootx_ok = tr.framesOk();
	res.roles_ok = sc.single_base_room ? (tr.roleSerial(0) == SERIAL[0])
	                                   : (tr.roleSerial(0) == SERIAL[0] && tr.roleSerial(1) == SERIAL[1]);
	return res;
}

int main() {
	auto both = [](Scenario s) { for (int i = 0; i < 5; i++) s.see[i][0] = s.see[i][1] = true; return s; };
	std::vector<Scenario> scen;
	for (double sh : { -8.0, -3.0, 1.0, 6.0, 9.0, 14.0 }) {
		Scenario s = both(Scenario{});
		static char names[16][64];
		snprintf(names[scen.size()], 64, "both bases, width %+.0f us vs max", -sh);
		s.name = names[scen.size()]; s.shortening_us = sh; s.noise_us = 0.5;
		scen.push_back(s);
	}
	{ Scenario s = both(Scenario{}); s.name = "drift 5+-8 us, 2 s period"; s.shortening_us = 5; s.noise_us = 0.5; s.drift_us = 8; s.drift_period_s = 2; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "ramp +8 us -> -14 us over 60 s (2.1 steps)"; s.shortening_us = -8; s.noise_us = 0.5; s.ramp_us = 22; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "noise sigma 1.5 us"; s.shortening_us = 6; s.noise_us = 1.5; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "S3 slave-only->master-only, S4 master-only";
	  s.shortening_us = 4; s.noise_us = 0.5; s.see[3][0] = false; s.see[4][1] = false; s.swap_s3 = true; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "S2 fault: no master sync + spurious 2nd sync";
	  s.shortening_us = 4; s.noise_us = 0.5; s.fault_s2 = true; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "S2 fault + S3/S4 single-base sensors";
	  s.shortening_us = 4; s.noise_us = 0.5; s.fault_s2 = true; s.see[3][0] = false; s.see[4][1] = false; s.swap_s3 = true; scen.push_back(s); }
	{ Scenario s = both(Scenario{}); s.name = "single-base room, stretched 4 us"; s.shortening_us = -4; s.noise_us = 0.5; s.single_base_room = true; scen.push_back(s); }

	int failures = 0;
	for (const Scenario &s : scen) {
		const Result r = run(s, 60);
		// wrong: over ALL attributed sweeps (incl. a faulty sensor); used: over healthy sensors
		const double wrong_pct = (r.attributed + r.attributed_faulty) ? 100.0 * r.wrong / (r.attributed + r.attributed_faulty) : 100.0;
		const double used_pct  = r.sweeps ? 100.0 * r.attributed / r.sweeps : 0.0;
		const double role_wrong_pct = 100.0 * r.role_wrong_cycles / (2.0 * 120 * 60);
		const uint32_t max_role_changes = s.single_base_room ? 1 : 2;   // initial A and B only
		const bool ok = r.attributed > 0 && wrong_pct < 0.5 && used_pct > 80.0 && r.ootx_ok > 0 && r.roles_ok &&
		                r.role_changes <= max_role_changes && role_wrong_pct < 0.1;
		printf("%s  %-46s used %5.1f%%  wrong %.3f%%  ootx %3u  roles %s  role changes %u  role wrong %.2f%%  S3 used %5.1f%%\n",
		       ok ? "PASS" : "FAIL", s.name, used_pct, wrong_pct, r.ootx_ok, r.roles_ok ? "ok" : "WRONG",
		       r.role_changes, role_wrong_pct, r.sweeps_s3 ? 100.0 * r.used_s3 / r.sweeps_s3 : 0.0);
		if (!ok) failures++;
	}
	printf(failures ? "\n%d scenario(s) FAILED\n" : "\nall scenarios passed\n", failures);
	return failures ? 1 : 0;
}
