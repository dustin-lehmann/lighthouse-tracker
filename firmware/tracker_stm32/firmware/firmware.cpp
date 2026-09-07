/*
 * firmware.cpp
 *
 *  Top-level application entry. Called once from main.c after peripheral init;
 *  runs a cooperative super-loop that never blocks.
 *
 *  This tracker only DECODES and STREAMS — the pose is solved off-board (PC),
 *  hivetracker/libsurvive style. The super-loop:
 *    - brings up the 5 TS4231 sensors in the background (poll()),
 *    - drains captured envelope edges, decodes sync/sweep pulses + OOTX,
 *    - identifies the two bases by OOTX serial (roleOf), computes calibrated
 *      sweep angles per sensor/base,
 *    - streams the raw per-sensor bearings (MsgAngles) for the host solver,
 *    - emits a 1 Hz status (MsgStatus + text) and blinks the LED heartbeat.
 *
 *  NOTE: the on-chip 6-DoF PnP / base-B fusion was removed (it diverged on the
 *  coplanar array). All pose solving now happens on the host from MsgAngles.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "main.h"
#include "firmware_c.h"
#include "firmware.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "tracking/ts4231.h"
#include "tracking/lighthouse_sensor.h"
#include "tracking/ootx_decoder.h"
#include "tracking/base_station.h"
#include "communication/uart_communication.h"

// Peripheral handles owned by main.c (C linkage, file-scope globals there).
extern "C" {
	extern TIM_HandleTypeDef  htim2;  // TS4231 sensors 1-4 (E -> TIM2 CH1..4)
	extern TIM_HandleTypeDef  htim5;  // TS4231 sensor 5    (E -> TIM5 CH1)
	extern UART_HandleTypeDef huart1; // diagnostics / data uplink
}

// ---- Sensor configuration (E on timer IC, D on GPIO), from tracker_stm32.ioc
static constexpr int NUM_SENSORS = 5;
static TS4231 sensors[NUM_SENSORS];
static LighthouseSensor decoders[NUM_SENSORS];
static OOTXDecoder ootx[2];   // base A, base B -- fed from sensor 0's syncs
static BaseStationInfo bases[2]; // parsed calibration per SYNC SLOT (0=first sync, 1=second)
static UART_communication comm;

// --- stable base identity by OOTX serial -----------------------------------
// Sync order alone is fragile: a base seen ALONE is always "first sync" -> A, so
// the two lighthouses can both read as A depending on what the tracker faces.
// The OOTX serial is the only per-base identity. A = master (its sync leads each
// cycle); learn each base's serial at runtime, then tag angles by serial. Until
// both serials are known we fall back to sync order.
static uint32_t master_serial  = 0;       // serial of the base in role A (master)
static uint32_t slave_serial   = 0;       // serial of the base in role B (slave)
static uint32_t slot_serial[2] = { 0, 0 };// serial last decoded in each sync slot
static uint32_t last_bothseen_ms = 0;     // last time a 2nd-sync (slave) was seen

// Map a sync slot (0/1) to a logical role (0=A,1=B) via the learned serials.
static int roleOf(int slot) {
	uint32_t sn = slot_serial[slot & 1];
	if (sn) {
		if (slave_serial  && sn == slave_serial)  return 1;
		if (master_serial && sn == master_serial) return 0;
	}
	return slot & 1;
}

// Calibrated sweep angle in millidegrees (0 if no measurement yet), for the text status.
static long angle_mdeg(uint32_t dt_ticks, const BaseStationInfo &b, int axis) {
	if (dt_ticks == 0) return 0;
	float a = b.valid ? lighthouse_angle::calibratedAngleRad(dt_ticks, b.rotor[axis])
	                  : lighthouse_angle::rawAngleRad(dt_ticks);
	return (long)(a * 57295.7795f); // rad -> millidegrees
}

// How many decoded pulses to print for sensor 0 after it configures, so the
// protocol can be eyeballed without flooding the link.
static const uint32_t PULSE_DEBUG_LIMIT = 80;

// A (sensor,axis) measurement counts only if seen this recently (line-of-sight).
// Generous for a slow robot: keeps a diode "in view" across a few missed sweeps
// so all sensors that see both bases stay usable (host can drop stale ones).
static const uint32_t FRESH_MS = 250;
// Wall-clock of the last valid sweep per [sensor][base][axis] (for freshness).
static uint32_t last_seen[NUM_SENSORS][2][2] = {};

// Telemetry verbosity. Info = boot + transitions + base IDs only.
// Bump to Debug for the detailed per-sensor/OOTX status, Trace for per-pulse.
static const LogLevel LOG_LEVEL = LogLevel::Debug;

static const TS4231_config_t sensor_cfg[NUM_SENSORS] = {
	// htim,   E channel,     E_GPIOx,E_Pin,    E_AF,          D_GPIOx,D_Pin
	{ &htim2, TIM_CHANNEL_1, GPIOA, GPIO_PIN_5,  GPIO_AF1_TIM2, GPIOA, GPIO_PIN_4  }, // S1: E=PA5  D=PA4
	{ &htim2, TIM_CHANNEL_2, GPIOB, GPIO_PIN_3,  GPIO_AF1_TIM2, GPIOA, GPIO_PIN_15 }, // S2: E=PB3  D=PA15
	{ &htim2, TIM_CHANNEL_3, GPIOB, GPIO_PIN_10, GPIO_AF1_TIM2, GPIOB, GPIO_PIN_2  }, // S3: E=PB10 D=PB2
	{ &htim2, TIM_CHANNEL_4, GPIOA, GPIO_PIN_3,  GPIO_AF1_TIM2, GPIOB, GPIO_PIN_13 }, // S4: E=PA3  D=PB13
	{ &htim5, TIM_CHANNEL_1, GPIOA, GPIO_PIN_0,  GPIO_AF2_TIM5, GPIOB, GPIO_PIN_12 }, // S5: E=PA0  D=PB12
};

static const char *kPinNames[NUM_SENSORS] = {
	"E=PA5  D=PA4", "E=PB3  D=PA15", "E=PB10 D=PB2", "E=PA3  D=PB13", "E=PA0  D=PB12"
};

static const char *statusName(TS4231::Status s) {
	switch (s) {
		case TS4231::CONFIG_PASS: return "CONFIG_PASS";
		case TS4231::BUS_FAIL:    return "BUS_FAIL";
		case TS4231::VERIFY_FAIL: return "VERIFY_FAIL";
		case TS4231::WATCH_FAIL:  return "WATCH_FAIL";
		default:                  return "?";
	}
}

static const char *busName(TS4231::BusState b) {
	switch (b) {
		case TS4231::S0_STATE:    return "S0(no-light/unconfigured)";
		case TS4231::SLEEP_STATE: return "SLEEP";
		case TS4231::WATCH_STATE: return "WATCH";
		case TS4231::S3_STATE:    return "S3";
		default:                  return "UNKNOWN(noise)";
	}
}

// ---- LED heartbeat ----------------------------------------------------------
static const uint32_t HEARTBEAT_TRACKING_MS = 150;  // fast: >=1 sensor watching
static const uint32_t HEARTBEAT_IDLE_MS     = 800;  // slow: not tracked yet

static void heartbeat(bool tracking) {
	static uint32_t last = 0;
	const uint32_t period = tracking ? HEARTBEAT_TRACKING_MS : HEARTBEAT_IDLE_MS;
	const uint32_t now = HAL_GetTick();
	if (now - last >= period) {
		last = now;
		HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
	}
}

void firmware() {
	comm.init();
	comm.addLink(&huart1, USART1_IRQn);
	comm.setLevel(LOG_LEVEL);

	comm.initf("==============================================");
	comm.initf("Vive Tracker firmware boot (decode + stream angles; host solves)");
	comm.initf("MCU STM32F411CEUx @ %lu MHz, %d TS4231 sensors",
	           (unsigned long)(SystemCoreClock / 1000000UL), NUM_SENSORS);
	comm.initf("delay self-test: delay_us(10000) = %lu ms (expect ~10)",
	           (unsigned long)TS4231::measureDelayMs());
	for (int i = 0; i < NUM_SENSORS; i++) {
		sensors[i].init(sensor_cfg[i]);
		comm.initf("  sensor %d: %s", i, kPinNames[i]);
	}
	comm.initf("init done; waiting for Lighthouse light...");
	comm.initf("==============================================");

	// Track per-sensor state to log transitions and a few config attempts.
	bool             was_watching[NUM_SENSORS] = { false };
	TS4231::Status   last_logged[NUM_SENSORS];
	uint8_t          fail_logs[NUM_SENSORS]    = { 0 };
	for (int i = 0; i < NUM_SENSORS; i++) last_logged[i] = TS4231::CONFIG_PASS;

	uint32_t edge;
	uint32_t edge_count[NUM_SENSORS] = { 0 };
	uint32_t last_status_ms = 0;
	uint32_t pulse_dbg = 0;        // count of pulses printed for sensor 0
	uint32_t last_angles_ms = 0;   // throttle MsgAngles so it doesn't flood the UART

	while (1) {
		int watching = 0;

		for (int i = 0; i < NUM_SENSORS; i++) {
			sensors[i].poll(); // non-blocking bring-up / retry

			// Log the first few config failures per sensor (don't spam forever).
			if (!sensors[i].isWatching()) {
				TS4231::Status s = sensors[i].lastStatus();
				if (s != last_logged[i] && fail_logs[i] < 5) {
					last_logged[i] = s;
					fail_logs[i]++;
					comm.debugf("sensor %d config -> %s (bus=%s)", i, statusName(s),
					            busName(sensors[i].lastBusState()));
				}
			}

			if (sensors[i].isWatching()) {
				watching++;
				if (!was_watching[i]) {
					was_watching[i] = true;
					fail_logs[i] = 0;
					decoders[i].reset();
					if (i == 0) { ootx[0].reset(); ootx[1].reset(); }
					comm.infof("sensor %d CONFIGURED, capturing", i);
				}
				// Drain raw envelope edges into the per-sensor decoder.
				while (sensors[i].popEdge(edge)) {
					edge_count[i]++;
					LighthouseSensor::Event ev = decoders[i].feedEdge(edge);

						// Freshness: stamp when this sensor saw a resolved sweep.
						if (ev.kind == LighthouseSensor::Kind::Sweep && ev.angle_valid)
							last_seen[i][ev.base & 1][ev.axis & 1] = HAL_GetTick();

					// Pulse-level debug for sensor 0 only (first PULSE_DEBUG_LIMIT).
					if (i == 0 && ev.kind != LighthouseSensor::Kind::None &&
					    pulse_dbg < PULSE_DEBUG_LIMIT) {
						pulse_dbg++;
						if (ev.kind == LighthouseSensor::Kind::Sync) {
							comm.tracef("S0 SYNC  w=%luus code=%u axis=%u skip=%u data=%u base=%c",
							            (unsigned long)(ev.width_ticks / 100), ev.code,
							            ev.axis, ev.skip, ev.data, (char)('A' + ev.base));
						} else { // Sweep
							if (ev.angle_valid)
								comm.tracef("S0 SWEEP w=%luus base=%c axis=%u dt=%luus",
								            (unsigned long)(ev.width_ticks / 100),
								            (char)('A' + ev.base), ev.axis,
								            (unsigned long)(ev.dt_ticks / 100));
							else
								comm.tracef("S0 SWEEP w=%luus (no sync ref yet)",
								            (unsigned long)(ev.width_ticks / 100));
						}
					}

					// OOTX: feed sensor 0's per-base sync data bits.
					if (i == 0 && ev.kind == LighthouseSensor::Kind::Sync && ev.base_valid) {
						if (ev.base == 1) last_bothseen_ms = HAL_GetTick(); // 2nd sync => both bases visible now
						OOTXDecoder::Result r = ootx[ev.base].addBit(ev.data);
						if (r == OOTXDecoder::Result::FrameOK) {
							BaseStationInfo &bs = bases[ev.base];
							bool first = !bs.valid;
							bs.parse(ootx[ev.base].payload(), ootx[ev.base].length());
							// Learn stable A/B identity from the OOTX serial (A = master).
							slot_serial[ev.base] = bs.id;
							if (ev.base == 1) {                                  // a 2nd sync only exists when both seen => slave
								if (slave_serial != bs.id) comm.infof("role B (slave) serial=%08lX", (unsigned long)bs.id);
								slave_serial = bs.id;
							} else if (HAL_GetTick() - last_bothseen_ms < 500) { // slot 0 while both seen => master
								if (master_serial != bs.id) comm.infof("role A (master) serial=%08lX", (unsigned long)bs.id);
								master_serial = bs.id;
							}
							if (first) {
								// Raw payload hex (once) to verify field offsets.
								const uint8_t *pl = ootx[ev.base].payload();
								uint16_t pn = ootx[ev.base].length();
								char hx[110];
								int hn = 0;
								for (uint16_t k = 0; k < pn && hn < (int)sizeof(hx) - 3; k++)
									hn += snprintf(hx + hn, sizeof(hx) - hn, "%02X", pl[k]);
								comm.debugf("BASE %c raw[%u]: %s", (char)('A' + ev.base), pn, hx);

								// Dump full calibration once (floats as fixed-point x1e6).
								comm.infof("BASE %c id=%08lX fw=0x%04X hw=%u mode=%u accel=%d,%d,%d",
								            (char)('A' + ev.base), (unsigned long)bs.id, bs.fw,
								            bs.hw, bs.mode, bs.accel[0], bs.accel[1], bs.accel[2]);
								for (int r2 = 0; r2 < 2; r2++)
									comm.debugf("  R%d phase=%ld tilt=%ld curve=%ld gibph=%ld gibmag=%ld (x1e6)",
									            r2, (long)(bs.rotor[r2].phase * 1e6f),
									            (long)(bs.rotor[r2].tilt * 1e6f),
									            (long)(bs.rotor[r2].curve * 1e6f),
									            (long)(bs.rotor[r2].gibphase * 1e6f),
									            (long)(bs.rotor[r2].gibmag * 1e6f));
							} else {
								comm.debugf("OOTX base %c: id=%08lX frames=%lu",
								            (char)('A' + ev.base), (unsigned long)bs.id,
								            (unsigned long)ootx[ev.base].frames());
							}
						} else if (r == OOTXDecoder::Result::FrameBad) {
							const uint8_t *p = ootx[ev.base].payload();
							comm.debugf("OOTX base %c CRC FAIL len=%u rx=%08lX calc=%08lX b=%02X%02X%02X%02X%02X%02X",
							            (char)('A' + ev.base), ootx[ev.base].length(),
							            (unsigned long)ootx[ev.base].rxCrc(),
							            (unsigned long)ootx[ev.base].calcCrc(),
							            p[0], p[1], p[2], p[3], p[4], p[5]);
						}
					}
				}
			} else if (was_watching[i]) {
				was_watching[i] = false;
				comm.infof("sensor %d LOST (back to bring-up)", i);
			}
		}

		heartbeat(watching > 0);

		const uint32_t now = HAL_GetTick();

		// ---- raw bearings (throttled ~20 Hz): the host solves the pose ----
		if ((bases[0].valid || bases[1].valid) && (now - last_angles_ms >= 50)) {
			last_angles_ms = now;
			// Gather each sync slot's fresh sweeps, attributed to role A/B by serial.
			float a0[NUM_SENSORS] = { 0 }, a1[NUM_SENSORS] = { 0 };
			float b0[NUM_SENSORS] = { 0 }, b1[NUM_SENSORS] = { 0 };
			uint8_t hvA[NUM_SENSORS] = { 0 }, hvB[NUM_SENSORS] = { 0 };
			for (int s = 0; s < 2; s++) {
				if (!bases[s].valid) continue;          // need this base's OOTX calibration
				int role = roleOf(s);                   // 0=A,1=B (serial-based; falls back to s)
				for (int i = 0; i < NUM_SENSORS; i++) {
					// Phase-only here; the FULL Gen-1 calibration is applied on the PC
					// (testable). calibratedAngles() is kept in base_station for reference.
					float g0 = 0, g1 = 0; uint8_t hv = 0;
					if (now - last_seen[i][s][0] < FRESH_MS) { g0 = lighthouse_angle::calibratedAngleRad(decoders[i].lastDt(s, 0), bases[s].rotor[0]); hv |= 1; }
					if (now - last_seen[i][s][1] < FRESH_MS) { g1 = lighthouse_angle::calibratedAngleRad(decoders[i].lastDt(s, 1), bases[s].rotor[1]); hv |= 2; }
					if (!hv) continue;
					if (role == 0) { a0[i] = g0; a1[i] = g1; hvA[i] = hv; }
					else           { b0[i] = g0; b1[i] = g1; hvB[i] = hv; }
				}
			}
			MsgAngles ma; ma.t_ms = now;
			ma.serialA = master_serial; ma.serialB = slave_serial;
			ma.haveA = 0; ma.haveB = 0;
			for (int i = 0; i < NUM_SENSORS; i++) {
				ma.aA0[i] = a0[i]; ma.aA1[i] = a1[i];
				ma.aB0[i] = b0[i]; ma.aB1[i] = b1[i];
				if ((hvA[i] & 3) == 3) ma.haveA |= (uint8_t)(1u << i);
				if ((hvB[i] & 3) == 3) ma.haveB |= (uint8_t)(1u << i);
			}
			ma._pad = 0;
			comm.send(MsgType::Angles, &ma, sizeof(ma));
		}

		// ---- 1 Hz status: per-sensor watching/edges + decode + OOTX + binary Status
		if (now - last_status_ms >= 1000) {
			last_status_ms = now;
			comm.statusf(
				"watch[%d%d%d%d%d] E[%d%d%d%d%d] edges=%lu/%lu/%lu/%lu/%lu raw=%lu cnt2=%lu txdrop=%lu",
				sensors[0].isWatching(), sensors[1].isWatching(), sensors[2].isWatching(),
				sensors[3].isWatching(), sensors[4].isWatching(),
				sensors[0].envLevel(), sensors[1].envLevel(), sensors[2].envLevel(),
				sensors[3].envLevel(), sensors[4].envLevel(),
				(unsigned long)edge_count[0], (unsigned long)edge_count[1],
				(unsigned long)edge_count[2], (unsigned long)edge_count[3],
				(unsigned long)edge_count[4],
				(unsigned long)TS4231::rawCaptures(),
				(unsigned long)(htim2.Instance->CNT),
				(unsigned long)comm.txDropped());

			// Decoded view per sensor: which bases are seen + last sweep timing.
			for (int i = 0; i < NUM_SENSORS; i++) {
				if (!sensors[i].isWatching()) continue;
				comm.statusf(
					"dec S%d | A sw=%lu dt0=%luus dt1=%luus | B sw=%lu dt0=%luus dt1=%luus",
					i,
					(unsigned long)decoders[i].baseSweeps(0),
					(unsigned long)(decoders[i].lastDt(0, 0) / 100),
					(unsigned long)(decoders[i].lastDt(0, 1) / 100),
					(unsigned long)decoders[i].baseSweeps(1),
					(unsigned long)(decoders[i].lastDt(1, 0) / 100),
					(unsigned long)(decoders[i].lastDt(1, 1) / 100));
			}

			// Calibrated angles for sensor 0 (millidegrees; ax0/ax1 = the two rotors).
			comm.statusf("ang S0 | A ax0=%ldmd ax1=%ldmd | B ax0=%ldmd ax1=%ldmd",
				angle_mdeg(decoders[0].lastDt(0, 0), bases[0], 0),
				angle_mdeg(decoders[0].lastDt(0, 1), bases[0], 1),
				angle_mdeg(decoders[0].lastDt(1, 0), bases[1], 0),
				angle_mdeg(decoders[0].lastDt(1, 1), bases[1], 1));

			comm.statusf("ootx A: pre=%lu len=%u lrej=%lu fr=%lu crcerr=%lu id=%08lX",
				(unsigned long)ootx[0].preambles(), ootx[0].lastRawLen(),
				(unsigned long)ootx[0].lenRejects(), (unsigned long)ootx[0].frames(),
				(unsigned long)ootx[0].crcErrors(), (unsigned long)ootx[0].baseId());
			comm.statusf("ootx B: pre=%lu len=%u lrej=%lu fr=%lu crcerr=%lu id=%08lX",
				(unsigned long)ootx[1].preambles(), ootx[1].lastRawLen(),
				(unsigned long)ootx[1].lenRejects(), (unsigned long)ootx[1].frames(),
				(unsigned long)ootx[1].crcErrors(), (unsigned long)ootx[1].baseId());

			// ---- binary Status (1 Hz): base IDs + error counters (no on-chip pose) ----
			{
				MsgStatus st;
				st.uptime_ms = now;
				st.baseA_id = master_serial ? master_serial : bases[0].id; // role A (serial-stable)
				st.baseB_id = slave_serial  ? slave_serial  : bases[1].id; // role B
				st.baseB_in_A.q.w = 1; st.baseB_in_A.q.x = 0; st.baseB_in_A.q.y = 0; st.baseB_in_A.q.z = 0;
				st.baseB_in_A.t.x = 0; st.baseB_in_A.t.y = 0; st.baseB_in_A.t.z = 0; // unused (host solves)
				uint8_t flags = 0;
				if (bases[0].valid) flags |= FLAG_BASEA_OOTX;
				if (bases[1].valid) flags |= FLAG_BASEB_OOTX;
				st.flags = flags;
				st.convention = 0;
				st._reserved = 0;
				uint32_t ed = 0; for (int i = 0; i < NUM_SENSORS; i++) ed += sensors[i].droppedEdges();
				st.edge_drops = ed;
				st.tx_drops = comm.txDropped();
				comm.send(MsgType::Status, &st, sizeof(st));
			}
		}
	}
}
