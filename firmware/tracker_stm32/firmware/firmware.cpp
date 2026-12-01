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
 *    - resolves base identity per sensor (BaseTracker: TDM order in paired
 *      cycles, OOTX serial in single-base cycles), decodes OOTX on every sensor,
 *      computes phase-corrected sweep angles per sensor/base,
 *    - streams the raw per-sensor bearings (MsgAngles) for the host solver,
 *    - streams every V1 cycle with raw per-diode timing (MsgSweep, ~120/s),
 *    - streams each base's OOTX factory calibration (MsgBaseCal) for the host,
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
#include "tracking/base_tracker.h"
#include "tracking/sweep_assembler.h"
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
static BaseTracker tracker;     // base identity + OOTX calibration across all sensors
static UART_communication comm;
static SweepAssembler assembler; // groups the diodes of one V1 cycle into one MsgSweep

// ---- Common timebase for MsgSweep -------------------------------------------
// Sensors 0-3 are captured on TIM2, sensor 4 on TIM5. Both are 32-bit counters on
// the same 100 MHz APB1 timer clock, so TIM5 = TIM2 + constant offset. The offset
// is re-measured every main-loop pass (three register reads); both counters are
// started at boot and never stopped (see TS4231::stopCapture).
static uint32_t tim5_off = 0;   // TIM5 - TIM2

static uint32_t measureTim5Offset() {
	__disable_irq();
	const uint32_t a = htim2.Instance->CNT;
	const uint32_t b = htim5.Instance->CNT;
	const uint32_t c = htim2.Instance->CNT;
	__enable_irq();
	return b - (a + (c - a) / 2);    // TIM2 at the moment TIM5 was read
}

static uint16_t sweep_seq = 0;      // MsgSweep::seq
static uint32_t sweeps_sent = 0;

// Send every finished cycle block as MsgSweep.
static void sendSweeps() {
	SweepAssembler::Block b;
	while (assembler.pop(b)) {
		MsgSweep m;
		m.t_sync = b.t_sync;
		m.serial = tracker.roleSerial(b.role);
		m.role   = b.role;
		m.axis   = b.axis;
		m.valid  = b.valid;
		m.flags  = b.flags;
		for (int i = 0; i < 5; i++) {
			m.dt[i]    = ((b.valid >> i) & 1) ? b.dt[i] : 0;
			m.width[i] = ((b.valid >> i) & 1) ? b.width[i] : 0;
		}
		m.seq = sweep_seq++;
		comm.send(MsgType::Sweep, &m, sizeof(m));
		sweeps_sent++;
	}
}

// Calibrated sweep angle in millidegrees (0 if no recent measurement), for the text status.
static long angle_mdeg(int sensor, int role, int axis, uint32_t now) {
	float a = 0.0f;
	if (!tracker.angle(sensor, role, axis, now, 1000, a)) return 0;
	return (long)(a * 57295.7795f); // rad -> millidegrees
}

// Send one base's OOTX factory calibration to the host (MsgBaseCal).
static void sendBaseCal(const BaseStationInfo &b) {
	MsgBaseCal m;
	m.serial     = b.id;
	m.fw_version = b.fw;
	m.mode       = b.mode;
	m.role       = (b.id == tracker.roleSerial(0)) ? 0 : (b.id == tracker.roleSerial(1)) ? 1 : 0xFF;
	for (int r = 0; r < 2; r++) {
		m.phase[r]    = b.rotor[r].phase;
		m.tilt[r]     = b.rotor[r].tilt;
		m.curve[r]    = b.rotor[r].curve;
		m.gibphase[r] = b.rotor[r].gibphase;
		m.gibmag[r]   = b.rotor[r].gibmag;
	}
	comm.send(MsgType::BaseCal, &m, sizeof(m));
}

static const char *chanName(uint8_t c) { return c == 0 ? "master" : c == 1 ? "slave" : "solo"; }

// How many decoded pulses to print for sensor 0 after it configures, so the
// protocol can be eyeballed without flooding the link.
static const uint32_t PULSE_DEBUG_LIMIT = 80;

// A (sensor,axis) measurement counts only if seen this recently (line-of-sight).
// Generous for a slow robot: keeps a diode "in view" across a few missed sweeps
// so all sensors that see both bases stay usable (host can drop stale ones).
static const uint32_t FRESH_MS = 250;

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
		// Capture timestamps are only comparable between sensors on the same timer.
		tracker.setTimebase(i, sensor_cfg[i].htim == &htim5 ? 1 : 0);
		comm.initf("  sensor %d: %s", i, kPinNames[i]);
	}
	// Free-running common timebase (the TS4231 driver only enables a counter once a
	// sensor on it starts capturing).
	__HAL_TIM_ENABLE(&htim2);
	__HAL_TIM_ENABLE(&htim5);
	tim5_off = measureTim5Offset();
	assembler.reset();
	comm.initf("timebase: TIM5 - TIM2 = %lu ticks", (unsigned long)tim5_off);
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
	uint32_t last_basecal_ms = 0;  // periodic MsgBaseCal

	while (1) {
		int watching = 0;
		tim5_off = measureTim5Offset();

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
					tracker.resetSensor(i);
					comm.infof("sensor %d CONFIGURED, capturing", i);
				}
				// Drain raw envelope edges into the per-sensor decoder.
				while (sensors[i].popEdge(edge)) {
					edge_count[i]++;
					LighthouseSensor::Event ev = decoders[i].feedEdge(edge);
					BaseTracker::Report rep = tracker.onEvent(i, ev, HAL_GetTick());

					// Pulse-level debug for sensor 0 only (first PULSE_DEBUG_LIMIT).
					if (i == 0 && ev.kind != LighthouseSensor::Kind::None &&
					    pulse_dbg < PULSE_DEBUG_LIMIT) {
						pulse_dbg++;
						if (ev.kind == LighthouseSensor::Kind::Sync) {
							comm.tracef("S0 SYNC  w=%luus code=%u axis=%u skip=%u data=%u slot=%u",
							            (unsigned long)(ev.width_ticks / 100), ev.code,
							            ev.axis, ev.skip, ev.data, ev.base);
						} else { // Sweep
							if (ev.angle_valid)
								comm.tracef("S0 SWEEP w=%luus slot=%u role=%u axis=%u dt=%luus",
								            (unsigned long)(ev.width_ticks / 100), ev.base,
								            (unsigned)ev.role, ev.axis, (unsigned long)(ev.dt_ticks / 100));
							else
								comm.tracef("S0 SWEEP w=%luus (dropped: no sync ref / check failed / warm-up)",
								            (unsigned long)(ev.width_ticks / 100));
						}
					}

					// Accepted sweep -> its cycle block (sync time mapped to TIM2 time).
					if (rep.sweep) {
						const bool on_tim5 = sensor_cfg[i].htim == &htim5;
						uint8_t f = (uint8_t)(1u << rep.sweep_src);   // SWEEP_ROLE_PAIRED/PHASE/SERIAL
						if (on_tim5) f |= SWEEP_TIM5;
						assembler.add(i, rep.sweep_role, rep.sweep_axis,
						              rep.sweep_sync_t - (on_tim5 ? tim5_off : 0u),
						              rep.sweep_dt, rep.sweep_width, f);
					}

					if (rep.role_change)
						comm.infof("roles: A(master)=%08lX B(slave)=%08lX",
						           (unsigned long)tracker.roleSerial(0), (unsigned long)tracker.roleSerial(1));

					if (rep.frame_ok) {
						const BaseStationInfo *bs = tracker.find(rep.serial);
						if (bs && rep.new_base) {
							// Raw payload hex (once per serial) to verify field offsets.
							const uint8_t *pl = rep.decoder->payload();
							uint16_t pn = rep.decoder->length();
							char hx[110];
							int hn = 0;
							for (uint16_t k = 0; k < pn && hn < (int)sizeof(hx) - 3; k++)
								hn += snprintf(hx + hn, sizeof(hx) - hn, "%02X", pl[k]);
							comm.debugf("BASE %08lX raw[%u]: %s", (unsigned long)bs->id, pn, hx);

							// Dump full calibration once (floats as fixed-point x1e6).
							comm.infof("BASE id=%08lX fw=0x%04X hw=%u mode=%u accel=%d,%d,%d (S%u %s)",
							           (unsigned long)bs->id, bs->fw, bs->hw, bs->mode,
							           bs->accel[0], bs->accel[1], bs->accel[2], rep.sensor, chanName(rep.chan));
							for (int r2 = 0; r2 < 2; r2++)
								comm.debugf("  R%d phase=%ld tilt=%ld curve=%ld gibph=%ld gibmag=%ld (x1e6)",
								            r2, (long)(bs->rotor[r2].phase * 1e6f),
								            (long)(bs->rotor[r2].tilt * 1e6f),
								            (long)(bs->rotor[r2].curve * 1e6f),
								            (long)(bs->rotor[r2].gibphase * 1e6f),
								            (long)(bs->rotor[r2].gibmag * 1e6f));
							sendBaseCal(*bs);
						} else if (bs) {
							comm.tracef("OOTX S%u %s: id=%08lX frames=%lu", rep.sensor, chanName(rep.chan),
							            (unsigned long)bs->id, (unsigned long)tracker.framesOk());
						}
					} else if (rep.frame_bad && rep.decoder) {
						const uint8_t *p = rep.decoder->payload();
						comm.debugf("OOTX S%u %s CRC FAIL len=%u rx=%08lX calc=%08lX b=%02X%02X%02X%02X%02X%02X",
						            rep.sensor, chanName(rep.chan), rep.decoder->length(),
						            (unsigned long)rep.decoder->rxCrc(),
						            (unsigned long)rep.decoder->calcCrc(),
						            p[0], p[1], p[2], p[3], p[4], p[5]);
					}
				}
			} else if (was_watching[i]) {
				was_watching[i] = false;
				comm.infof("sensor %d LOST (back to bring-up)", i);
			}
		}

		heartbeat(watching > 0);

		// ---- per-cycle sweep blocks (MsgSweep) ----
		assembler.poll(htim2.Instance->CNT);
		sendSweeps();

		const uint32_t now = HAL_GetTick();

		// ---- raw bearings (throttled ~20 Hz): the host solves the pose ----
		if ((tracker.roleInfo(0) || tracker.roleInfo(1)) && (now - last_angles_ms >= 50)) {
			last_angles_ms = now;
			MsgAngles ma; ma.t_ms = now;
			ma.serialA = tracker.roleSerial(0); ma.serialB = tracker.roleSerial(1);
			ma.haveA = 0; ma.haveB = 0;
			for (int i = 0; i < NUM_SENSORS; i++) {
				// Phase-only here; the FULL Gen-1 calibration is applied on the PC
				// (from MsgBaseCal). calibratedAngles() is kept in base_station for reference.
				float g[2][2] = { { 0, 0 }, { 0, 0 } };
				uint8_t hv[2] = { 0, 0 };
				for (int role = 0; role < 2; role++)
					for (int axis = 0; axis < 2; axis++)
						if (tracker.angle(i, role, axis, now, FRESH_MS, g[role][axis])) hv[role] |= (uint8_t)(1u << axis);
				ma.aA0[i] = g[0][0]; ma.aA1[i] = g[0][1];
				ma.aB0[i] = g[1][0]; ma.aB1[i] = g[1][1];
				if (hv[0] == 3) ma.haveA |= (uint8_t)(1u << i);
				if (hv[1] == 3) ma.haveB |= (uint8_t)(1u << i);
			}
			ma._pad = 0;
			comm.send(MsgType::Angles, &ma, sizeof(ma));
		}

		// ---- factory calibration for the host, every 2 s per known role --------
		if (now - last_basecal_ms >= 2000) {
			last_basecal_ms = now;
			for (int role = 0; role < 2; role++)
				if (const BaseStationInfo *bs = tracker.roleInfo(role)) sendBaseCal(*bs);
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

			// Decoded view per sensor: pulse counts, cross-check failures, selected sync
			// window center per slot (0.1 us), last sweep timing per ROLE, solo identity.
			for (int i = 0; i < NUM_SENSORS; i++) {
				if (!sensors[i].isWatching()) continue;
				const LighthouseSensor &d = decoders[i];
				comm.statusf(
					"dec S%d sy=%lu sw=%lu rej=%lu bad=%lu c0=%lu.%lu/%lu.%luus lk=%d%d tr=%d | A %lu/%luus B %lu/%luus solo=%08lX",
					i, (unsigned long)d.syncs(), (unsigned long)d.sweeps(),
					(unsigned long)d.rejectedPulses(), (unsigned long)d.inconsistentCycles(),
					(unsigned long)(d.syncCenterUs10(0) / 10), (unsigned long)(d.syncCenterUs10(0) % 10),
					(unsigned long)(d.syncCenterUs10(1) / 10), (unsigned long)(d.syncCenterUs10(1) % 10),
					d.syncLocked(0), d.syncLocked(1), tracker.sensorTrusted(i),
					(unsigned long)(tracker.lastDt(i, 0, 0) / 100), (unsigned long)(tracker.lastDt(i, 0, 1) / 100),
					(unsigned long)(tracker.lastDt(i, 1, 0) / 100), (unsigned long)(tracker.lastDt(i, 1, 1) / 100),
					(unsigned long)tracker.soloSerial(i));
			}

			// Calibrated angles for sensor 0 (millidegrees; ax0/ax1 = the two rotors).
			comm.statusf("ang S0 | A ax0=%ldmd ax1=%ldmd | B ax0=%ldmd ax1=%ldmd",
				angle_mdeg(0, 0, 0, now), angle_mdeg(0, 0, 1, now),
				angle_mdeg(0, 1, 0, now), angle_mdeg(0, 1, 1, now));

			comm.statusf("sweep: sent=%lu late=%lu ovf=%lu forced=%lu tim5off=%lu",
				(unsigned long)sweeps_sent, (unsigned long)assembler.lateSweeps(),
				(unsigned long)assembler.overflows(), (unsigned long)assembler.forcedCloses(),
				(unsigned long)tim5_off);

			comm.statusf("ootx: ok=%lu crcerr=%lu bases=%d A=%08lX%s B=%08lX%s soloDrop=%lu phMis=%lu vRej=%lu",
				(unsigned long)tracker.framesOk(), (unsigned long)tracker.framesBad(), tracker.numBases(),
				(unsigned long)tracker.roleSerial(0), tracker.roleInfo(0) ? "(cal)" : "",
				(unsigned long)tracker.roleSerial(1), tracker.roleInfo(1) ? "(cal)" : "",
				(unsigned long)tracker.droppedSolo(), (unsigned long)tracker.phaseMismatches(),
				(unsigned long)tracker.rejectedVotes());

			// ---- binary Status (1 Hz): base IDs + error counters (no on-chip pose) ----
			{
				MsgStatus st;
				st.uptime_ms = now;
				st.baseA_id = tracker.roleSerial(0); // role A (master)
				st.baseB_id = tracker.roleSerial(1); // role B (slave)
				st.baseB_in_A.q.w = 1; st.baseB_in_A.q.x = 0; st.baseB_in_A.q.y = 0; st.baseB_in_A.q.z = 0;
				st.baseB_in_A.t.x = 0; st.baseB_in_A.t.y = 0; st.baseB_in_A.t.z = 0; // unused (host solves)
				uint8_t flags = 0;
				if (tracker.roleInfo(0)) flags |= FLAG_BASEA_OOTX;
				if (tracker.roleInfo(1)) flags |= FLAG_BASEB_OOTX;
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
