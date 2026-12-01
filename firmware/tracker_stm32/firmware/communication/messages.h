/*
 * messages.h
 *
 *  Wire message definitions shared by the STM32 firmware and any host (ESP32,
 *  Raspberry Pi/Python, ...). Every framed message's payload is one of the
 *  packed little-endian structs below.
 *
 *  Frame:  0xAA 0x55 | type(1) | len_lo len_hi | payload[len] | crc8(poly 0x07 over type..payload)
 *
 *  All geometry is float32, SI units (meters, radians) unless noted. Orientation
 *  is a unit quaternion (w,x,y,z). Multi-byte fields are little-endian and the
 *  structs are byte-packed (no padding) -> the Python `struct` format strings in
 *  the comments unpack each payload directly, e.g.:
 *      MsgSample:  struct.unpack('<I3f4fBBHHBBBB', payload)
 *      MsgPose  :  struct.unpack('<7f', payload)         # w,x,y,z, tx,ty,tz
 *      MsgSweep :  struct.unpack('<IIBBBB5I5HH', payload)
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_COMMUNICATION_MESSAGES_H_
#define FIRMWARE_COMMUNICATION_MESSAGES_H_

#include <stdint.h>

enum class MsgType : uint8_t {
	// --- text (host <- STM32), gated by log level ---
	Debug      = 0x01, // ASCII
	Init       = 0x02, // ASCII (boot)
	LogStatus  = 0x03, // ASCII (detailed status)
	// --- binary telemetry (host <- STM32) ---
	Sample     = 0x10, // MsgSample  : high-rate pose + status
	Status     = 0x11, // MsgStatus  : low-rate system info
	Angles     = 0x12, // MsgAngles  : per-solve raw bearings (off-board solving / debug)
	BaseCal    = 0x13, // MsgBaseCal : one base station's OOTX factory calibration
	Sweep      = 0x14, // MsgSweep   : one V1 cycle (one base, one rotor), raw timing per diode
	// --- config (host -> STM32) ---
	SetBaseB   = 0x20, // MsgPose    : base B pose in base A frame
	SetWorldA  = 0x21, // MsgPose    : base A pose in world frame (enables world output)
};

// Status / sample flag bits.
enum MsgFlags : uint16_t {
	FLAG_POSE_VALID   = 1u << 0,
	FLAG_BASEA_OOTX   = 1u << 1, // base A calibration decoded
	FLAG_BASEB_OOTX   = 1u << 2, // base B calibration decoded
	FLAG_BASEB_KNOWN  = 1u << 3, // base B extrinsic set (measured or calibrated)
	FLAG_CONV_LOCKED  = 1u << 4, // sign convention resolved
	FLAG_WORLD_SET    = 1u << 5, // T_world<-A provided; pos/quat are in world frame
	// quality: bits 6-7  (0=LOST,1=WEAK,2=TRACK,3=BAD)
	FLAG_QUAL_SHIFT   = 6,
	FLAG_QUAL_MASK    = 3u << 6,
	FLAG_SINGLE_DIODE = 1u << 8, // pose is a single-photodiode POSITION (quat = identity, no orientation)
};

// MsgSweep::flags. How the role of the diodes in this block was resolved (OR over
// all diodes), plus timebase information.
enum SweepFlags : uint8_t {
	SWEEP_ROLE_PAIRED = 1u << 0, // role from the TDM order of a paired cycle (master/slave)
	SWEEP_ROLE_PHASE  = 1u << 1, // solo sensor: role from the phase reference of its timebase
	SWEEP_ROLE_SERIAL = 1u << 2, // solo sensor: role from its decoded OOTX serial
	SWEEP_TIM5        = 1u << 3, // contains a diode captured on TIM5, mapped to TIM2 time
	SWEEP_DUPLICATE   = 1u << 4, // a diode was hit twice in this cycle (wider pulse kept)
};

#pragma pack(push, 1)

struct MsgQuat { float w, x, y, z; };                 // 16 B
struct MsgVec3 { float x, y, z; };                    // 12 B
struct MsgPose { MsgQuat q; MsgVec3 t; };             // 28 B  ('<7f' = w,x,y,z,tx,ty,tz)

// host <- STM32, high rate. '<I3f4fBBHHBBBB'
struct MsgSample {
	uint32_t t_ms;      // firmware uptime (ms)
	MsgVec3  pos;       // position (world frame if FLAG_WORLD_SET, else base-A)
	MsgQuat  quat;      // orientation (same frame as pos)
	uint8_t  nA;        // base-A sensors used
	uint8_t  nB;        // base-B sensors used
	uint16_t rms_mdeg;  // residual RMS, millidegrees
	uint16_t flags;     // MsgFlags
	// Per-sensor (diode) state this solve. Bit i = sensor i (0..4).
	uint8_t  watch;     // sensor configured & capturing (TS4231 in WATCH)
	uint8_t  seenA;     // sensor has a fresh COMPLETE base-A bearing (both rotor axes)
	uint8_t  seenB;     // sensor has a fresh COMPLETE base-B bearing (both rotor axes)
	uint8_t  _pad;      // reserved (keep size even)
};

// host <- STM32, low rate. '<III' + '<7f' + 'BBH' + 'II'
struct MsgStatus {
	uint32_t uptime_ms;
	uint32_t baseA_id;
	uint32_t baseB_id;
	MsgPose  baseB_in_A; // current base B extrinsic (zero if unknown)
	uint8_t  flags;      // low byte of MsgFlags
	uint8_t  convention; // resolved sign convention (0..3)
	uint16_t _reserved;
	uint32_t edge_drops; // total dropped capture edges
	uint32_t tx_drops;   // total dropped TX bytes
};

// host <- STM32, per-solve raw bearings (5 sensors). For off-board solving /
// debugging: stream the calibrated sweep angles so a host (ESP32/PC) can solve
// the pose itself. Angles are radians; 0 where invalid (see haveA/haveB).
// '<3I20fBBH'
struct MsgAngles {
	uint32_t t_ms;
	uint32_t serialA;     // OOTX serial of role-A base (master), 0 if unknown
	uint32_t serialB;     // OOTX serial of role-B base (slave)
	float    aA0[5], aA1[5]; // base A rotor-0 / rotor-1 angle per sensor (rad)
	float    aB0[5], aB1[5]; // base B
	uint8_t  haveA;       // bit i: sensor i has BOTH base-A axes
	uint8_t  haveB;       // bit i: sensor i has BOTH base-B axes
	uint16_t _pad;
};

// host <- STM32, on every new/changed OOTX frame and every ~2 s per role.
// The base station's factory calibration exactly as decoded from OOTX, so the
// host does not need a hardcoded per-serial table. '<IHBB10f'
//   fields: serial, fw_version, mode (0xFF = not sent), role (0=A,1=B,0xFF=none),
//           phase0, phase1, tilt0, tilt1, curve0, curve1, gibphase0, gibphase1,
//           gibmag0, gibmag1          (rotor 0 / rotor 1)
struct MsgBaseCal {
	uint32_t serial;
	uint16_t fw_version;
	uint8_t  mode;
	uint8_t  role;
	float    phase[2];
	float    tilt[2];
	float    curve[2];
	float    gibphase[2];
	float    gibmag[2];
};

// host <- STM32, one per Lighthouse V1 cycle: one base station (role), one rotor
// (axis), all diodes that the sweep hit. Raw timing instead of angles, so the host
// can apply the full OOTX calibration and knows when each diode was hit:
//     t_hit[i] = t_sync + dt[i]                       (ticks of 10 ns, TIM2 time)
//     angle[i] = (dt[i] - 400000) * 2*pi*60 / 1e8      (rad, before calibration)
// dt[i] is measured against diode i's own detection of the sync, so the angle does
// not depend on the timebase; t_sync is the sync of the SWEEPING base (master or
// slave) as seen by the first diode of the block, converted to TIM2 time. It wraps
// every 2^32 ticks (42.9 s) -> unwrap on the host. '<IIBBBB5I5HH'
struct MsgSweep {
	uint32_t t_sync;    // sync start of the sweeping base, TIM2 ticks (10 ns)
	uint32_t serial;    // OOTX serial of that base (0 = not known yet)
	uint8_t  role;      // 0 = A (master), 1 = B (slave)
	uint8_t  axis;      // rotor 0 / 1
	uint8_t  valid;     // bit i = diode i hit in this cycle
	uint8_t  flags;     // SweepFlags
	uint32_t dt[5];     // sweep pulse CENTER - own sync start (ticks), 0 if not valid
	uint16_t width[5];  // sweep pulse width (0.1 us), 0 if not valid
	uint16_t seq;       // block counter, +1 per sent block (gaps = lost on the link)
};

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(MsgPose) == 28, "MsgPose must be packed to 28 bytes");
static_assert(sizeof(MsgSample) == 42, "MsgSample must be packed to 42 bytes");
static_assert(sizeof(MsgStatus) == 52, "MsgStatus must be packed to 52 bytes");
static_assert(sizeof(MsgAngles) == 96, "MsgAngles must be packed to 96 bytes");
static_assert(sizeof(MsgBaseCal) == 48, "MsgBaseCal must be packed to 48 bytes");
static_assert(sizeof(MsgSweep) == 44, "MsgSweep must be packed to 44 bytes");
#endif

#endif /* FIRMWARE_COMMUNICATION_MESSAGES_H_ */
