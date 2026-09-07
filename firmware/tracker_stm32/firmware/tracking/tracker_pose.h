/*
 * tracker_pose.h
 *
 *  6-DoF pose solver (Perspective-n-Point) in BASE A's frame, optionally fusing
 *  BASE B. A Lighthouse base is geometrically a camera: each sensor's two sweep
 *  angles form a bearing. With the 5 sensors' known body-frame positions we solve
 *  the tracker pose (body->base-A) via Levenberg-Marquardt + numerical Jacobian.
 *
 *  Projection (a base looks along +Z):
 *      ax0 = atan2(s0 * q.x, q.z), ax1 = atan2(s1 * q.y, q.z)
 *    base A: q = R*b + t
 *    base B: q = R_AB^T * ((R*b + t) - t_AB)     [base B pose in A: p_A=R_AB*p_B+t_AB]
 *
 *  The sign convention (s0/s1) is fixed/protocol; auto-resolved once from base A.
 *  Base B's extrinsic (R_AB, t_AB) is either supplied (measured) or auto-
 *  calibrated from a static observation. Fusing base B removes the planar
 *  two-fold ambiguity that single-base tracking of a flat sensor plane suffers.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_TRACKER_POSE_H_
#define FIRMWARE_TRACKING_TRACKER_POSE_H_

#include <stdint.h>

static constexpr int POSE_MAX_SENSORS = 8;

struct TrackerGeometry {
	int   n = 0;
	float sensor[POSE_MAX_SENSORS][3] = {};   // body-frame positions, meters
};

struct Pose {
	float R[9] = { 1,0,0, 0,1,0, 0,0,1 };     // body->base-A rotation (row-major)
	float t[3] = { 0, 0, 2 };                 // tracker origin in base-A frame, m
	bool  valid = false;
};

class PoseSolver {
public:
	void init(const TrackerGeometry &geom);

	// Force a fixed sign convention (0..3) instead of auto-resolving it. Use this
	// when the auto-search is unreliable (e.g. a coplanar sensor layout viewed
	// head-on, where two conventions tie). Makes the basin deterministic per boot.
	void forceConvention(int idx);

	// Base B extrinsic: base B pose expressed in base A's frame (p_A = R_AB p_B + t_AB).
	void setBaseB(const float R_AB[9], const float t_AB[3]);
	void clearBaseB() { have_B_ = false; }
	bool haveBaseB() const { return have_B_; }
	const float *baseB_R() const { return R_AB_; }
	const float *baseB_t() const { return t_AB_; }

	// Auto-calibrate base B from a STATIC observation: uses the current (base-A)
	// pose to get sensor positions in A, then PnP-fits base B to its bearings.
	// Needs a valid current pose + >=4 sensors with both base-B angles.
	bool calibrateBaseB(const float a0B[POSE_MAX_SENSORS],
	                    const float a1B[POSE_MAX_SENSORS],
	                    const uint8_t haveB[POSE_MAX_SENSORS]);

	// Solve the tracker pose. Base A is required; base B is fused if its extrinsic
	// is known AND base-B angles are supplied.
	bool solve(const float a0A[POSE_MAX_SENSORS], const float a1A[POSE_MAX_SENSORS],
	           const uint8_t haveA[POSE_MAX_SENSORS],
	           const float a0B[POSE_MAX_SENSORS] = nullptr,
	           const float a1B[POSE_MAX_SENSORS] = nullptr,
	           const uint8_t haveB[POSE_MAX_SENSORS] = nullptr);

	const Pose &pose() const { return pose_; }
	float lastRmsRad() const { return rms_; }
	// Residual RMS (rad) split per base at the current pose — to see whether base A
	// or base B is the inconsistent one when a fused solve is BAD.
	void  lastPerBaseRms(float &rmsA, float &rmsB) const;
	int   usedA() const { return nObsA_; } // base-A sensors used
	int   usedB() const { return nObsB_; } // base-B sensors used (fused)
	int   convention() const { return conv_idx_; }

private:
	void  projectA(const float R[9], const float t[3], const float b[3], float &a0, float &a1) const;
	void  projectB(const float R[9], const float t[3], const float b[3], float &a0, float &a1) const;
	float costAndResiduals(const float R[9], const float t[3], float *r) const; // A (+B if fused)
	float runLM(float R[9], float t[3]) const;
	// base B extrinsic LM (optimizes R_AB/t_AB against stored calib data)
	float calibCost(const float R[9], const float t[3], float *r) const;
	float calibLM(float R[9], float t[3]) const;

	TrackerGeometry geom_;
	Pose  pose_;
	float rms_ = 0.0f;

	float sign0_ = 1.0f, sign1_ = 1.0f;
	bool  conv_locked_ = false;
	int   conv_idx_ = -1;

	bool  have_B_ = false;
	float R_AB_[9] = { 1,0,0, 0,1,0, 0,0,1 };
	float t_AB_[3] = { 0, 0, 0 };

	// scratch: current tracking solve
	const float *m0A_ = nullptr, *m1A_ = nullptr, *m0B_ = nullptr, *m1B_ = nullptr;
	int idxA_[POSE_MAX_SENSORS] = {}; int nObsA_ = 0;
	int idxB_[POSE_MAX_SENSORS] = {}; int nObsB_ = 0;
	bool fuse_ = false;

	// scratch: base B calibration
	float cpA_[POSE_MAX_SENSORS][3] = {}; // sensor positions in A frame
	const float *cm0_ = nullptr, *cm1_ = nullptr;
	int   cidx_[POSE_MAX_SENSORS] = {}; int cn_ = 0;
};

#endif /* FIRMWARE_TRACKING_TRACKER_POSE_H_ */
