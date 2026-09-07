/*
 * pose_math.h
 *
 *  Small inline helpers for rigid poses (3x3 row-major rotation + 3-vector
 *  translation) and unit quaternions, used to convert to/from the wire format
 *  and to compose the world transform: T_world = T_world_A * T_A_tracker.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#ifndef FIRMWARE_TRACKING_POSE_MATH_H_
#define FIRMWARE_TRACKING_POSE_MATH_H_

#include <math.h>

namespace posemath {

// Unit quaternion (w,x,y,z) -> 3x3 rotation, row-major.
inline void quatToMat(const float q[4], float R[9]) {
	float w=q[0], x=q[1], y=q[2], z=q[3];
	float n = sqrtf(w*w + x*x + y*y + z*z);
	if (n < 1e-9f) n = 1.0f;
	w/=n; x/=n; y/=n; z/=n;
	R[0]=1-2*(y*y+z*z); R[1]=2*(x*y-w*z);   R[2]=2*(x*z+w*y);
	R[3]=2*(x*y+w*z);   R[4]=1-2*(x*x+z*z); R[5]=2*(y*z-w*x);
	R[6]=2*(x*z-w*y);   R[7]=2*(y*z+w*x);   R[8]=1-2*(x*x+y*y);
}

// 3x3 rotation (row-major) -> unit quaternion (w,x,y,z).
inline void matToQuat(const float R[9], float q[4]) {
	float tr = R[0] + R[4] + R[8];
	if (tr > 0.0f) {
		float s = sqrtf(tr + 1.0f) * 2.0f;   // s = 4w
		q[0] = 0.25f * s;
		q[1] = (R[7] - R[5]) / s;
		q[2] = (R[2] - R[6]) / s;
		q[3] = (R[3] - R[1]) / s;
	} else if (R[0] > R[4] && R[0] > R[8]) {
		float s = sqrtf(1.0f + R[0] - R[4] - R[8]) * 2.0f; // s = 4x
		q[0] = (R[7] - R[5]) / s;
		q[1] = 0.25f * s;
		q[2] = (R[1] + R[3]) / s;
		q[3] = (R[2] + R[6]) / s;
	} else if (R[4] > R[8]) {
		float s = sqrtf(1.0f + R[4] - R[0] - R[8]) * 2.0f; // s = 4y
		q[0] = (R[2] - R[6]) / s;
		q[1] = (R[1] + R[3]) / s;
		q[2] = 0.25f * s;
		q[3] = (R[5] + R[7]) / s;
	} else {
		float s = sqrtf(1.0f + R[8] - R[0] - R[4]) * 2.0f; // s = 4z
		q[0] = (R[3] - R[1]) / s;
		q[1] = (R[2] + R[6]) / s;
		q[2] = (R[5] + R[7]) / s;
		q[3] = 0.25f * s;
	}
}

// Compose Tc = Ta * Tb  (Rc = Ra*Rb, tc = Ra*tb + ta). All row-major.
inline void compose(const float Ra[9], const float ta[3],
                    const float Rb[9], const float tb[3],
                    float Rc[9], float tc[3]) {
	for (int r = 0; r < 3; r++)
		for (int c = 0; c < 3; c++)
			Rc[r*3+c] = Ra[r*3+0]*Rb[0*3+c] + Ra[r*3+1]*Rb[1*3+c] + Ra[r*3+2]*Rb[2*3+c];
	for (int r = 0; r < 3; r++)
		tc[r] = Ra[r*3+0]*tb[0] + Ra[r*3+1]*tb[1] + Ra[r*3+2]*tb[2] + ta[r];
}

} // namespace posemath

#endif /* FIRMWARE_TRACKING_POSE_MATH_H_ */
