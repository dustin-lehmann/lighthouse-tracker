/*
 * tracker_pose.cpp
 *
 *  See tracker_pose.h. LM PnP (numerical Jacobian) in base-A frame, with optional
 *  base-B fusion and base-B auto-calibration.
 *
 *  Created on: Jun 14, 2026
 *      Author: lehmann
 */

#include "tracker_pose.h"
#include <math.h>

static constexpr int   LM_ITERS    = 6;
static constexpr float LM_LAMBDA0  = 1e-3f;
static constexpr float VALID_GATE  = 0.05f; // rad (~2.9 deg): accept tracker pose
static constexpr float CALIB_GATE  = 0.02f; // rad (~1.1 deg): accept base-B calib

static const float CAND[4][2] = { { 1, 1 }, { 1, -1 }, { -1, 1 }, { -1, -1 } };

// ---- small linear algebra --------------------------------------------------
static void mat3_mul(const float A[9], const float B[9], float C[9]) {
	for (int r = 0; r < 3; r++)
		for (int c = 0; c < 3; c++)
			C[r*3+c] = A[r*3+0]*B[0*3+c] + A[r*3+1]*B[1*3+c] + A[r*3+2]*B[2*3+c];
}
static void rodrigues(const float w[3], float R[9]) {
	float th = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
	if (th < 1e-9f) { R[0]=1;R[1]=0;R[2]=0;R[3]=0;R[4]=1;R[5]=0;R[6]=0;R[7]=0;R[8]=1; return; }
	float x=w[0]/th, y=w[1]/th, z=w[2]/th, c=cosf(th), s=sinf(th), C=1-c;
	R[0]=c+x*x*C;   R[1]=x*y*C-z*s; R[2]=x*z*C+y*s;
	R[3]=y*x*C+z*s; R[4]=c+y*y*C;   R[5]=y*z*C-x*s;
	R[6]=z*x*C-y*s; R[7]=z*y*C+x*s; R[8]=c+z*z*C;
}
static bool solveLin(float *A, float *b, float *x, int n) {
	for (int col = 0; col < n; col++) {
		int piv = col; float best = fabsf(A[col*n+col]);
		for (int r = col+1; r < n; r++) { float v = fabsf(A[r*n+col]); if (v>best){best=v;piv=r;} }
		if (best < 1e-12f) return false;
		if (piv != col) {
			for (int c=0;c<n;c++){float t=A[col*n+c];A[col*n+c]=A[piv*n+c];A[piv*n+c]=t;}
			float t=b[col];b[col]=b[piv];b[piv]=t;
		}
		float d=A[col*n+col];
		for (int r=col+1;r<n;r++){ float f=A[r*n+col]/d; for(int c=col;c<n;c++) A[r*n+c]-=f*A[col*n+c]; b[r]-=f*b[col]; }
	}
	for (int r=n-1;r>=0;r--){ float s=b[r]; for(int c=r+1;c<n;c++) s-=A[r*n+c]*x[c]; x[r]=s/A[r*n+r]; }
	return true;
}
static inline float wrapPi(float a) {
	while (a >  3.14159265f) a -= 6.28318531f;
	while (a < -3.14159265f) a += 6.28318531f;
	return a;
}
static inline bool poseSane(const float t[3]) {
	return t[2] > 0.05f && t[2] < 30.0f && fabsf(t[0]) < 30.0f && fabsf(t[1]) < 30.0f;
}

// Build R (columns = base axes in A frame) for a base at `eye` looking at `target`.
static void lookAt(const float eye[3], const float target[3], float R[9]) {
	float z[3] = { target[0]-eye[0], target[1]-eye[1], target[2]-eye[2] };
	float zn = sqrtf(z[0]*z[0]+z[1]*z[1]+z[2]*z[2]); if (zn<1e-6f) zn=1; for(int i=0;i<3;i++) z[i]/=zn;
	float up[3] = { 0, 1, 0 };
	if (fabsf(z[1]) > 0.95f) { up[0]=1; up[1]=0; } // z near world-up -> use x as up
	float x[3] = { up[1]*z[2]-up[2]*z[1], up[2]*z[0]-up[0]*z[2], up[0]*z[1]-up[1]*z[0] };
	float xn = sqrtf(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]); if (xn<1e-6f) xn=1; for(int i=0;i<3;i++) x[i]/=xn;
	float y[3] = { z[1]*x[2]-z[2]*x[1], z[2]*x[0]-z[0]*x[2], z[0]*x[1]-z[1]*x[0] };
	R[0]=x[0]; R[1]=y[0]; R[2]=z[0];
	R[3]=x[1]; R[4]=y[1]; R[5]=z[1];
	R[6]=x[2]; R[7]=y[2]; R[8]=z[2];
}

// ---- PoseSolver ------------------------------------------------------------
void PoseSolver::init(const TrackerGeometry &geom) {
	geom_ = geom; pose_ = Pose{};
	conv_locked_ = false; conv_idx_ = -1;
	have_B_ = false;
}

void PoseSolver::forceConvention(int idx) {
	if (idx < 0 || idx > 3) return;
	sign0_ = CAND[idx][0]; sign1_ = CAND[idx][1];
	conv_idx_ = idx; conv_locked_ = true; // skip the auto-search
}

void PoseSolver::setBaseB(const float R_AB[9], const float t_AB[3]) {
	for (int i=0;i<9;i++) R_AB_[i]=R_AB[i];
	for (int i=0;i<3;i++) t_AB_[i]=t_AB[i];
	have_B_ = true;
}

void PoseSolver::projectA(const float R[9], const float t[3], const float b[3], float &a0, float &a1) const {
	float qx=R[0]*b[0]+R[1]*b[1]+R[2]*b[2]+t[0];
	float qy=R[3]*b[0]+R[4]*b[1]+R[5]*b[2]+t[1];
	float qz=R[6]*b[0]+R[7]*b[1]+R[8]*b[2]+t[2];
	a0=atan2f(sign0_*qx, qz); a1=atan2f(sign1_*qy, qz);
}

void PoseSolver::projectB(const float R[9], const float t[3], const float b[3], float &a0, float &a1) const {
	float qx=R[0]*b[0]+R[1]*b[1]+R[2]*b[2]+t[0];
	float qy=R[3]*b[0]+R[4]*b[1]+R[5]*b[2]+t[1];
	float qz=R[6]*b[0]+R[7]*b[1]+R[8]*b[2]+t[2];
	float v0=qx-t_AB_[0], v1=qy-t_AB_[1], v2=qz-t_AB_[2];      // p_A - t_AB
	float bx=R_AB_[0]*v0+R_AB_[3]*v1+R_AB_[6]*v2;              // R_AB^T * v
	float by=R_AB_[1]*v0+R_AB_[4]*v1+R_AB_[7]*v2;
	float bz=R_AB_[2]*v0+R_AB_[5]*v1+R_AB_[8]*v2;
	a0=atan2f(sign0_*bx, bz); a1=atan2f(sign1_*by, bz);
}

float PoseSolver::costAndResiduals(const float R[9], const float t[3], float *r) const {
	float cost=0; int m=0;
	for (int k=0;k<nObsA_;k++){ int i=idxA_[k]; float a0,a1; projectA(R,t,geom_.sensor[i],a0,a1);
		float r0=wrapPi(a0-m0A_[i]), r1=wrapPi(a1-m1A_[i]); r[m++]=r0; r[m++]=r1; cost+=r0*r0+r1*r1; }
	if (fuse_) for (int k=0;k<nObsB_;k++){ int i=idxB_[k]; float a0,a1; projectB(R,t,geom_.sensor[i],a0,a1);
		float r0=wrapPi(a0-m0B_[i]), r1=wrapPi(a1-m1B_[i]); r[m++]=r0; r[m++]=r1; cost+=r0*r0+r1*r1; }
	return 0.5f*cost;
}

// Shared LM body, parameterized by cost function + residual count.
#define LM_BODY(COSTFN, RMAX)                                                            \
	const int M = (RMAX);                                                                \
	float r[4*POSE_MAX_SENSORS], rp[4*POSE_MAX_SENSORS], J[4*POSE_MAX_SENSORS][6];       \
	float lambda = LM_LAMBDA0;                                                           \
	float cost = COSTFN(R, t, r); float prevCost = cost;                                                        \
	for (int it=0; it<LM_ITERS; it++) {                                                  \
		const float epsT=1e-4f, epsR=1e-4f;                                             \
		for (int p=0;p<6;p++){                                                           \
			float Rp[9],tp[3]; for(int i=0;i<9;i++)Rp[i]=R[i]; for(int i=0;i<3;i++)tp[i]=t[i]; \
			float eps; if(p<3){tp[p]+=epsT;eps=epsT;} else { float w[3]={0,0,0}; w[p-3]=epsR; \
				float dR[9],tmp[9]; rodrigues(w,dR); mat3_mul(dR,R,tmp); for(int i=0;i<9;i++)Rp[i]=tmp[i]; eps=epsR; } \
			COSTFN(Rp,tp,rp); for(int q=0;q<M;q++) J[q][p]=(rp[q]-r[q])/eps;             \
		}                                                                               \
		float JtJ[36],g[6];                                                             \
		for(int a=0;a<6;a++){ g[a]=0; for(int q=0;q<M;q++) g[a]-=J[q][a]*r[q];           \
			for(int b=0;b<6;b++){ float s=0; for(int q=0;q<M;q++) s+=J[q][a]*J[q][b]; JtJ[a*6+b]=s; } } \
		bool improved=false;                                                            \
		for(int tryi=0;tryi<5&&!improved;tryi++){                                        \
			float A[36]; for(int i=0;i<36;i++)A[i]=JtJ[i];                               \
			for(int d=0;d<6;d++)A[d*6+d]+=lambda*A[d*6+d]+1e-9f;                          \
			float bvec[6]; for(int i=0;i<6;i++)bvec[i]=g[i]; float dx[6];                \
			if(!solveLin(A,bvec,dx,6)){lambda*=10;continue;}                             \
			float tn[3]={t[0]+dx[0],t[1]+dx[1],t[2]+dx[2]}, w[3]={dx[3],dx[4],dx[5]};     \
			float dR[9],Rn[9]; rodrigues(w,dR); mat3_mul(dR,R,Rn);                       \
			float cn=COSTFN(Rn,tn,rp);                                                   \
			if(cn<cost){ for(int i=0;i<9;i++)R[i]=Rn[i]; for(int i=0;i<3;i++)t[i]=tn[i]; \
				for(int i=0;i<M;i++){r[i]=rp[i];} cost=cn; lambda*=0.5f; improved=true; }   \
			else lambda*=10; }                                                          \
		if(!improved){break;} if(prevCost - cost < 1e-9f){break;} prevCost = cost; }                                                          \
	return sqrtf(2.0f*cost/(float)M);

float PoseSolver::runLM(float R[9], float t[3]) const {
	LM_BODY(costAndResiduals, 2 * (nObsA_ + (fuse_ ? nObsB_ : 0)))
}

void PoseSolver::lastPerBaseRms(float &rmsA, float &rmsB) const {
	float sA = 0, sB = 0; int mA = 0, mB = 0;
	for (int k = 0; k < nObsA_; k++) { int i = idxA_[k]; float a0, a1;
		projectA(pose_.R, pose_.t, geom_.sensor[i], a0, a1);
		float r0 = wrapPi(a0 - m0A_[i]), r1 = wrapPi(a1 - m1A_[i]); sA += r0*r0 + r1*r1; mA += 2; }
	if (fuse_) for (int k = 0; k < nObsB_; k++) { int i = idxB_[k]; float a0, a1;
		projectB(pose_.R, pose_.t, geom_.sensor[i], a0, a1);
		float r0 = wrapPi(a0 - m0B_[i]), r1 = wrapPi(a1 - m1B_[i]); sB += r0*r0 + r1*r1; mB += 2; }
	rmsA = mA ? sqrtf(sA / (float)mA) : 0.0f;
	rmsB = mB ? sqrtf(sB / (float)mB) : 0.0f;
}

// ---- base B calibration ----------------------------------------------------
float PoseSolver::calibCost(const float R[9], const float t[3], float *r) const {
	float cost=0; int m=0;
	for (int k=0;k<cn_;k++){ int i=cidx_[k];
		float v0=cpA_[i][0]-t[0], v1=cpA_[i][1]-t[1], v2=cpA_[i][2]-t[2];
		float bx=R[0]*v0+R[3]*v1+R[6]*v2, by=R[1]*v0+R[4]*v1+R[7]*v2, bz=R[2]*v0+R[5]*v1+R[8]*v2;
		float a0=atan2f(sign0_*bx, bz), a1=atan2f(sign1_*by, bz);
		float r0=wrapPi(a0-cm0_[i]), r1=wrapPi(a1-cm1_[i]); r[m++]=r0; r[m++]=r1; cost+=r0*r0+r1*r1; }
	return 0.5f*cost;
}
float PoseSolver::calibLM(float R[9], float t[3]) const {
	LM_BODY(calibCost, 2 * cn_)
}

bool PoseSolver::calibrateBaseB(const float a0B[POSE_MAX_SENSORS],
                                const float a1B[POSE_MAX_SENSORS],
                                const uint8_t haveB[POSE_MAX_SENSORS]) {
	if (!pose_.valid) return false;
	cn_ = 0; cm0_ = a0B; cm1_ = a1B;
	float centroid[3] = { 0, 0, 0 };
	for (int i = 0; i < geom_.n; i++) {
		if ((haveB[i] & 0x3) != 0x3) continue;
		const float *b = geom_.sensor[i];
		cpA_[i][0] = pose_.R[0]*b[0]+pose_.R[1]*b[1]+pose_.R[2]*b[2]+pose_.t[0];
		cpA_[i][1] = pose_.R[3]*b[0]+pose_.R[4]*b[1]+pose_.R[5]*b[2]+pose_.t[1];
		cpA_[i][2] = pose_.R[6]*b[0]+pose_.R[7]*b[1]+pose_.R[8]*b[2]+pose_.t[2];
		centroid[0]+=cpA_[i][0]; centroid[1]+=cpA_[i][1]; centroid[2]+=cpA_[i][2];
		cidx_[cn_++] = i;
	}
	if (cn_ < 4) return false;
	for (int j=0;j<3;j++) centroid[j] /= (float)cn_;

	// Multi-start PnP for base B: seed it around the tracker, looking at it.
	const float D = 3.0f;
	const float azs[8] = { 0.0f, 0.785f, 1.571f, 2.356f, 3.142f, 3.927f, 4.712f, 5.498f };
	const float els[2] = { -0.35f, 0.35f };
	float bestRms = 1e30f, bestR[9], bestT[3];
	for (int ai = 0; ai < 8; ai++) {
		for (int ei = 0; ei < 2; ei++) {
			float ce = cosf(els[ei]);
			float dir[3] = { ce*cosf(azs[ai]), sinf(els[ei]), ce*sinf(azs[ai]) };
			float eye[3] = { centroid[0]+D*dir[0], centroid[1]+D*dir[1], centroid[2]+D*dir[2] };
			float R[9]; lookAt(eye, centroid, R);
			float t[3] = { eye[0], eye[1], eye[2] };
			float rms = calibLM(R, t);
			if (rms < bestRms) { bestRms = rms; for(int i=0;i<9;i++)bestR[i]=R[i]; for(int i=0;i<3;i++)bestT[i]=t[i]; }
		}
	}
	if (bestRms > CALIB_GATE) return false;
	setBaseB(bestR, bestT);
	return true;
}

// ---- tracker pose solve ----------------------------------------------------
bool PoseSolver::solve(const float a0A[POSE_MAX_SENSORS], const float a1A[POSE_MAX_SENSORS],
                       const uint8_t haveA[POSE_MAX_SENSORS],
                       const float a0B[POSE_MAX_SENSORS], const float a1B[POSE_MAX_SENSORS],
                       const uint8_t haveB[POSE_MAX_SENSORS]) {
	m0A_ = a0A; m1A_ = a1A; m0B_ = a0B; m1B_ = a1B;
	nObsA_ = 0;
	for (int i = 0; i < geom_.n; i++)
		if ((haveA[i] & 0x3) == 0x3) idxA_[nObsA_++] = i;
	nObsB_ = 0;
	fuse_ = have_B_ && a0B && a1B && haveB;
	if (fuse_)
		for (int i = 0; i < geom_.n; i++)
			if ((haveB[i] & 0x3) == 0x3) idxB_[nObsB_++] = i;

	// Need >= 6 residuals (>= 3 bearings) from any combination of bases. Base A is
	// not mandatory: with base B's extrinsic known, base B alone is a valid PnP.
	const int M = 2 * (nObsA_ + (fuse_ ? nObsB_ : 0));
	if (M < 6) { pose_.valid = false; return false; }

	const float SEED_R[9] = { 1,0,0, 0,1,0, 0,0,1 };
	const float SEED_T[3] = { 0, 0, 2 };

	// Resolve the sign convention once, from base A only, needing >=4 base-A points.
	if (!conv_locked_ && nObsA_ >= 4) {
		bool savedFuse = fuse_; fuse_ = false;       // convention search: base A only
		float bestRms = 1e30f, bestR[9], bestT[3]; int bestK = 0;
		for (int k = 0; k < 4; k++) {
			sign0_ = CAND[k][0]; sign1_ = CAND[k][1];
			float R[9]; for(int j=0;j<9;j++)R[j]=SEED_R[j];
			float t[3]; for(int j=0;j<3;j++)t[j]=SEED_T[j];
			float rms = runLM(R, t);
			if (rms < bestRms - 1e-4f && poseSane(t)) { bestRms=rms; bestK=k;
				for(int j=0;j<9;j++){bestR[j]=R[j];} for(int j=0;j<3;j++)bestT[j]=t[j]; }
		}
		sign0_ = CAND[bestK][0]; sign1_ = CAND[bestK][1]; conv_idx_ = bestK;
		fuse_ = savedFuse; rms_ = bestRms;
		if (bestRms < VALID_GATE && poseSane(bestT)) {
			for(int j=0;j<9;j++){pose_.R[j]=bestR[j];} for(int j=0;j<3;j++)pose_.t[j]=bestT[j];
			pose_.valid = true; conv_locked_ = true;
		} else { pose_.valid = false; }
		return pose_.valid;
	}
	if (!conv_locked_) { sign0_ = CAND[0][0]; sign1_ = CAND[0][1]; conv_idx_ = 0; }

	// Track: refine from the previous pose (basin continuity).
	float R[9]; for(int j=0;j<9;j++)R[j]=pose_.R[j];
	float t[3]; for(int j=0;j<3;j++)t[j]=pose_.t[j];
	float rms = runLM(R, t);
	if (rms > VALID_GATE || !poseSane(t)) {        // diverged -> cold re-acquire
		float R2[9]; for(int j=0;j<9;j++)R2[j]=SEED_R[j];
		float t2[3]; for(int j=0;j<3;j++)t2[j]=SEED_T[j];
		float rms2 = runLM(R2, t2);
		if (rms2 < rms && poseSane(t2)) { for(int j=0;j<9;j++)R[j]=R2[j]; for(int j=0;j<3;j++)t[j]=t2[j]; rms=rms2; }
	}
	rms_ = rms;
	if (rms < VALID_GATE && poseSane(t)) {
		for(int j=0;j<9;j++){pose_.R[j]=R[j];} for(int j=0;j<3;j++)pose_.t[j]=t[j];
		pose_.valid = true;
	} else {
		pose_.valid = false; // keep last good pose as seed (basin continuity)
	}
	return pose_.valid;
}
