#ifndef PHONEVR_TAG_YAW_MATH_H
#define PHONEVR_TAG_YAW_MATH_H

// Pure maths for the tag yaw anchor (no Android, no AprilTag): frames, and how much the filter's
// yaw has drifted according to a tag sighting. Matrices are row-major double[9].
//
// FRAMES
//   world (filter): y up, forward -z. head: x right, y up, forward -z.
//   camera (OpenCV / AprilTag): x right in the image, y down, z out of the lens.
//   tag (AprilTag): x right, y down (as you read the tag), z INTO the tag.
//   R_wt = R_wh * R_hc * R_ct  (tag pose in the filter's world frame, from one sighting)
//
// If the tag hasn't moved, R_wt is constant while the filter is right. If the filter's yaw has
// drifted by delta (filter turned by Ry(delta) relative to the truth), a sighting gives
// R_wt' = Ry(delta) * R_wt, so  D = R_wt' * R_wt_ref^T = Ry(delta)  and delta = atan2(D02-D20, D00+D22).

#include <cmath>

#include "head_orientation_filter.h"

namespace phonevr {
namespace tagyaw {

inline void mul3(const double a[9], const double b[9], double r[9]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
}

inline void transpose3(const double a[9], double r[9]) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r[i * 3 + j] = a[j * 3 + i];
}

inline void quatToMat(const Quatd &q, double r[9]) {
    double x = q.x, y = q.y, z = q.z, w = q.w;
    r[0] = 1 - 2 * (y * y + z * z); r[1] = 2 * (x * y - w * z);     r[2] = 2 * (x * z + w * y);
    r[3] = 2 * (x * y + w * z);     r[4] = 1 - 2 * (x * x + z * z); r[5] = 2 * (y * z - w * x);
    r[6] = 2 * (x * z - w * y);     r[7] = 2 * (y * z + w * x);     r[8] = 1 - 2 * (x * x + y * y);
}

// Angle between two orientations, degrees.
inline double angleBetweenDeg(const Quatd &a, const Quatd &b) {
    double d = std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    return 2.0 * std::acos(std::min(1.0, d)) * 180.0 / M_PI;
}

// Camera axes (x right in the image, y down, z out of the lens) written in the Android device
// frame (x right, y up, z out of the screen, portrait), for a BACK camera whose sensor
// orientation is `deg` (ACAMERA_SENSOR_ORIENTATION: clockwise rotation needed to show the raw
// image upright in the natural orientation). Columns of the result.
inline void cameraInDevice(int deg, double c[9]) {
    // columns: camera x, camera y, camera z
    double cx[3], cy[3];
    switch (((deg % 360) + 360) % 360) {
        case 0:   cx[0] = 1;  cx[1] = 0;  cx[2] = 0; cy[0] = 0;  cy[1] = -1; cy[2] = 0; break;
        case 90:  cx[0] = 0;  cx[1] = -1; cx[2] = 0; cy[0] = -1; cy[1] = 0;  cy[2] = 0; break;
        case 180: cx[0] = -1; cx[1] = 0;  cx[2] = 0; cy[0] = 0;  cy[1] = 1;  cy[2] = 0; break;
        default:  cx[0] = 0;  cx[1] = 1;  cx[2] = 0; cy[0] = 1;  cy[1] = 0;  cy[2] = 0; break;  // 270
    }
    for (int i = 0; i < 3; i++) { c[i * 3] = cx[i]; c[i * 3 + 1] = cy[i]; }
    c[2] = 0; c[5] = 0; c[8] = -1;  // camera z = -device z
}

// head_from_camera. The sensor source maps device -> head as (-y, x, z) when device +x points up
// (sign +1) and (y, -x, z) otherwise (sign -1).
inline void headFromCamera(int sensorOrientationDeg, int sign, double r[9]) {
    double c[9];
    cameraInDevice(sensorOrientationDeg, c);
    double h[9];
    if (sign >= 0) { double t[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1}; for (int i = 0; i < 9; i++) h[i] = t[i]; }
    else           { double t[9] = {0, 1, 0, -1, 0, 0, 0, 0, 1};  for (int i = 0; i < 9; i++) h[i] = t[i]; }
    mul3(h, c, r);
}

// Tag orientation in the filter's world frame.
inline void tagInWorld(const Quatd &filterQ, const double Rhc[9], const double Rct[9], double Rwt[9]) {
    double Rwh[9], tmp[9];
    quatToMat(filterQ, Rwh);
    mul3(Rwh, Rhc, tmp);
    mul3(tmp, Rct, Rwt);
}

// Yaw drift of the filter in radians relative to a reference sighting, and how far D is from a
// pure yaw rotation (degrees). A planar-ambiguity flip shows up as a large tilt.
inline double yawDrift(const double Rwt[9], const double RwtRef[9], double *tiltDeg) {
    double refT[9], D[9];
    transpose3(RwtRef, refT);
    mul3(Rwt, refT, D);
    if (tiltDeg) *tiltDeg = std::acos(std::max(-1.0, std::min(1.0, D[4]))) * 180.0 / M_PI;
    return std::atan2(D[2] - D[6], D[0] + D[8]);
}

// For capturing the reference: how far the tag's "down" axis is from world down, degrees.
// (A tag stuck upright on a wall has its y axis pointing at the floor.)
inline double tagUprightErrorDeg(const double Rwt[9]) {
    double c = -Rwt[4];  // y axis in world = column 1; dot with (0,-1,0)
    return std::acos(std::max(-1.0, std::min(1.0, c))) * 180.0 / M_PI;
}

// Direction the camera looks along, in the filter's world frame.
inline void cameraAxisWorld(const Quatd &filterQ, const double Rhc[9], double out[3]) {
    double Rwh[9], Rwc[9];
    quatToMat(filterQ, Rwh);
    mul3(Rwh, Rhc, Rwc);
    out[0] = Rwc[2]; out[1] = Rwc[5]; out[2] = Rwc[8];
}

}  // namespace tagyaw
}  // namespace phonevr

#endif  // PHONEVR_TAG_YAW_MATH_H
