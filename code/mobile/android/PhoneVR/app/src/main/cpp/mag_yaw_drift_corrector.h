#ifndef PHONEVR_MAG_YAW_DRIFT_CORRECTOR_H
#define PHONEVR_MAG_YAW_DRIFT_CORRECTOR_H

// Slow background magnetometer yaw-drift correction for 6-axis (gyro + accel) head tracking.
//
// DESIGN:
// - The high-frequency 6-axis tracker (HeadOrientationFilter or CardboardHeadTracker) remains the
//   sole primary pose source, preserving low latency, high refresh smoothness, and prediction.
// - Android's Sensor.TYPE_ROTATION_VECTOR supplies an absolute world-frame yaw reference (magYaw),
//   and Sensor.TYPE_MAGNETIC_FIELD supplies magnetic field strength |B| and calibration accuracy.
// - A separate scalar yawDriftOffsetRad is converged very slowly (first-order LPF with tau ~ 10 s,
//   rate-clamped to ~1.2 deg/s) only when all anti-interference gates pass:
//     1. Magnetometer accuracy >= SENSOR_STATUS_ACCURACY_MEDIUM (2).
//     2. Magnetic field magnitude |B| is in Earth's normal range (25 uT .. 65 uT).
//     3. |B| has been steady over a short rolling window (low std-dev and peak-to-peak range).
//     4. Head pitch is outside the +/-75 deg gimbal singularity zone, and head angular speed is
//        below threshold (not whipping around).
// - On the first trusted sample (and after every Recenter), baseYawDelta = wrapAngle(magYaw -
//   raw6DofYaw) is latched with yawDriftOffsetRad = 0 so there is never a startup or recenter
//   snap, and recentering permanently re-anchors forward to the new direction.
// - The resulting yawDriftOffsetRad is applied as a world-space +Y rotation LEFT-MULTIPLIED onto
//   the 6-axis world_from_head quaternion: q_out = Ry(yawDriftOffsetRad) * q_6dof.
//
// Thread-safe: sensor callbacks and getPose() / recenter() may run on different threads.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <vector>

namespace phonevr {

    class MagYawDriftCorrector {
      public:
        struct Config {
            // First-order low-pass filter time constant (seconds). Larger = slower, smoother.
            double timeConstantSec = 10.0;
            // Maximum yaw correction speed (deg/s), preventing any visible jump.
            double maxRateDegPerSec = 1.2;

            // Magnetic field health gates (microtesla).
            double minFieldUt = 25.0;
            double maxFieldUt = 65.0;
            int fieldWindowSamples = 20;    // ~1.0 s at 20 Hz
            int minStableSamples = 10;      // ~0.5 s at 20 Hz
            double maxFieldStdUt = 2.0;     // max std-dev of |B| in window
            double maxFieldRangeUt = 5.0;   // max (max - min) of |B| in window
            int minAccuracy = 2;            // SensorManager.SENSOR_STATUS_ACCURACY_MEDIUM

            // Motion & gimbal singularity guards.
            double maxPitchDeg = 75.0;          // freeze correction above +/-75 deg pitch
            double maxAngularSpeedDps = 45.0;   // freeze correction during fast head turns

            // Timing guards.
            double maxSampleGapSec = 0.5;
            double maxFieldAgeSec = 1.0;
        };

        struct Status {
            bool enabled = true;
            bool anchored = false;
            bool fieldHealthy = false;
            int accuracy = 0;
            double fieldUt = 0.0;
            double fieldStdUt = 0.0;
            double yawOffsetDeg = 0.0;
            double lastResidualDeg = 0.0;
        };

        MagYawDriftCorrector() : MagYawDriftCorrector(Config()) {}
        explicit MagYawDriftCorrector(const Config &cfg)
            : cfg_(cfg), fieldBuf_(std::max(4, cfg.fieldWindowSamples), 0.0) {}

        static double wrapAngle(double angleRad) {
            constexpr double kPi = 3.14159265358979323846;
            constexpr double kTwoPi = 2.0 * kPi;
            angleRad = std::fmod(angleRad + kPi, kTwoPi);
            if (angleRad < 0.0) {
                angleRad += kTwoPi;
            }
            return angleRad - kPi;
        }

        void setEnabled(bool enabled) {
            std::lock_guard<std::mutex> lock(m_);
            if (enabled_ == enabled) {
                return;
            }
            enabled_ = enabled;
            if (!enabled_) {
                yawDriftOffsetRad_ = 0.0;
                baseAnchored_ = false;
                lastUpdateNs_ = 0;
                lastResidualRad_ = 0.0;
            }
        }

        bool isEnabled() const {
            std::lock_guard<std::mutex> lock(m_);
            return enabled_;
        }

        // Feed raw calibrated magnetic field (uT) and Android sensor accuracy (0..3).
        void
        onMagneticField(double bxUt, double byUt, double bzUt, int accuracy, int64_t timestampNs) {
            std::lock_guard<std::mutex> lock(m_);
            double mag = std::sqrt(bxUt * bxUt + byUt * byUt + bzUt * bzUt);
            magAccuracy_ = accuracy;
            lastFieldUt_ = mag;
            lastFieldNs_ = timestampNs;

            int cap = (int) fieldBuf_.size();
            fieldBuf_[fieldIdx_] = mag;
            fieldIdx_ = (fieldIdx_ + 1) % cap;
            if (fieldCount_ < cap) {
                fieldCount_++;
            }

            evaluateFieldHealthLocked();
        }

        // Feed world-space yaw & pitch extracted from Sensor.TYPE_ROTATION_VECTOR along with the
        // simultaneous 6-axis tracker's yaw, pitch, and angular speed.
        void onRotationVectorYaw(double magYawRad,
                                 double magPitchRad,
                                 double raw6DofYawRad,
                                 double raw6DofPitchRad,
                                 double angularSpeedRadPerSec,
                                 int64_t timestampNs) {
            std::lock_guard<std::mutex> lock(m_);
            if (!enabled_) {
                return;
            }

            if (!isFieldHealthyAtLocked(timestampNs)) {
                lastUpdateNs_ = 0;
                return;
            }

            constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
            const double maxPitchRad = cfg_.maxPitchDeg * kDegToRad;
            const double maxSpeedRad = cfg_.maxAngularSpeedDps * kDegToRad;

            if (std::fabs(magPitchRad) > maxPitchRad || std::fabs(raw6DofPitchRad) > maxPitchRad) {
                lastUpdateNs_ = 0;
                return;
            }
            if (angularSpeedRadPerSec > maxSpeedRad) {
                lastUpdateNs_ = 0;
                return;
            }

            if (!baseAnchored_) {
                baseYawDeltaRad_ = wrapAngle(magYawRad - raw6DofYawRad);
                yawDriftOffsetRad_ = 0.0;
                baseAnchored_ = true;
                lastUpdateNs_ = timestampNs;
                lastResidualRad_ = 0.0;
                return;
            }

            if (lastUpdateNs_ == 0) {
                lastUpdateNs_ = timestampNs;
                return;
            }

            double dt = (double) (timestampNs - lastUpdateNs_) * 1e-9;
            lastUpdateNs_ = timestampNs;
            if (dt <= 0.0 || dt > cfg_.maxSampleGapSec) {
                return;
            }

            double err =
                wrapAngle((magYawRad - baseYawDeltaRad_) - (raw6DofYawRad + yawDriftOffsetRad_));
            lastResidualRad_ = err;

            double alpha = 1.0 - std::exp(-dt / cfg_.timeConstantSec);
            double step = err * alpha;
            double maxStep = (cfg_.maxRateDegPerSec * kDegToRad) * dt;
            step = std::clamp(step, -maxStep, maxStep);

            yawDriftOffsetRad_ = wrapAngle(yawDriftOffsetRad_ + step);
        }

        // Call whenever the user recenters the view (or the 6-axis tracker resets its yaw frame).
        // Clears the drift offset and re-anchors baseYawDelta on the next trusted sample so the
        // recentered forward direction becomes the new permanent magnetometer reference.
        void onRecenter() {
            std::lock_guard<std::mutex> lock(m_);
            yawDriftOffsetRad_ = 0.0;
            baseAnchored_ = false;
            lastUpdateNs_ = 0;
            lastResidualRad_ = 0.0;
        }

        // Full reset (e.g., on pause / stream stop): also clears magnetic field history.
        void reset() {
            std::lock_guard<std::mutex> lock(m_);
            yawDriftOffsetRad_ = 0.0;
            baseAnchored_ = false;
            lastUpdateNs_ = 0;
            lastResidualRad_ = 0.0;
            fieldCount_ = 0;
            fieldIdx_ = 0;
            fieldHealthy_ = false;
            fieldStdUt_ = 0.0;
            lastFieldNs_ = 0;
        }

        double yawOffsetRad() const {
            std::lock_guard<std::mutex> lock(m_);
            return enabled_ ? yawDriftOffsetRad_ : 0.0;
        }

        Status status() const {
            std::lock_guard<std::mutex> lock(m_);
            constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
            Status s;
            s.enabled = enabled_;
            s.anchored = baseAnchored_;
            s.fieldHealthy = fieldHealthy_;
            s.accuracy = magAccuracy_;
            s.fieldUt = lastFieldUt_;
            s.fieldStdUt = fieldStdUt_;
            s.yawOffsetDeg = (enabled_ ? yawDriftOffsetRad_ : 0.0) * kRadToDeg;
            s.lastResidualDeg = lastResidualRad_ * kRadToDeg;
            return s;
        }

      private:
        void evaluateFieldHealthLocked() {
            if (magAccuracy_ < cfg_.minAccuracy || lastFieldUt_ < cfg_.minFieldUt ||
                lastFieldUt_ > cfg_.maxFieldUt || fieldCount_ < cfg_.minStableSamples) {
                fieldHealthy_ = false;
                return;
            }

            double sum = 0.0;
            double minV = fieldBuf_[0];
            double maxV = fieldBuf_[0];
            for (int i = 0; i < fieldCount_; i++) {
                double v = fieldBuf_[i];
                sum += v;
                if (v < minV)
                    minV = v;
                if (v > maxV)
                    maxV = v;
            }
            double mean = sum / (double) fieldCount_;
            double varSum = 0.0;
            for (int i = 0; i < fieldCount_; i++) {
                double d = fieldBuf_[i] - mean;
                varSum += d * d;
            }
            fieldStdUt_ = std::sqrt(varSum / (double) fieldCount_);

            bool rangeOk = (minV >= cfg_.minFieldUt && maxV <= cfg_.maxFieldUt);
            bool steadyOk =
                (fieldStdUt_ <= cfg_.maxFieldStdUt) && ((maxV - minV) <= cfg_.maxFieldRangeUt);
            fieldHealthy_ = rangeOk && steadyOk;
        }

        bool isFieldHealthyAtLocked(int64_t timestampNs) const {
            if (!fieldHealthy_ || lastFieldNs_ == 0) {
                return false;
            }
            double ageSec = (double) (timestampNs - lastFieldNs_) * 1e-9;
            return ageSec >= -0.1 && ageSec <= cfg_.maxFieldAgeSec;
        }

        Config cfg_;
        mutable std::mutex m_;

        bool enabled_ = true;
        bool baseAnchored_ = false;
        double baseYawDeltaRad_ = 0.0;
        double yawDriftOffsetRad_ = 0.0;
        int64_t lastUpdateNs_ = 0;
        double lastResidualRad_ = 0.0;

        int magAccuracy_ = 0;
        double lastFieldUt_ = 0.0;
        double fieldStdUt_ = 0.0;
        int64_t lastFieldNs_ = 0;
        bool fieldHealthy_ = false;
        std::vector<double> fieldBuf_;
        int fieldIdx_ = 0;
        int fieldCount_ = 0;
    };

}   // namespace phonevr

#endif   // PHONEVR_MAG_YAW_DRIFT_CORRECTOR_H
