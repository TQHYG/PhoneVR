#ifndef PHONEVR_TAG_YAW_ANCHOR_H
#define PHONEVR_TAG_YAW_ANCHOR_H

// Tag yaw anchor: removes the slow yaw drift of the 3DoF head filter by glancing at a printed
// AprilTag now and then.
//
// HOW IT WORKS
//   1. Stick one tag (default: tag36h11 id 0, 8 cm black square) upright on a wall or monitor in
//      front of the seat. Look at it when the app starts.
//   2. The first time it is seen (still head, several clean frames), its orientation in the filter's
//      world frame is stored as the REFERENCE.
//   3. Every ~30 s, if the camera is pointing roughly towards the tag and the head is still, the
//      camera is switched on for ~2 s, the tag orientation is measured again, and the difference
//      in yaw is how far the filter has drifted. Half of it is fed to the filter as a slow
//      correction (the filter applies at most 0.3 deg/s, so you never see it).
//   Only rotation is used, never the distance, so the tag size only has to be roughly right.
//
// Camera is OFF between bursts (battery / heat). Needs ARCore off and the CAMERA permission.
// Templated on the camera so the desktop test can plug in a synthetic one.
// Logcat tag: PhoneVR_TagAnchor.

#include <android/log.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <functional>
#include <thread>
#include <utility>
#include <vector>

#include "head_orientation_filter.h"
#include "marker_detector.h"
#include "tag_yaw_math.h"

namespace phonevr {

template <class Camera>
class TagYawAnchorT {
public:
    struct Config {
        int tagId = 0;
        double tagSizeM = 0.08;        // black square, edge to edge
        double burstPeriodSec = 30.0;  // after a successful burst
        double retrySec = 10.0;        // after a burst without a usable sighting
        double scanPeriodSec = 5.0;    // while no reference exists yet
        double burstSec = 2.5;         // camera on time per burst (after the settle frames)
        int settleFrames = 5;          // dropped: auto-exposure
        int minFrames = 3;             // accepted frames needed per burst
        int maxFrames = 6;
        double gain = 0.5;             // fraction of the measured drift corrected per burst
        double maxStillDps = 4.0;
        double maxMoveDuringFrameDeg = 0.7;
        double maxTiltDeg = 3.5;       // D must be a pure yaw rotation, else planar flip
        double maxReferenceUprightDeg = 15.0;
        double aimConeDeg = 35.0;      // camera must point this close to the reference view
        double bigDriftDeg = 20.0;     // beyond this: suspect the tag moved
        int bigDriftBursts = 3;        // ... and after this many in a row, re-reference
        double minMargin = 40.0;
        double minSizePx = 25.0;
        int maxOpenFailures = 6;
        int cameraWidth = 640, cameraHeight = 480;
        MarkerDetector::Config detector;
        double fallbackHFovDeg = 65.0;  // if the camera doesn't report its lens
    };

    TagYawAnchorT() : TagYawAnchorT(Config()) {}
    explicit TagYawAnchorT(const Config &cfg) : cfg_(cfg) {}
    ~TagYawAnchorT() { stop(); }

    // signFn: +1 / -1, which way the phone sits in the headset (HeadSensorSource::sign()).
    void start(HeadOrientationFilter *filter, std::function<int()> signFn) {
        if (running_.exchange(true)) return;
        filter_ = filter;
        signFn_ = std::move(signFn);
        thread_ = std::thread([this] { run(); });
    }

    void stop() {
        if (!running_.exchange(false)) return;
        if (thread_.joinable()) thread_.join();
    }

    Camera &camera() { return camera_; }

    // for tests / diagnostics
    bool hasReference() const { return hasRef_; }
    int correctionsApplied() const { return corrections_; }

private:
    using Clock = std::chrono::steady_clock;
    static constexpr const char *kTag = "PhoneVR_TagAnchor";
    __attribute__((format(printf, 1, 2))) static void logi(const char *fmt, ...) {
        va_list ap;
        va_start(ap, fmt);
        __android_log_vprint(ANDROID_LOG_INFO, kTag, fmt, ap);
        va_end(ap);
    }
    static double deg(double rad) { return rad * 180.0 / M_PI; }

    Config cfg_;
    Camera camera_;
    HeadOrientationFilter *filter_ = nullptr;
    std::function<int()> signFn_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    // reference (worker thread; hasRef_/corrections_ are read by tests)
    std::atomic<bool> hasRef_{false};
    std::atomic<int> corrections_{0};
    double refR_[9] = {};
    double refAxis_[3] = {};
    uint32_t refEpoch_ = 0;
    int bigDriftStreak_ = 0;

    struct Sighting {
        double Rwt[9];
        double tilt = 0;
    };

    bool sleepFor(double sec) {
        auto end = Clock::now() + std::chrono::duration<double>(sec);
        while (running_ && Clock::now() < end) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        return running_;
    }

    void run() {
        MarkerDetector detector(cfg_.detector);
        int openFailures = 0;
        double wait = 1.0;
        logi("started: tag id %d, %.0f mm, camera burst every %.0f s once referenced", cfg_.tagId,
             cfg_.tagSizeM * 1000.0, cfg_.burstPeriodSec);
        while (running_) {
            if (!sleepFor(wait)) break;
            wait = 0.5;  // gate re-check interval while not due / not aimed

            HeadOrientationFilter::RawState st = filter_->rawState();
            if (!st.valid || st.speedDps > cfg_.maxStillDps) continue;
            if (hasRef_ && st.epoch != refEpoch_) {
                logi("filter restarted (phone turned round or resumed): reference dropped");
                hasRef_ = false;
            }
            if (hasRef_) {
                // only spend the camera when we are looking roughly at the tag
                int sign = signFn_ ? signFn_() : 1;
                double Rhc[9], axis[3];
                tagyaw::headFromCamera(camera_.info().sensorOrientation, sign, Rhc);
                tagyaw::cameraAxisWorld(st.q, Rhc, axis);
                double dot = axis[0] * refAxis_[0] + axis[1] * refAxis_[1] + axis[2] * refAxis_[2];
                if (deg(std::acos(std::max(-1.0, std::min(1.0, dot)))) > cfg_.aimConeDeg) continue;
            }

            if (!camera_.open(cfg_.cameraWidth, cfg_.cameraHeight)) {
                if (++openFailures >= cfg_.maxOpenFailures) {
                    logi("camera would not open %d times in a row (permission? ARCore on?): giving up",
                         openFailures);
                    break;
                }
                logi("camera open failed (%d/%d)", openFailures, cfg_.maxOpenFailures);
                wait = cfg_.retrySec;
                continue;
            }
            openFailures = 0;
            bool ok = burst(detector);
            camera_.close();
            wait = ok ? (hasRef_ ? cfg_.burstPeriodSec : cfg_.scanPeriodSec)
                      : (hasRef_ ? cfg_.retrySec : cfg_.scanPeriodSec);
        }
        camera_.close();
        logi("stopped");
    }

    // One camera-on period. Returns true if a usable measurement came out of it.
    bool burst(MarkerDetector &detector) {
        const typename Camera::Info info = camera_.info();
        double fx = info.focalPx;
        if (fx <= 0) fx = 0.5 * info.width / std::tan(0.5 * cfg_.fallbackHFovDeg * M_PI / 180.0);
        double cx = info.width / 2.0, cy = info.height / 2.0;
        int sign = signFn_ ? signFn_() : 1;
        double Rhc[9];
        tagyaw::headFromCamera(info.sensorOrientation, sign, Rhc);

        std::vector<uint8_t> luma;
        std::vector<MarkerDetection> dets;
        std::vector<Sighting> good;
        int seen = 0, notStill = 0, rejectedTilt = 0, rejectedUpright = 0, frames = 0;
        double uprightMin = 1e9, uprightMax = -1, minSpeed = 1e9, camElevDeg = 0;
        auto deadline = Clock::now() + std::chrono::duration<double>(cfg_.burstSec + 2.0);
        auto measureStart = Clock::time_point::max();

        while (running_ && Clock::now() < deadline && (int) good.size() < cfg_.maxFrames) {
            int stride = 0;
            if (!camera_.waitFrame(300, luma, stride)) continue;
            if (++frames <= cfg_.settleFrames) {
                if (frames == cfg_.settleFrames) measureStart = Clock::now();
                continue;
            }
            if (Clock::now() > measureStart + std::chrono::duration<double>(cfg_.burstSec)) break;

            HeadOrientationFilter::RawState s0 = filter_->rawState();
            detector.detect(luma.data(), info.width, info.height, stride, dets);
            HeadOrientationFilter::RawState s1 = filter_->rawState();

            const MarkerDetection *m = nullptr;
            for (const auto &d : dets)
                if (d.id == cfg_.tagId && d.hamming == 0 && d.margin >= cfg_.minMargin &&
                    d.sizePx >= cfg_.minSizePx) { m = &d; break; }
            if (!m) continue;
            seen++;
            minSpeed = std::min(minSpeed, std::min(filter_->rawState().speedDps, 1e9));
            if (!s0.valid || !s1.valid || s0.epoch != s1.epoch || (hasRef_ && s0.epoch != refEpoch_) ||
                s0.speedDps > cfg_.maxStillDps || s1.speedDps > cfg_.maxStillDps ||
                tagyaw::angleBetweenDeg(s0.q, s1.q) > cfg_.maxMoveDuringFrameDeg) {
                notStill++;
                continue;
            }

            TagPose poses[2];
            estimateTagPoses(*m, cfg_.tagSizeM, fx, fx, cx, cy, poses);
            if (!poses[0].valid) continue;
            Sighting best;
            bool have = false;
            if (!hasRef_) {
                // reference: of the two candidate poses, the one that stands the tag upright
                double bestUp = 1e9;
                for (auto &p : poses) {
                    if (!p.valid) continue;
                    double Rwt[9];
                    tagyaw::tagInWorld(s0.q, Rhc, p.R, Rwt);
                    double up = tagyaw::tagUprightErrorDeg(Rwt);
                    if (up < bestUp) { bestUp = up; for (int i = 0; i < 9; i++) best.Rwt[i] = Rwt[i]; have = true; }
                }
                if (have) {
                    uprightMin = std::min(uprightMin, bestUp);
                    uprightMax = std::max(uprightMax, bestUp);
                    double ax[3];
                    tagyaw::cameraAxisWorld(s0.q, Rhc, ax);
                    camElevDeg = deg(std::asin(std::max(-1.0, std::min(1.0, ax[1]))));
                }
                if (have && bestUp > cfg_.maxReferenceUprightDeg) { rejectedUpright++; continue; }
                refEpochCandidate_ = s0.epoch;
                tagyaw::cameraAxisWorld(s0.q, Rhc, candAxis_);
            } else {
                // measurement: candidate poses whose difference from the reference is a pure yaw
                double bestTilt = 1e9;
                Sighting cand[2];
                int n = 0;
                for (auto &p : poses) {
                    if (!p.valid) continue;
                    Sighting c;
                    tagyaw::tagInWorld(s0.q, Rhc, p.R, c.Rwt);
                    tagyaw::yawDrift(c.Rwt, refR_, &c.tilt);
                    if (c.tilt <= cfg_.maxTiltDeg) cand[n++] = c;
                    bestTilt = std::min(bestTilt, c.tilt);
                }
                if (n == 0) { rejectedTilt++; continue; }
                if (n == 2) {  // both plausible: only trust if they agree on yaw
                    double a = tagyaw::yawDrift(cand[0].Rwt, refR_, nullptr);
                    double b = tagyaw::yawDrift(cand[1].Rwt, refR_, nullptr);
                    if (std::fabs(deg(a - b)) > 2.0) { rejectedTilt++; continue; }
                }
                best = cand[0];
                have = true;
                // the correction is queued, not applied: count what is still pending as already done
                pendingAtFrame_ = s0.pendingYawRad;
            }
            if (have) good.push_back(best);
        }

        if ((int) good.size() < cfg_.minFrames) {
            logi("burst: %d frames, tag %d in %d, %d not still, %d tilted, %d not upright -> only %d usable (need %d)",
                 frames, cfg_.tagId, seen, notStill, rejectedTilt, rejectedUpright, (int) good.size(), cfg_.minFrames);
            if (uprightMax >= 0)
                logi("  diag: tag 'down' axis is %.0f..%.0f deg from world down (need <= %.0f for a wall tag; a tag lying flat gives ~90), camera elevation %.0f deg, head speed now %.1f deg/s",
                     uprightMin, uprightMax, cfg_.maxReferenceUprightDeg, camElevDeg, minSpeed);
            return false;
        }

        if (!hasRef_) {
            // choose the median-yaw sighting as the reference, require the rest to agree
            std::vector<double> yaw;
            for (auto &g : good) yaw.push_back(tagyaw::yawDrift(g.Rwt, good[0].Rwt, nullptr));
            std::vector<double> sorted = yaw;
            std::sort(sorted.begin(), sorted.end());
            double med = sorted[sorted.size() / 2];
            if (deg(sorted.back() - sorted.front()) > 3.0) {
                logi("burst: tag seen but the %d sightings disagree by %.1f deg: not taking it as reference",
                     (int) good.size(), deg(sorted.back() - sorted.front()));
                return false;
            }
            size_t pick = 0;
            for (size_t i = 0; i < yaw.size(); i++)
                if (std::fabs(yaw[i] - med) < std::fabs(yaw[pick] - med)) pick = i;
            for (int i = 0; i < 9; i++) refR_[i] = good[pick].Rwt[i];
            refEpoch_ = refEpochCandidate_;
            for (int i = 0; i < 3; i++) refAxis_[i] = candAxis_[i];
            bigDriftStreak_ = 0;
            hasRef_ = true;
            logi("REFERENCE captured from %d sightings (tag id %d). Yaw anchoring is now on.",
                 (int) good.size(), cfg_.tagId);
            return true;
        }

        std::vector<double> d;
        for (auto &g : good) d.push_back(tagyaw::yawDrift(g.Rwt, refR_, nullptr));
        std::sort(d.begin(), d.end());
        double med = d[d.size() / 2];
        double spread = deg(d.back() - d.front());
        if (spread > 3.0) {
            logi("burst: %d sightings spread %.1f deg: ignoring", (int) good.size(), spread);
            return false;
        }
        double residual = med + pendingAtFrame_;  // drift that the queued correction won't remove
        if (std::fabs(deg(med)) > cfg_.bigDriftDeg) {
            if (++bigDriftStreak_ >= cfg_.bigDriftBursts) {
                logi("tag looks %.1f deg away from the reference %d times running: tag moved? taking a new reference",
                     deg(med), bigDriftStreak_);
                hasRef_ = false;
                bigDriftStreak_ = 0;
            } else {
                logi("burst: measured drift %.1f deg is large, waiting for confirmation (%d/%d)", deg(med),
                     bigDriftStreak_, cfg_.bigDriftBursts);
            }
            return true;
        }
        bigDriftStreak_ = 0;
        filter_->addYawCorrection(-cfg_.gain * residual);
        corrections_++;
        logi("burst: %d sightings, yaw drift %+.2f deg (pending %+.2f) -> correcting %+.2f deg (applied at <= %.1f deg/s)",
             (int) good.size(), deg(med), deg(pendingAtFrame_), deg(-cfg_.gain * residual),
             0.3);
        return true;
    }

    uint32_t refEpochCandidate_ = 0;
    double candAxis_[3] = {};
    double pendingAtFrame_ = 0;
};

}  // namespace phonevr

#endif  // PHONEVR_TAG_YAW_ANCHOR_H
