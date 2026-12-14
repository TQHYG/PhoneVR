#ifndef PHONEVR_CAMERA_LUMA_SOURCE_H
#define PHONEVR_CAMERA_LUMA_SOURCE_H

// Back camera as a source of grey (luma) frames, via the NDK camera API. Used by the tag yaw
// anchor. Same camera code as the marker spike (verified on the UMIDIGI A3S), plus what the pose
// maths needs: focal length in pixels and the sensor orientation. Needs the CAMERA permission and
// ARCore off. open()/close() can be called repeatedly (the anchor duty-cycles the camera).

#include <android/log.h>
#include <android/native_window.h>
#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraManager.h>
#include <camera/NdkCameraMetadata.h>
#include <camera/NdkCaptureRequest.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>
#include <time.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

namespace phonevr {

class CameraLumaSource {
public:
    struct Info {
        int width = 0, height = 0;
        double focalPx = 0;          // 0 = lens data not reported
        int sensorOrientation = 90;  // degrees, ACAMERA_SENSOR_ORIENTATION
        bool timestampRealtime = false;
    };

    ~CameraLumaSource() { close(); }

    bool open(int wantWidth = 640, int wantHeight = 480) {
        std::lock_guard<std::mutex> g(lifecycle_);
        if (opened_) return true;
        wantW_ = wantWidth;
        wantH_ = wantHeight;
        {
            std::lock_guard<std::mutex> lock(m_);
            frameReady_ = false;
            closing_ = false;
        }
        if (!openCamera()) {
            closeCamera();
            return false;
        }
        opened_ = true;
        return true;
    }

    void close() {
        std::lock_guard<std::mutex> g(lifecycle_);
        if (!opened_ && !mgr_) return;
        {
            std::lock_guard<std::mutex> lock(m_);
            closing_ = true;
        }
        cv_.notify_all();
        closeCamera();
        opened_ = false;
    }

    bool isOpen() const { return opened_; }
    const Info &info() const { return info_; }

    // Waits for a new frame. Returns false on timeout or while closing. luma is resized to
    // stride * height.
    bool waitFrame(int timeoutMs, std::vector<uint8_t> &luma, int &stride) {
        std::unique_lock<std::mutex> lock(m_);
        cv_.wait_for(lock, std::chrono::milliseconds(timeoutMs), [this] { return frameReady_ || closing_; });
        if (!frameReady_ || closing_) return false;
        luma.swap(frame_);
        stride = frameStride_;
        frameReady_ = false;
        return true;
    }

private:
    static constexpr const char *kTag = "PhoneVR_TagAnchor";
    __attribute__((format(printf, 1, 2))) static void logi(const char *fmt, ...) {
        va_list ap;
        va_start(ap, fmt);
        __android_log_vprint(ANDROID_LOG_INFO, kTag, fmt, ap);
        va_end(ap);
    }

    std::mutex lifecycle_;
    bool opened_ = false;
    int wantW_ = 640, wantH_ = 480;
    Info info_;

    ACameraManager *mgr_ = nullptr;
    ACameraDevice *device_ = nullptr;
    AImageReader *reader_ = nullptr;
    ANativeWindow *window_ = nullptr;
    ACaptureSessionOutputContainer *outputs_ = nullptr;
    ACaptureSessionOutput *output_ = nullptr;
    ACameraOutputTarget *target_ = nullptr;
    ACaptureRequest *request_ = nullptr;
    ACameraCaptureSession *session_ = nullptr;
    int &width_ = info_.width;
    int &height_ = info_.height;

    std::mutex m_;
    std::condition_variable cv_;
    std::vector<uint8_t> frame_;
    bool frameReady_ = false;
    bool closing_ = false;
    int frameStride_ = 0;
    bool logged_ = false;


    static void onDisconnected(void *, ACameraDevice *) { logi("camera disconnected"); }
    static void onError(void *, ACameraDevice *, int error) { logi("camera error %d", error); }
    static void onSessionClosed(void *, ACameraCaptureSession *) {}
    static void onSessionReady(void *, ACameraCaptureSession *) {}
    static void onSessionActive(void *, ACameraCaptureSession *) {}

    static void onImage(void *ctx, AImageReader *reader) {
        static_cast<CameraLumaSource *>(ctx)->handleImage(reader);
    }

    void handleImage(AImageReader *reader) {
        AImage *img = nullptr;
        if (AImageReader_acquireLatestImage(reader, &img) != AMEDIA_OK || img == nullptr) return;
        uint8_t *data = nullptr;
        int len = 0, rowStride = 0;
        if (AImage_getPlaneData(img, 0, &data, &len) == AMEDIA_OK &&
            AImage_getPlaneRowStride(img, 0, &rowStride) == AMEDIA_OK && data != nullptr) {
            std::lock_guard<std::mutex> lock(m_);
            frame_.resize((size_t) rowStride * height_);
            std::memcpy(frame_.data(), data, std::min((size_t) len, frame_.size()));
            frameStride_ = rowStride;
            frameReady_ = true;
            cv_.notify_one();
        }
        AImage_delete(img);
    }

    bool openCamera() {
        mgr_ = ACameraManager_create();
        ACameraIdList *ids = nullptr;
        if (ACameraManager_getCameraIdList(mgr_, &ids) != ACAMERA_OK || ids == nullptr) {
            logi("could not list cameras");
            return false;
        }
        std::string chosen;
        ACameraMetadata *meta = nullptr;
        for (int i = 0; i < ids->numCameras && chosen.empty(); i++) {
            ACameraMetadata *m = nullptr;
            if (ACameraManager_getCameraCharacteristics(mgr_, ids->cameraIds[i], &m) != ACAMERA_OK)
                continue;
            ACameraMetadata_const_entry e;
            if (ACameraMetadata_getConstEntry(m, ACAMERA_LENS_FACING, &e) == ACAMERA_OK &&
                e.data.u8[0] == ACAMERA_LENS_FACING_BACK) {
                chosen = ids->cameraIds[i];
                meta = m;
            } else {
                ACameraMetadata_free(m);
            }
        }
        ACameraManager_deleteCameraIdList(ids);
        if (chosen.empty() || meta == nullptr) {
            logi("no back camera found");
            return false;
        }
        describeCamera(chosen.c_str(), meta);
        ACameraMetadata_free(meta);

        ACameraDevice_StateCallbacks devCb = {this, onDisconnected, onError};
        camera_status_t st = ACameraManager_openCamera(mgr_, chosen.c_str(), &devCb, &device_);
        if (st != ACAMERA_OK) {
            logi("openCamera failed (%d). If this is a permission error, grant Camera to PhoneVR "
                 "in the phone's app settings.",
                 (int) st);
            return false;
        }

        if (AImageReader_new(width_, height_, AIMAGE_FORMAT_YUV_420_888, 3, &reader_) != AMEDIA_OK) {
            logi("AImageReader_new failed");
            return false;
        }
        AImageReader_ImageListener listener = {this, onImage};
        AImageReader_setImageListener(reader_, &listener);
        AImageReader_getWindow(reader_, &window_);

        ACaptureSessionOutputContainer_create(&outputs_);
        ACaptureSessionOutput_create(window_, &output_);
        ACaptureSessionOutputContainer_add(outputs_, output_);
        ACameraOutputTarget_create(window_, &target_);
        if (ACameraDevice_createCaptureRequest(device_, TEMPLATE_PREVIEW, &request_) != ACAMERA_OK) {
            logi("createCaptureRequest failed");
            return false;
        }
        ACaptureRequest_addTarget(request_, target_);

        ACameraCaptureSession_stateCallbacks sessCb = {this, onSessionClosed, onSessionReady,
                                                       onSessionActive};
        if (ACameraDevice_createCaptureSession(device_, outputs_, &sessCb, &session_) != ACAMERA_OK) {
            logi("createCaptureSession failed");
            return false;
        }
        if (ACameraCaptureSession_setRepeatingRequest(session_, nullptr, 1, &request_, nullptr) !=
            ACAMERA_OK) {
            logi("setRepeatingRequest failed");
            return false;
        }
        logi("camera %s running, YUV %dx%d", chosen.c_str(), width_, height_);
        return true;
    }

    void closeCamera() {
        if (session_) { ACameraCaptureSession_stopRepeating(session_); ACameraCaptureSession_close(session_); session_ = nullptr; }
        if (request_) { ACaptureRequest_free(request_); request_ = nullptr; }
        if (target_) { ACameraOutputTarget_free(target_); target_ = nullptr; }
        if (output_) { ACaptureSessionOutput_free(output_); output_ = nullptr; }
        if (outputs_) { ACaptureSessionOutputContainer_free(outputs_); outputs_ = nullptr; }
        if (device_) { ACameraDevice_close(device_); device_ = nullptr; }
        if (reader_) { AImageReader_delete(reader_); reader_ = nullptr; window_ = nullptr; }
        if (mgr_) { ACameraManager_delete(mgr_); mgr_ = nullptr; }
    }

    // Logs what the camera can do and picks the stream size.
    void describeCamera(const char *id, ACameraMetadata *meta) {
        ACameraMetadata_const_entry e;

        const char *levels[] = {"LIMITED", "FULL", "LEGACY", "LEVEL_3", "EXTERNAL"};
        int level = -1;
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_INFO_SUPPORTED_HARDWARE_LEVEL, &e) == ACAMERA_OK)
            level = e.data.u8[0];
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE, &e) == ACAMERA_OK)
            info_.timestampRealtime = e.data.u8[0] == 1;

        float focalMm = 0, sensorW = 0, sensorH = 0;
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_LENS_INFO_AVAILABLE_FOCAL_LENGTHS, &e) == ACAMERA_OK && e.count > 0)
            focalMm = e.data.f[0];
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_SENSOR_INFO_PHYSICAL_SIZE, &e) == ACAMERA_OK && e.count >= 2) {
            sensorW = e.data.f[0];
            sensorH = e.data.f[1];
        }
        int arrW = 0, arrH = 0;
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_SENSOR_INFO_ACTIVE_ARRAY_SIZE, &e) == ACAMERA_OK && e.count >= 4) {
            arrW = e.data.i32[2];
            arrH = e.data.i32[3];
        }

        if (ACameraMetadata_getConstEntry(meta, ACAMERA_SENSOR_ORIENTATION, &e) == ACAMERA_OK && e.count > 0)
            info_.sensorOrientation = ((e.data.i32[0] % 360) + 360) % 360;

        // YUV output sizes: pick the 4:3 one closest to the wanted size
        int bestW = 0, bestH = 0;
        long bestScore = -1;
        if (ACameraMetadata_getConstEntry(meta, ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &e) == ACAMERA_OK) {
            for (uint32_t i = 0; i + 3 < e.count; i += 4) {
                int fmt = e.data.i32[i], w = e.data.i32[i + 1], h = e.data.i32[i + 2], input = e.data.i32[i + 3];
                if (fmt != AIMAGE_FORMAT_YUV_420_888 || input != 0) continue;
                if (w * 3 != h * 4) continue;
                long score = std::labs((long) w * h - (long) wantW_ * wantH_);
                if (bestScore < 0 || score < bestScore) { bestScore = score; bestW = w; bestH = h; }
            }
        }
        if (bestW == 0) { bestW = wantW_; bestH = wantH_; logi("no 4:3 YUV size listed; trying %dx%d anyway", bestW, bestH); }
        width_ = bestW;
        height_ = bestH;

        info_.focalPx = (focalMm > 0 && sensorW > 0) ? (double) focalMm / sensorW * bestW : 0.0;
        if (logged_) return;
        logged_ = true;
        logi("camera id %s: hardware level %s, image timestamps %s", id,
             (level >= 0 && level < 5) ? levels[level] : "?",
             info_.timestampRealtime ? "REALTIME" : "UNKNOWN");
        if (focalMm > 0 && sensorW > 0) {
            float hfov = 2.f * std::atan(sensorW / (2.f * focalMm)) * 180.f / (float) M_PI;
            float vfov = 2.f * std::atan(sensorH / (2.f * focalMm)) * 180.f / (float) M_PI;
            logi("lens: focal %.2f mm, sensor %.2f x %.2f mm, active array %dx%d, full-frame FOV %.1f x %.1f deg",
                 focalMm, sensorW, sensorH, arrW, arrH, hfov, vfov);
            logi("approx. focal length at %dx%d: %.0f px (assumes the stream shows the whole sensor width)",
                 bestW, bestH, focalMm / sensorW * bestW);
        } else {
            logi("lens: focal length / sensor size not reported");
        }
    }

};

}  // namespace phonevr

#endif  // PHONEVR_CAMERA_LUMA_SOURCE_H
