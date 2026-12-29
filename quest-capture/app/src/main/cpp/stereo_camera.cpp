#include "stereo_camera.h"

#include <algorithm>

#include "log.h"

namespace rmscan {
namespace {

// Vendor tags from Meta's Passthrough Camera Access native overview.
constexpr uint32_t kTagCameraSource = 0x80004d00;    // 0: passthrough camera
constexpr uint32_t kTagCameraPosition = 0x80004d01;  // 0: left, 1: right

// Preferred image sizes. 1728x1728 needs Horizon OS v209, 1280x1280 needs v83.
constexpr std::pair<int, int> kPreferredSizes[] = {{1728, 1728}, {1280, 1280}, {1280, 960}};

// Meta does not document the type of its tags, so accept both integer types.
std::optional<int> readInt(const ACameraMetadata* metadata, uint32_t tag) {
    ACameraMetadata_const_entry e{};
    if (ACameraMetadata_getConstEntry(metadata, tag, &e) != ACAMERA_OK || e.count < 1) return std::nullopt;
    if (e.type == ACAMERA_TYPE_BYTE) return e.data.u8[0];
    if (e.type == ACAMERA_TYPE_INT32) return e.data.i32[0];
    return std::nullopt;
}

template <size_t N>
bool readFloats(const ACameraMetadata* metadata, uint32_t tag, std::array<double, N>& out) {
    ACameraMetadata_const_entry e{};
    if (ACameraMetadata_getConstEntry(metadata, tag, &e) != ACAMERA_OK ||
        e.type != ACAMERA_TYPE_FLOAT || e.count < N) return false;
    std::copy(e.data.f, e.data.f + N, out.begin());
    return true;
}

bool readCalibration(const ACameraMetadata* m, RawCalibration& out) {
    ACameraMetadata_const_entry active{};
    if (!readFloats(m, ACAMERA_LENS_POSE_TRANSLATION, out.poseTranslation) ||
        !readFloats(m, ACAMERA_LENS_POSE_ROTATION, out.poseRotation) ||
        !readFloats(m, ACAMERA_LENS_INTRINSIC_CALIBRATION, out.intrinsics) ||
        ACameraMetadata_getConstEntry(m, ACAMERA_SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE, &active) != ACAMERA_OK ||
        active.count < 4) return false;
    out.activeWidth = active.data.i32[2];   // the entry is x, y, width, height
    out.activeHeight = active.data.i32[3];
    std::array<double, 5> distortion{};
    if (readFloats(m, ACAMERA_LENS_DISTORTION, distortion)) out.distortion = distortion;
    out.timestampIsRealtime = readInt(m, ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE) ==
                              ACAMERA_SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME;
    out.exposureLockAvailable = readInt(m, ACAMERA_CONTROL_AE_LOCK_AVAILABLE) == 1;
    out.whiteBalanceLockAvailable = readInt(m, ACAMERA_CONTROL_AWB_LOCK_AVAILABLE) == 1;
    return out.activeWidth > 0 && out.activeHeight > 0 && out.intrinsics[0] > 0;
}

std::vector<std::pair<int, int>> yuvSizes(const ACameraMetadata* m) {
    std::vector<std::pair<int, int>> sizes;
    ACameraMetadata_const_entry e{};
    if (ACameraMetadata_getConstEntry(m, ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS, &e) != ACAMERA_OK) return sizes;
    for (uint32_t i = 0; i + 3 < e.count; i += 4) {  // format, width, height, is input
        const int32_t* c = e.data.i32 + i;
        if (c[0] == AIMAGE_FORMAT_YUV_420_888 && !c[3]) sizes.emplace_back(c[1], c[2]);
    }
    return sizes;
}

}  // namespace

std::string StereoCamera::findCameras() {
    sizes_.clear();
    ACameraIdList* ids = nullptr;
    if (ACameraManager_getCameraIdList(manager_, &ids) != ACAMERA_OK) return "CANNOT LIST CAMERAS";

    std::array<bool, 2> found{};
    std::array<std::vector<std::pair<int, int>>, 2> supported;
    bool calibrated = true;
    for (int i = 0; i < ids->numCameras; ++i) {
        ACameraMetadata* m = nullptr;
        const camera_status_t status = ACameraManager_getCameraCharacteristics(manager_, ids->cameraIds[i], &m);
        if (status != ACAMERA_OK) {
            LOGE("Characteristics of camera %s: error %d", ids->cameraIds[i], status);
            continue;
        }
        const auto source = readInt(m, kTagCameraSource), position = readInt(m, kTagCameraPosition);
        LOGI("Camera %s: source %d, position %d", ids->cameraIds[i], source.value_or(-1), position.value_or(-1));
        if (source == 0 && (position == kLeft || position == kRight)) {
            RawCalibration raw;
            raw.cameraId = ids->cameraIds[i];
            calibrated &= readCalibration(m, raw);
            supported[*position] = yuvSizes(m);
            for (auto [w, h] : supported[*position]) LOGI("  YUV %dx%d", w, h);
            calibration_[*position] = raw;
            found[*position] = true;
        }
        ACameraMetadata_free(m);
    }
    ACameraManager_deleteCameraIdList(ids);
    if (!found[kLeft] || !found[kRight]) return "PASSTHROUGH CAMERAS NOT FOUND";
    if (!calibrated) return "CAMERA CALIBRATION MISSING";

    for (const auto& size : kPreferredSizes) {
        const auto has = [&](int side) {
            return std::find(supported[side].begin(), supported[side].end(), size) != supported[side].end();
        };
        if (has(kLeft) && has(kRight)) sizes_.push_back(size);
    }
    return sizes_.empty() ? "NO KNOWN IMAGE SIZE" : "";
}

std::string StereoCamera::start() {
    stop();
    lost_ = false;
    manager_ = ACameraManager_create();
    std::string error = findCameras();
    if (error.empty()) {
        for (auto [width, height] : sizes_) {
            for (int side : {kLeft, kRight}) {
                calibration_[side].imageWidth = width;
                calibration_[side].imageHeight = height;
                streams_[side].owner = this;
                streams_[side].side = side;
            }
            if (startStream(streams_[kLeft]) && startStream(streams_[kRight])) {
                LOGI("Cameras started at %dx%d", width, height);
                running_ = true;
                return "";
            }
            closeStreams();
        }
        error = "CAMERAS DID NOT START";
    }
    stop();
    return error;
}

bool StereoCamera::startStream(Stream& s) {
    const RawCalibration& cal = calibration_[s.side];
    const auto ok = [&](int status, const char* step) {
        if (status != 0) LOGE("%s camera, %s: error %d", sideName(s.side), step, status);
        return status == 0;
    };

    s.deviceCallbacks.context = &s;
    s.deviceCallbacks.onDisconnected = [](void* context, ACameraDevice*) {
        auto* stream = static_cast<Stream*>(context);
        LOGE("%s camera disconnected", sideName(stream->side));
        stream->owner->lost_ = true;
    };
    s.deviceCallbacks.onError = [](void* context, ACameraDevice*, int error) {
        auto* stream = static_cast<Stream*>(context);
        LOGE("%s camera error %d", sideName(stream->side), error);
        stream->owner->lost_ = true;
    };
    s.sessionCallbacks.context = &s;
    s.sessionCallbacks.onActive = [](void*, ACameraCaptureSession*) {};
    s.sessionCallbacks.onReady = [](void*, ACameraCaptureSession*) {};
    s.sessionCallbacks.onClosed = [](void*, ACameraCaptureSession*) {};

    AImageReader_ImageListener listener{&s, [](void* context, AImageReader* reader) {
        auto* stream = static_cast<Stream*>(context);
        AImage* image = nullptr;
        if (AImageReader_acquireLatestImage(reader, &image) != AMEDIA_OK || !image) return;
        stream->owner->callback_(stream->side, image);
        AImage_delete(image);
    }};

    ANativeWindow* window = nullptr;  // owned by the reader
    return ok(AImageReader_new(cal.imageWidth, cal.imageHeight, AIMAGE_FORMAT_YUV_420_888, 4, &s.reader), "image reader") &&
           ok(AImageReader_setImageListener(s.reader, &listener), "image listener") &&
           ok(AImageReader_getWindow(s.reader, &window), "reader window") &&
           ok(ACameraManager_openCamera(manager_, cal.cameraId.c_str(), &s.deviceCallbacks, &s.device), "open") &&
           ok(ACaptureSessionOutputContainer_create(&s.outputs), "output container") &&
           ok(ACaptureSessionOutput_create(window, &s.output), "output") &&
           ok(ACaptureSessionOutputContainer_add(s.outputs, s.output), "add output") &&
           ok(ACameraDevice_createCaptureSession(s.device, s.outputs, &s.sessionCallbacks, &s.session), "session") &&
           ok(ACameraDevice_createCaptureRequest(s.device, TEMPLATE_PREVIEW, &s.request), "request") &&
           ok(ACameraOutputTarget_create(window, &s.target), "target") &&
           ok(ACaptureRequest_addTarget(s.request, s.target), "add target") &&
           ok(ACameraCaptureSession_setRepeatingRequest(s.session, nullptr, 1, &s.request, nullptr), "start");
}

void StereoCamera::setExposureLocked(bool locked) {
    if (!running_ || locked == exposureLocked_) return;
    exposureLocked_ = locked;
    const uint8_t value = locked ? 1 : 0;
    for (Stream& s : streams_) {
        const RawCalibration& cal = calibration_[s.side];
        if (cal.exposureLockAvailable) ACaptureRequest_setEntry_u8(s.request, ACAMERA_CONTROL_AE_LOCK, 1, &value);
        if (cal.whiteBalanceLockAvailable) ACaptureRequest_setEntry_u8(s.request, ACAMERA_CONTROL_AWB_LOCK, 1, &value);
        const camera_status_t status = ACameraCaptureSession_setRepeatingRequest(s.session, nullptr, 1, &s.request, nullptr);
        LOGI("%s camera: lock %d (exposure %s, white balance %s), status %d", sideName(s.side), value,
             cal.exposureLockAvailable ? "available" : "unavailable",
             cal.whiteBalanceLockAvailable ? "available" : "unavailable", status);
    }
}

void StereoCamera::closeStreams() {
    for (Stream& s : streams_) {
        if (s.session) {
            ACameraCaptureSession_stopRepeating(s.session);
            ACameraCaptureSession_close(s.session);
        }
        if (s.device) ACameraDevice_close(s.device);
        if (s.request) ACaptureRequest_free(s.request);
        if (s.target) ACameraOutputTarget_free(s.target);
        if (s.output) ACaptureSessionOutput_free(s.output);
        if (s.outputs) ACaptureSessionOutputContainer_free(s.outputs);
        if (s.reader) {
            AImageReader_setImageListener(s.reader, nullptr);
            AImageReader_delete(s.reader);
        }
        s = {};
    }
}

void StereoCamera::stop() {
    closeStreams();
    if (manager_) ACameraManager_delete(manager_);
    manager_ = nullptr;
    running_ = false;
    exposureLocked_ = false;
}

}  // namespace rmscan
