// Streams the left and right passthrough cameras through the Camera2 NDK.
#pragma once

#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraManager.h>
#include <camera/NdkCaptureRequest.h>
#include <media/NdkImageReader.h>

#include <array>
#include <atomic>
#include <functional>
#include <string>

#include "core.h"

namespace rmscan {

class StereoCamera {
public:
    // Runs on a camera thread, one thread per side. The image is only valid during the call.
    using ImageCallback = std::function<void(int side, AImage* image)>;

    explicit StereoCamera(ImageCallback callback) : callback_(std::move(callback)) {}
    ~StereoCamera() { stop(); }

    // Returns an empty string on success, otherwise a short message for the headset.
    std::string start();
    void stop();
    // Freezes or releases automatic exposure and white balance, where the cameras
    // allow it. Does nothing if that is already the case. Released after start().
    void setExposureLocked(bool locked);
    bool running() const { return running_; }
    // True once a running camera was disconnected or reported an error.
    bool lost() const { return lost_; }
    const std::array<RawCalibration, 2>& calibration() const { return calibration_; }

private:
    struct Stream {
        StereoCamera* owner = nullptr;
        int side = 0;
        ACameraDevice* device = nullptr;
        AImageReader* reader = nullptr;
        ACaptureSessionOutputContainer* outputs = nullptr;
        ACaptureSessionOutput* output = nullptr;
        ACameraOutputTarget* target = nullptr;
        ACaptureRequest* request = nullptr;
        ACameraCaptureSession* session = nullptr;
        ACameraDevice_StateCallbacks deviceCallbacks{};
        ACameraCaptureSession_stateCallbacks sessionCallbacks{};
    };

    std::string findCameras();
    bool startStream(Stream& stream);
    void closeStreams();

    ImageCallback callback_;
    ACameraManager* manager_ = nullptr;
    std::array<RawCalibration, 2> calibration_;
    std::vector<std::pair<int, int>> sizes_;  // to try, in order
    std::array<Stream, 2> streams_;
    bool running_ = false, exposureLocked_ = false;
    std::atomic<bool> lost_{false};
};

}  // namespace rmscan
