// RMScan capture: shows passthrough and saves a stereo photo with calibration
// and headset pose each time a trigger is pressed. Sends finished scans to the
// computer and shows the models that come back.

#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <android/bitmap.h>
#include <android/data_space.h>
#include <android/imagedecoder.h>
#include <android_native_app_glue.h>
#include <jni.h>
#include <sys/system_properties.h>
#include <time.h>

#define XR_USE_PLATFORM_ANDROID
#define XR_USE_GRAPHICS_API_OPENGL_ES
#define XR_USE_TIMESPEC
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <random>
#include <thread>

#include "core.h"
#include "log.h"
#include "model.h"
#include "model_renderer.h"
#include "status_text.h"
#include "stereo_camera.h"
#include "transfer.h"

using namespace rmscan;

namespace {

constexpr size_t kShotsPerSide = 3;  // per press; the closest pair in time is kept
constexpr int64_t kCaptureTimeoutNs = 1'500'000'000;
constexpr int64_t kMessageNs = 3'000'000'000;
constexpr int64_t kCameraRetryNs = 3'000'000'000;
constexpr int kJpegQuality = 95;
constexpr int kMinPhotos = 5;  // the computer cannot build a model from fewer
constexpr float kStickDeadZone = 0.25f;
constexpr int kSamples = 4;
constexpr const char* kPermissions[] = {"horizonos.permission.HEADSET_CAMERA", "android.permission.CAMERA"};

int64_t clockNs(clockid_t clock) {
    timespec t{};
    clock_gettime(clock, &t);
    return int64_t(t.tv_sec) * 1'000'000'000 + t.tv_nsec;
}
int64_t monotonicNs() { return clockNs(CLOCK_MONOTONIC); }

std::string systemProperty(const char* name) {
    char value[PROP_VALUE_MAX] = {};
    __system_property_get(name, value);
    return value;
}

std::string utcNow() {
    const time_t now = time(nullptr);
    tm utc{};
    gmtime_r(&now, &utc);
    char text[32];
    strftime(text, sizeof text, "%Y%m%dT%H%M%SZ", &utc);
    return text;
}

bool writeJpeg(const YuvImage& image, const std::filesystem::path& path) {
    const std::vector<uint8_t> rgba = toRgba(image);
    AndroidBitmapInfo info{};
    info.width = image.width;
    info.height = image.height;
    info.stride = image.width * 4;
    info.format = ANDROID_BITMAP_FORMAT_RGBA_8888;
    info.flags = ANDROID_BITMAP_FLAGS_ALPHA_OPAQUE;
    FILE* file = fopen(path.c_str(), "wb");
    if (!file) return false;
    const int result = AndroidBitmap_compress(
        &info, ADATASPACE_SRGB, rgba.data(), ANDROID_BITMAP_COMPRESS_FORMAT_JPEG, kJpegQuality, file,
        [](void* context, const void* data, size_t size) {
            return fwrite(data, 1, size, static_cast<FILE*>(context)) == size;
        });
    const bool closed = fclose(file) == 0;
    return result == ANDROID_BITMAP_RESULT_SUCCESS && closed;
}

std::optional<Rgba> decodeJpeg(const std::vector<uint8_t>& jpeg) {
    AImageDecoder* decoder = nullptr;
    if (AImageDecoder_createFromBuffer(jpeg.data(), jpeg.size(), &decoder) != ANDROID_IMAGE_DECODER_SUCCESS) return std::nullopt;
    const AImageDecoderHeaderInfo* header = AImageDecoder_getHeaderInfo(decoder);
    Rgba image;
    image.width = AImageDecoderHeaderInfo_getWidth(header);
    image.height = AImageDecoderHeaderInfo_getHeight(header);
    std::optional<Rgba> result;
    if (image.width <= 8192 && image.height <= 8192 &&
        AImageDecoder_setAndroidBitmapFormat(decoder, ANDROID_BITMAP_FORMAT_RGBA_8888) == ANDROID_IMAGE_DECODER_SUCCESS) {
        const size_t stride = size_t(image.width) * 4;
        image.pixels.resize(stride * image.height);
        if (AImageDecoder_decodeImage(decoder, image.pixels.data(), stride, image.pixels.size()) == ANDROID_IMAGE_DECODER_SUCCESS) {
            result = std::move(image);
        }
    }
    AImageDecoder_delete(decoder);
    return result;
}

Pose toPose(const XrPosef& p) {
    return {{p.position.x, p.position.y, p.position.z}, {p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w}};
}

class App {
public:
    explicit App(android_app* android)
        : android_(android), camera_([this](int side, AImage* image) { onImage(side, image); }) {}

    void run() {
        android_->activity->vm->AttachCurrentThread(&jni_, nullptr);
        if (initGraphics() && initXr() && startTransfer()) {
            requestPermissions();
            writer_ = std::thread([this] { writerLoop(); });
            while (!android_->destroyRequested && !exit_) {
                pollAndroid();
                pollXr();
                if (sessionRunning_) frame();
            }
        }
        shutdown();
        ANativeActivity_finish(android_->activity);
        while (!android_->destroyRequested) pollAndroid();
        android_->activity->vm->DetachCurrentThread();
    }

private:
    enum class State { Idle, Collecting, Saving };

    bool check(XrResult result, const char* what) {
        if (XR_SUCCEEDED(result)) return true;
        char name[XR_MAX_RESULT_STRING_SIZE] = "?";
        if (instance_) xrResultToString(instance_, result, name);
        LOGE("%s failed: %s (%d)", what, name, result);
        return false;
    }

    template <typename F>
    bool load(const char* name, F& function) {
        return check(xrGetInstanceProcAddr(instance_, name, reinterpret_cast<PFN_xrVoidFunction*>(&function)), name);
    }

    // ---- Setup -----------------------------------------------------------

    bool initGraphics() {
        display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
        eglInitialize(display_, nullptr, nullptr);
        const EGLint configAttributes[] = {EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT, EGL_SURFACE_TYPE, EGL_PBUFFER_BIT,
                                           EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_ALPHA_SIZE, 8, EGL_NONE};
        EGLint count = 0;
        if (!eglChooseConfig(display_, configAttributes, &config_, 1, &count) || count < 1) {
            LOGE("No suitable EGL config");
            return false;
        }
        const EGLint contextAttributes[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
        context_ = eglCreateContext(display_, config_, EGL_NO_CONTEXT, contextAttributes);
        const EGLint surfaceAttributes[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config_, surfaceAttributes);
        if (!eglMakeCurrent(display_, surface_, surface_, context_)) {
            LOGE("eglMakeCurrent failed: 0x%x", eglGetError());
            return false;
        }
        return true;
    }

    bool initXr() {
        PFN_xrInitializeLoaderKHR initializeLoader = nullptr;
        if (!load("xrInitializeLoaderKHR", initializeLoader)) return false;
        XrLoaderInitInfoAndroidKHR loaderInfo{XR_TYPE_LOADER_INIT_INFO_ANDROID_KHR};
        loaderInfo.applicationVM = android_->activity->vm;
        loaderInfo.applicationContext = android_->activity->clazz;
        if (!check(initializeLoader(reinterpret_cast<XrLoaderInitInfoBaseHeaderKHR*>(&loaderInfo)), "xrInitializeLoaderKHR")) return false;

        const char* extensions[] = {XR_KHR_ANDROID_CREATE_INSTANCE_EXTENSION_NAME, XR_KHR_OPENGL_ES_ENABLE_EXTENSION_NAME,
                                    XR_KHR_CONVERT_TIMESPEC_TIME_EXTENSION_NAME, XR_FB_PASSTHROUGH_EXTENSION_NAME};
        XrInstanceCreateInfoAndroidKHR androidInfo{XR_TYPE_INSTANCE_CREATE_INFO_ANDROID_KHR};
        androidInfo.applicationVM = android_->activity->vm;
        androidInfo.applicationActivity = android_->activity->clazz;
        XrInstanceCreateInfo instanceInfo{XR_TYPE_INSTANCE_CREATE_INFO, &androidInfo};
        std::strcpy(instanceInfo.applicationInfo.applicationName, "RMScan Capture");
        instanceInfo.applicationInfo.apiVersion = XR_API_VERSION_1_0;
        instanceInfo.enabledExtensionCount = std::size(extensions);
        instanceInfo.enabledExtensionNames = extensions;
        if (!check(xrCreateInstance(&instanceInfo, &instance_), "xrCreateInstance")) return false;

        XrSystemGetInfo systemInfo{XR_TYPE_SYSTEM_GET_INFO};
        systemInfo.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
        XrSystemId system = XR_NULL_SYSTEM_ID;
        if (!check(xrGetSystem(instance_, &systemInfo, &system), "xrGetSystem")) return false;

        // The spec requires this query before xrCreateSession.
        PFN_xrGetOpenGLESGraphicsRequirementsKHR getRequirements = nullptr;
        XrGraphicsRequirementsOpenGLESKHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_ES_KHR};
        if (!load("xrGetOpenGLESGraphicsRequirementsKHR", getRequirements) ||
            !check(getRequirements(instance_, system, &requirements), "xrGetOpenGLESGraphicsRequirementsKHR")) return false;

        XrGraphicsBindingOpenGLESAndroidKHR binding{XR_TYPE_GRAPHICS_BINDING_OPENGL_ES_ANDROID_KHR};
        binding.display = display_;
        binding.config = config_;
        binding.context = context_;
        XrSessionCreateInfo sessionInfo{XR_TYPE_SESSION_CREATE_INFO, &binding};
        sessionInfo.systemId = system;
        if (!check(xrCreateSession(instance_, &sessionInfo, &session_), "xrCreateSession")) return false;

        const auto createSpace = [&](XrReferenceSpaceType type, XrSpace& space) {
            XrReferenceSpaceCreateInfo info{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
            info.referenceSpaceType = type;
            info.poseInReferenceSpace.orientation.w = 1;
            return check(xrCreateReferenceSpace(session_, &info, &space), "xrCreateReferenceSpace");
        };
        return createSpace(XR_REFERENCE_SPACE_TYPE_LOCAL, worldSpace_) && createSpace(XR_REFERENCE_SPACE_TYPE_VIEW, headSpace_) &&
               load("xrConvertTimespecTimeToTimeKHR", convertTime_) && initPassthrough() && chooseFormat() && initStatusPanel() &&
               initEyes(system) && initActions();
    }

    bool initPassthrough() {
        PFN_xrCreatePassthroughFB createPassthrough = nullptr;
        PFN_xrCreatePassthroughLayerFB createLayer = nullptr;
        if (!load("xrCreatePassthroughFB", createPassthrough) || !load("xrCreatePassthroughLayerFB", createLayer)) return false;
        XrPassthroughCreateInfoFB info{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
        info.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        if (!check(createPassthrough(session_, &info, &passthrough_), "xrCreatePassthroughFB")) return false;
        XrPassthroughLayerCreateInfoFB layerInfo{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
        layerInfo.passthrough = passthrough_;
        layerInfo.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        layerInfo.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
        return check(createLayer(session_, &layerInfo, &passthroughLayer_), "xrCreatePassthroughLayerFB");
    }

    bool chooseFormat() {
        uint32_t count = 0;
        if (!check(xrEnumerateSwapchainFormats(session_, 0, &count, nullptr), "xrEnumerateSwapchainFormats")) return false;
        std::vector<int64_t> formats(count);
        xrEnumerateSwapchainFormats(session_, count, &count, formats.data());
        for (int64_t wanted : {int64_t(GL_SRGB8_ALPHA8), int64_t(GL_RGBA8)}) {
            if (!format_ && std::find(formats.begin(), formats.end(), wanted) != formats.end()) format_ = wanted;
        }
        if (!format_) LOGE("No RGBA8 swapchain format");
        return format_ != 0;
    }

    struct Swapchain {
        XrSwapchain handle = XR_NULL_HANDLE;
        std::vector<XrSwapchainImageOpenGLESKHR> images;
        int32_t width = 0, height = 0;
    };

    bool createSwapchain(int width, int height, Swapchain& out) {
        XrSwapchainCreateInfo info{XR_TYPE_SWAPCHAIN_CREATE_INFO};
        info.usageFlags = XR_SWAPCHAIN_USAGE_SAMPLED_BIT | XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
        info.format = format_;
        info.sampleCount = info.faceCount = info.arraySize = info.mipCount = 1;
        info.width = uint32_t(width);
        info.height = uint32_t(height);
        out.width = width;
        out.height = height;
        uint32_t count = 0;
        if (!check(xrCreateSwapchain(session_, &info, &out.handle), "xrCreateSwapchain") ||
            !check(xrEnumerateSwapchainImages(out.handle, 0, &count, nullptr), "xrEnumerateSwapchainImages")) return false;
        out.images.assign(count, {XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_ES_KHR});
        return check(xrEnumerateSwapchainImages(out.handle, count, &count,
                                                reinterpret_cast<XrSwapchainImageBaseHeader*>(out.images.data())),
                     "xrEnumerateSwapchainImages");
    }

    // The texture to draw to, or 0. Must be followed by xrReleaseSwapchainImage.
    GLuint acquireImage(const Swapchain& swapchain) {
        uint32_t index = 0;
        XrSwapchainImageWaitInfo wait{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
        wait.timeout = XR_INFINITE_DURATION;
        if (!check(xrAcquireSwapchainImage(swapchain.handle, nullptr, &index), "xrAcquireSwapchainImage") ||
            !check(xrWaitSwapchainImage(swapchain.handle, &wait), "xrWaitSwapchainImage")) return 0;
        return swapchain.images[index].image;
    }

    bool initStatusPanel() { return createSwapchain(kStatusWidth, kStatusHeight, statusSwapchain_); }

    bool initEyes(XrSystemId system) {
        std::array<XrViewConfigurationView, 2> views;
        views.fill({XR_TYPE_VIEW_CONFIGURATION_VIEW});
        uint32_t count = 0;
        if (!check(xrEnumerateViewConfigurationViews(instance_, system, XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO, views.size(), &count,
                                                     views.data()), "xrEnumerateViewConfigurationViews")) return false;
        for (size_t eye = 0; eye < views.size(); ++eye) {
            if (!createSwapchain(int(views[eye].recommendedImageRectWidth), int(views[eye].recommendedImageRectHeight), eyes_[eye])) return false;
        }

        const char* glExtensions = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
        if (glExtensions && std::strstr(glExtensions, "GL_EXT_multisampled_render_to_texture")) {
            attachMultisampled_ = reinterpret_cast<PFNGLFRAMEBUFFERTEXTURE2DMULTISAMPLEEXTPROC>(eglGetProcAddress("glFramebufferTexture2DMultisampleEXT"));
            storeMultisampled_ = reinterpret_cast<PFNGLRENDERBUFFERSTORAGEMULTISAMPLEEXTPROC>(eglGetProcAddress("glRenderbufferStorageMultisampleEXT"));
        }
        // Both eyes are drawn one after the other, so they can share the depth buffer.
        const int width = std::max(eyes_[0].width, eyes_[1].width), height = std::max(eyes_[0].height, eyes_[1].height);
        glGenFramebuffers(1, &framebuffer_);
        glGenRenderbuffers(1, &depth_);
        glBindRenderbuffer(GL_RENDERBUFFER, depth_);
        if (multisampled()) storeMultisampled_(GL_RENDERBUFFER, kSamples, GL_DEPTH_COMPONENT24, width, height);
        else glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, width, height);
        glBindRenderbuffer(GL_RENDERBUFFER, 0);
        if (renderer_.init(format_ == GL_SRGB8_ALPHA8)) return true;
        LOGE("The model shader does not work");
        return false;
    }

    bool multisampled() const { return attachMultisampled_ && storeMultisampled_; }

    XrPath path(const std::string& text) {
        XrPath p = XR_NULL_PATH;
        check(xrStringToPath(instance_, text.c_str(), &p), text.c_str());
        return p;
    }

    bool initActions() {
        XrActionSetCreateInfo setInfo{XR_TYPE_ACTION_SET_CREATE_INFO};
        std::strcpy(setInfo.actionSetName, "capture");
        std::strcpy(setInfo.localizedActionSetName, "Capture");
        if (!check(xrCreateActionSet(instance_, &setInfo, &actionSet_), "xrCreateActionSet")) return false;
        hands_ = {path("/user/hand/left"), path("/user/hand/right")};

        const auto createAction = [&](XrAction& action, XrActionType type, const char* name, const char* label) {
            XrActionCreateInfo info{XR_TYPE_ACTION_CREATE_INFO};
            info.actionType = type;
            std::strcpy(info.actionName, name);
            std::strcpy(info.localizedActionName, label);
            info.countSubactionPaths = hands_.size();
            info.subactionPaths = hands_.data();
            return check(xrCreateAction(actionSet_, &info, &action), name);
        };
        if (!createAction(photoAction_, XR_ACTION_TYPE_BOOLEAN_INPUT, "photo", "Take photo") ||
            !createAction(newScanAction_, XR_ACTION_TYPE_BOOLEAN_INPUT, "new_scan", "Start new scan, reset model") ||
            !createAction(sendAction_, XR_ACTION_TYPE_BOOLEAN_INPUT, "send", "Send scan, next model") ||
            !createAction(viewAction_, XR_ACTION_TYPE_BOOLEAN_INPUT, "view_models", "Show or hide models") ||
            !createAction(grabAction_, XR_ACTION_TYPE_BOOLEAN_INPUT, "grab", "Move model") ||
            !createAction(stickAction_, XR_ACTION_TYPE_VECTOR2F_INPUT, "turn_resize", "Turn and resize model") ||
            !createAction(handAction_, XR_ACTION_TYPE_POSE_INPUT, "hand", "Hand position") ||
            !createAction(hapticAction_, XR_ACTION_TYPE_VIBRATION_OUTPUT, "haptic", "Confirmation")) return false;

        const XrActionSuggestedBinding bindings[] = {
            {photoAction_, path("/user/hand/left/input/trigger/value")},
            {photoAction_, path("/user/hand/right/input/trigger/value")},
            {newScanAction_, path("/user/hand/left/input/y/click")},
            {newScanAction_, path("/user/hand/right/input/b/click")},
            {sendAction_, path("/user/hand/left/input/x/click")},
            {sendAction_, path("/user/hand/right/input/a/click")},
            {viewAction_, path("/user/hand/left/input/thumbstick/click")},
            {viewAction_, path("/user/hand/right/input/thumbstick/click")},
            {grabAction_, path("/user/hand/left/input/squeeze/value")},
            {grabAction_, path("/user/hand/right/input/squeeze/value")},
            {stickAction_, path("/user/hand/left/input/thumbstick")},
            {stickAction_, path("/user/hand/right/input/thumbstick")},
            {handAction_, path("/user/hand/left/input/grip/pose")},
            {handAction_, path("/user/hand/right/input/grip/pose")},
            {hapticAction_, path("/user/hand/left/output/haptic")},
            {hapticAction_, path("/user/hand/right/output/haptic")},
        };
        XrInteractionProfileSuggestedBinding suggested{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggested.interactionProfile = path("/interaction_profiles/oculus/touch_controller");
        suggested.countSuggestedBindings = std::size(bindings);
        suggested.suggestedBindings = bindings;
        if (!check(xrSuggestInteractionProfileBindings(instance_, &suggested), "xrSuggestInteractionProfileBindings")) return false;
        for (size_t i = 0; i < hands_.size(); ++i) {
            XrActionSpaceCreateInfo info{XR_TYPE_ACTION_SPACE_CREATE_INFO};
            info.action = handAction_;
            info.subactionPath = hands_[i];
            info.poseInActionSpace.orientation.w = 1;
            if (!check(xrCreateActionSpace(session_, &info, &handSpaces_[i]), "xrCreateActionSpace")) return false;
        }
        XrSessionActionSetsAttachInfo attach{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
        attach.countActionSets = 1;
        attach.actionSets = &actionSet_;
        return check(xrAttachSessionActionSets(session_, &attach), "xrAttachSessionActionSets");
    }

    // ---- Permissions -----------------------------------------------------

    bool hasPermission(const char* name) {
        jobject activity = android_->activity->clazz;
        jclass type = jni_->GetObjectClass(activity);
        jstring text = jni_->NewStringUTF(name);
        const jint result = jni_->CallIntMethod(activity, jni_->GetMethodID(type, "checkSelfPermission", "(Ljava/lang/String;)I"), text);
        jni_->DeleteLocalRef(text);
        jni_->DeleteLocalRef(type);
        return result == 0;  // PackageManager.PERMISSION_GRANTED
    }

    void requestPermissions() {
        if (hasPermission(kPermissions[0])) return;
        jobject activity = android_->activity->clazz;
        jclass type = jni_->GetObjectClass(activity);
        jclass stringType = jni_->FindClass("java/lang/String");
        jobjectArray names = jni_->NewObjectArray(std::size(kPermissions), stringType, nullptr);
        for (size_t i = 0; i < std::size(kPermissions); ++i) {
            jstring text = jni_->NewStringUTF(kPermissions[i]);
            jni_->SetObjectArrayElement(names, jsize(i), text);
            jni_->DeleteLocalRef(text);
        }
        jni_->CallVoidMethod(activity, jni_->GetMethodID(type, "requestPermissions", "([Ljava/lang/String;I)V"), names, 1);
        if (jni_->ExceptionCheck()) {
            jni_->ExceptionDescribe();
            jni_->ExceptionClear();
        }
        jni_->DeleteLocalRef(names);
        jni_->DeleteLocalRef(stringType);
        jni_->DeleteLocalRef(type);
    }

    // ---- Main loop -------------------------------------------------------

    void pollAndroid() {
        // Without a running session there is no frame loop to pace us.
        int timeoutMs = sessionRunning_ ? 0 : 50;
        android_poll_source* source = nullptr;
        while (ALooper_pollOnce(timeoutMs, nullptr, nullptr, reinterpret_cast<void**>(&source)) >= 0) {
            if (source) source->process(android_, source);
            if (android_->destroyRequested) return;
            timeoutMs = 0;
        }
    }

    void pollXr() {
        XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
        while (xrPollEvent(instance_, &event) == XR_SUCCESS) {
            if (event.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) {
                exit_ = true;
            } else if (event.type == XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) {
                const auto& change = reinterpret_cast<const XrEventDataReferenceSpaceChangePending&>(event);
                // Older poses no longer share an origin with new ones.
                if (change.referenceSpaceType == XR_REFERENCE_SPACE_TYPE_LOCAL) {
                    startNewScan("VIEW RESET, NEW SCAN");
                    placeModel_ = true;
                }
            } else if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
                onSessionState(reinterpret_cast<const XrEventDataSessionStateChanged&>(event).state);
            }
            event = {XR_TYPE_EVENT_DATA_BUFFER};
        }
    }

    void onSessionState(XrSessionState state) {
        LOGI("Session state %d", state);
        if (state == XR_SESSION_STATE_READY) {
            XrSessionBeginInfo info{XR_TYPE_SESSION_BEGIN_INFO};
            info.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
            sessionRunning_ = check(xrBeginSession(session_, &info), "xrBeginSession");
            nextCameraTryNs_ = 0;
        } else if (state == XR_SESSION_STATE_STOPPING) {
            // The headset was taken off or the app went to the background.
            sessionRunning_ = false;
            camera_.stop();
            // Tracking may restart with a different origin.
            startNewScan("NEW SCAN");
            placeModel_ = true;
            check(xrEndSession(session_), "xrEndSession");
        } else if (state == XR_SESSION_STATE_EXITING || state == XR_SESSION_STATE_LOSS_PENDING) {
            exit_ = true;
        }
    }

    void frame() {
        XrFrameState frameState{XR_TYPE_FRAME_STATE};
        if (!check(xrWaitFrame(session_, nullptr, &frameState), "xrWaitFrame") ||
            !check(xrBeginFrame(session_, nullptr), "xrBeginFrame")) return;

        updateCameras();
        updateInput();
        updateCapture();
        updateModels(frameState);
        // One brightness for a whole scan, so that the model's texture has no patches.
        camera_.setExposureLocked(photoCount_ > 0);
        updateStatusPanel();
        std::array<XrCompositionLayerProjectionView, 2> eyeViews{};
        const bool modelDrawn = viewing_ && frameState.shouldRender && drawModel(frameState.predictedDisplayTime, eyeViews);

        XrCompositionLayerPassthroughFB passthrough{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
        passthrough.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        passthrough.layerHandle = passthroughLayer_;

        // Below the line of sight, so that it does not cover the object.
        XrCompositionLayerQuad panel{XR_TYPE_COMPOSITION_LAYER_QUAD};
        panel.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        panel.space = headSpace_;
        panel.eyeVisibility = XR_EYE_VISIBILITY_BOTH;
        panel.subImage.swapchain = statusSwapchain_.handle;
        panel.subImage.imageRect = {{0, 0}, {kStatusWidth, kStatusHeight}};
        panel.pose = {{0, 0, 0, 1}, {0, -0.32f, -1.0f}};
        panel.size = {0.45f, 0.45f * kStatusHeight / kStatusWidth};

        XrCompositionLayerProjection model{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
        model.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
        model.space = worldSpace_;
        model.viewCount = eyeViews.size();
        model.views = eyeViews.data();

        std::vector<const XrCompositionLayerBaseHeader*> layers;
        if (frameState.shouldRender) {
            layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&passthrough));
            if (modelDrawn) layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&model));
            if (panelReady_) layers.push_back(reinterpret_cast<XrCompositionLayerBaseHeader*>(&panel));
        }
        XrFrameEndInfo end{XR_TYPE_FRAME_END_INFO};
        end.displayTime = frameState.predictedDisplayTime;
        end.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
        end.layerCount = uint32_t(layers.size());
        end.layers = layers.data();
        check(xrEndFrame(session_, &end), "xrEndFrame");
    }

    void updateCameras() {
        if (camera_.running() && camera_.lost()) camera_.stop();
        const int64_t now = monotonicNs();
        if (camera_.running() || now < nextCameraTryNs_) return;
        if (!hasPermission(kPermissions[0])) {
            cameraError_ = "ALLOW HEADSET CAMERA";
            nextCameraTryNs_ = now + 500'000'000;
            return;
        }
        // A photo still being saved uses the calibration that start() rewrites.
        {
            std::lock_guard lock(mutex_);
            if (state_ != State::Idle) return;
        }
        cameraError_ = camera_.start();
        nextCameraTryNs_ = monotonicNs() + kCameraRetryNs;
        // The image size may differ from the current scan's.
        if (cameraError_.empty()) startNewScan("");
    }

    bool pressed(XrAction action, XrPath hand) {
        XrActionStateGetInfo info{XR_TYPE_ACTION_STATE_GET_INFO};
        info.action = action;
        info.subactionPath = hand;
        XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
        return XR_SUCCEEDED(xrGetActionStateBoolean(session_, &info, &state)) && state.isActive &&
               state.changedSinceLastSync && state.currentState;
    }

    void vibrate(XrPath hand, int64_t durationNs) {
        XrHapticActionInfo info{XR_TYPE_HAPTIC_ACTION_INFO};
        info.action = hapticAction_;
        info.subactionPath = hand;
        XrHapticVibration vibration{XR_TYPE_HAPTIC_VIBRATION};
        vibration.duration = durationNs;
        vibration.frequency = XR_FREQUENCY_UNSPECIFIED;
        vibration.amplitude = 0.6f;
        xrApplyHapticFeedback(session_, &info, reinterpret_cast<XrHapticBaseHeader*>(&vibration));
    }

    void updateInput() {
        const XrActiveActionSet active{actionSet_, XR_NULL_PATH};
        XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
        sync.countActiveActionSets = 1;
        sync.activeActionSets = &active;
        if (xrSyncActions(session_, &sync) != XR_SUCCESS) return;  // XR_SESSION_NOT_FOCUSED while a dialog is open
        for (XrPath hand : hands_) {
            if (pressed(viewAction_, hand)) {
                vibrate(hand, 40'000'000);
                if (viewing_) stopViewing();
                else showModel(0);
            } else if (viewing_) {
                if (pressed(sendAction_, hand)) showModel(modelIndex_ + 1);
                if (pressed(newScanAction_, hand)) placeModel_ = true;
            } else {
                if (pressed(photoAction_, hand)) beginCapture(hand);
                if (pressed(sendAction_, hand)) sendScan(hand);
                if (pressed(newScanAction_, hand)) {
                    startNewScan("NEW SCAN");
                    vibrate(hand, 40'000'000);
                }
            }
        }
    }

    void showMessage(const std::string& text) {
        message_ = text;
        messageUntilNs_ = monotonicNs() + kMessageNs;
    }

    void updateStatusPanel() {
        std::string line1 = "TRIGGER: TAKE PHOTO";
        if (!camera_.running()) {
            line1 = cameraError_.empty() ? "STARTING CAMERAS" : cameraError_;
        } else if (std::lock_guard lock(mutex_); state_ == State::Collecting) {
            line1 = "HOLD STILL";
        } else if (state_ == State::Saving) {
            line1 = "SAVING";
        } else if (monotonicNs() < messageUntilNs_ && !message_.empty()) {
            line1 = message_;
        }
        std::string line2 = "PHOTOS: " + std::to_string(photoCount_) + "   B: NEW SCAN";
        std::string line3 = transfer_->status();
        if (viewing_) {
            const int percent = int(std::lround(placement_.scale() * 100));
            line1 = "MODEL " + std::to_string(modelIndex_ + 1) + "/" + std::to_string(modelCount_) + "  " +
                    (percent == 100 ? "REAL SIZE" : "SIZE " + std::to_string(percent) + "%");
            line2 = "GRIP: MOVE  STICK: TURN/SIZE";
            if (line3.empty()) line3 = "A: NEXT  B: RESET";
        } else if (line3.empty()) {
            line3 = "A: SEND  STICK: VIEW MODELS";
        }
        const std::string text = line1 + "\n" + line2 + "\n" + line3;
        if (text == shownStatus_) return;

        const GLuint image = acquireImage(statusSwapchain_);
        if (!image) return;
        const std::vector<uint8_t> pixels = drawStatus(line1, line2, line3);
        glBindTexture(GL_TEXTURE_2D, image);
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, kStatusWidth, kStatusHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        glBindTexture(GL_TEXTURE_2D, 0);
        if (!check(xrReleaseSwapchainImage(statusSwapchain_.handle, nullptr), "xrReleaseSwapchainImage")) return;
        shownStatus_ = text;
        panelReady_ = true;
    }

    // ---- Computer and models ---------------------------------------------

    bool startTransfer() {
        if (!android_->activity->externalDataPath) {
            LOGE("The headset storage is not available");
            return false;
        }
        // The key stays in the app's private folder. The code is only for the person to compare.
        const std::string key = loadOrCreateKey(std::filesystem::path(android_->activity->internalDataPath) / "headset-key");
        char code[5];
        std::snprintf(code, sizeof code, "%04u", std::random_device{}() % 10000);
        transfer_.emplace(android_->activity->externalDataPath, key, code);
        return true;
    }

    void sendScan(XrPath hand) {
        {
            std::lock_guard lock(mutex_);
            if (state_ != State::Idle) return;  // a photo is still being saved
        }
        const std::string scan = transfer_->newestUnsent();
        const char* problem = scan.empty() ? "NO NEW SCAN TO SEND"
                              : transfer_->photoCount(scan) < kMinPhotos ? "TAKE MORE PHOTOS FIRST"
                              : !transfer_->send(scan) ? "SENDING FAILED" : nullptr;
        // Later photos go to a new scan, because this one is being sent.
        if (!problem) startNewScan("SCAN GOES TO COMPUTER");
        else showMessage(problem);
        vibrate(hand, problem ? 500'000'000 : 80'000'000);
    }

    void showModel(size_t index) {
        const std::vector<std::string> models = transfer_->models();
        if (models.empty()) {
            showMessage("NO MODELS YET");
            return;
        }
        index %= models.size();
        const std::optional<Model> model = loadModel(transfer_->modelPath(models[index]));
        if (!model || !renderer_.upload(*model, decodeJpeg)) {
            LOGE("Cannot show model %s", models[index].c_str());
            stopViewing();
            showMessage("CANNOT SHOW THIS MODEL");
            return;
        }
        {
            // Drops a photo that was about to be taken.
            std::lock_guard lock(mutex_);
            if (state_ == State::Collecting) state_ = State::Idle;
        }
        modelIndex_ = index;
        modelCount_ = models.size();
        viewing_ = placeModel_ = true;
        grabbingHand_ = -1;
    }

    void stopViewing() {
        viewing_ = false;
        renderer_.clear();
    }

    std::optional<Pose> locate(XrSpace space, XrTime time) {
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        constexpr XrSpaceLocationFlags kValid = XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT;
        if (XR_FAILED(xrLocateSpace(space, worldSpace_, time, &location)) || (location.locationFlags & kValid) != kValid) return std::nullopt;
        return toPose(location.pose);
    }

    void updateModels(const XrFrameState& frameState) {
        if (transfer_->takeArrived()) {
            for (XrPath hand : hands_) vibrate(hand, 200'000'000);
            showMessage("MODEL READY, CLICK STICK");
        }
        if (!viewing_) return;
        const XrTime time = frameState.predictedDisplayTime;
        if (placeModel_) {
            if (const auto head = locate(headSpace_, time)) {
                placement_.reset(*head);
                placeModel_ = false;
                grabbingHand_ = -1;
            }
        }

        const double seconds = double(frameState.predictedDisplayPeriod) * 1e-9;
        for (int i = 0; i < int(hands_.size()); ++i) {
            XrActionStateGetInfo info{XR_TYPE_ACTION_STATE_GET_INFO};
            info.subactionPath = hands_[size_t(i)];
            info.action = grabAction_;
            XrActionStateBoolean grip{XR_TYPE_ACTION_STATE_BOOLEAN};
            const bool held = XR_SUCCEEDED(xrGetActionStateBoolean(session_, &info, &grip)) && grip.isActive && grip.currentState;
            const auto hand = held ? locate(handSpaces_[size_t(i)], time) : std::nullopt;
            if (hand && grabbingHand_ < 0) {
                placement_.grab(*hand);
                grabbingHand_ = i;
            } else if (hand && grabbingHand_ == i) {
                placement_.carry(*hand);
            } else if (!held && grabbingHand_ == i) {
                grabbingHand_ = -1;
            }

            info.action = stickAction_;
            XrActionStateVector2f stick{XR_TYPE_ACTION_STATE_VECTOR2F};
            // Turning would fight with the hand that holds the model.
            if (grabbingHand_ >= 0 || XR_FAILED(xrGetActionStateVector2f(session_, &info, &stick)) || !stick.isActive) continue;
            const auto [x, y] = stick.currentState;
            // Only the stronger direction, so that turning does not also resize.
            if (std::abs(x) > kStickDeadZone && std::abs(x) >= std::abs(y)) placement_.turn(x, seconds);
            else if (std::abs(y) > kStickDeadZone) placement_.resize(y, seconds);
        }
    }

    bool drawModel(XrTime time, std::array<XrCompositionLayerProjectionView, 2>& layerViews) {
        XrViewLocateInfo info{XR_TYPE_VIEW_LOCATE_INFO};
        info.viewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
        info.displayTime = time;
        info.space = worldSpace_;
        XrViewState state{XR_TYPE_VIEW_STATE};
        std::array<XrView, 2> views;
        views.fill({XR_TYPE_VIEW});
        uint32_t count = 0;
        constexpr XrViewStateFlags kValid = XR_VIEW_STATE_POSITION_VALID_BIT | XR_VIEW_STATE_ORIENTATION_VALID_BIT;
        if (placeModel_ || !check(xrLocateViews(session_, &info, &state, views.size(), &count, views.data()), "xrLocateViews") ||
            (state.viewStateFlags & kValid) != kValid) return false;

        const Matrix worldFromModel = placement_.matrix();
        for (size_t eye = 0; eye < views.size(); ++eye) {
            const Swapchain& swapchain = eyes_[eye];
            const GLuint image = acquireImage(swapchain);
            if (!image) return false;
            glBindFramebuffer(GL_FRAMEBUFFER, framebuffer_);
            if (multisampled()) attachMultisampled_(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, image, 0, kSamples);
            else glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, image, 0);
            glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);

            const XrFovf& fov = views[eye].fov;
            const Matrix projection = projectionMatrix(std::tan(fov.angleLeft), std::tan(fov.angleRight), std::tan(fov.angleUp),
                                                       std::tan(fov.angleDown), 0.05, 50);
            renderer_.draw(swapchain.width, swapchain.height,
                           multiply(multiply(projection, viewMatrix(toPose(views[eye].pose))), worldFromModel));
            const GLenum unused = GL_DEPTH_ATTACHMENT;
            glInvalidateFramebuffer(GL_FRAMEBUFFER, 1, &unused);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            if (!check(xrReleaseSwapchainImage(swapchain.handle, nullptr), "xrReleaseSwapchainImage")) return false;

            XrCompositionLayerProjectionView& view = layerViews[eye];
            view = {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
            view.pose = views[eye].pose;
            view.fov = fov;
            view.subImage.swapchain = swapchain.handle;
            view.subImage.imageRect = {{0, 0}, {swapchain.width, swapchain.height}};
        }
        return true;
    }

    // ---- Capture ---------------------------------------------------------
    // Main thread: beginCapture and updateCapture. Camera threads: onImage.
    // Writer thread: writerLoop. mutex_ guards the members marked below.

    void startNewScan(const std::string& message) {
        std::lock_guard lock(mutex_);
        ++scan_;  // the writer opens a new folder at the next photo
        photoCount_ = 0;
        if (state_ == State::Collecting) state_ = State::Idle;
        showMessage(message);
    }

    void beginCapture(XrPath hand) {
        std::lock_guard lock(mutex_);
        if (!camera_.running() || state_ != State::Idle) return;
        for (auto& shots : shots_) shots.clear();
        captureError_.clear();
        captureHand_ = hand;
        pressNs_ = monotonicNs();
        ++capture_;
        state_ = State::Collecting;
    }

    void updateCapture() {
        std::lock_guard lock(mutex_);
        if (state_ == State::Collecting) {
            if (captureError_.empty() && monotonicNs() - pressNs_ > kCaptureTimeoutNs) captureError_ = "NO IMAGE, TRY AGAIN";
            if (!captureError_.empty()) {
                state_ = State::Idle;
                showMessage(captureError_);
                vibrate(captureHand_, 500'000'000);
            }
        }
        if (saveResult_) {
            const auto [scan, count] = *saveResult_;
            saveResult_.reset();
            if (count > 0) {
                if (scan == scan_) photoCount_ = count;
                showMessage("SAVED");
                vibrate(captureHand_, 80'000'000);
            } else {
                showMessage("SAVING FAILED");
                vibrate(captureHand_, 500'000'000);
            }
        }
    }

    // Headset pose at a past time, or nothing if tracking was not good then.
    std::optional<Pose> locateHead(XrTime time) {
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        if (XR_FAILED(xrLocateSpace(headSpace_, worldSpace_, time, &location))) return std::nullopt;
        constexpr XrSpaceLocationFlags kTracked =
            XR_SPACE_LOCATION_POSITION_VALID_BIT | XR_SPACE_LOCATION_ORIENTATION_VALID_BIT |
            XR_SPACE_LOCATION_POSITION_TRACKED_BIT | XR_SPACE_LOCATION_ORIENTATION_TRACKED_BIT;
        if ((location.locationFlags & kTracked) != kTracked) return std::nullopt;
        return toPose(location.pose);
    }

    void onImage(int side, AImage* image) {
        int64_t capture, pressNs;
        {
            std::lock_guard lock(mutex_);
            if (state_ != State::Collecting || shots_[side].size() >= kShotsPerSide) return;
            capture = capture_;
            pressNs = pressNs_;
        }

        Shot shot;
        std::string error;
        AImage_getTimestamp(image, &shot.sensorTimestampNs);
        const auto monotonic = toMonotonic(shot.sensorTimestampNs, camera_.calibration()[side].timestampIsRealtime,
                                           monotonicNs(), clockNs(CLOCK_BOOTTIME));
        if (!monotonic) {
            LOGE("Image timestamp %lld fits no clock", static_cast<long long>(shot.sensorTimestampNs));
            error = "BAD IMAGE TIMESTAMP";
        } else {
            if (*monotonic < pressNs) return;  // exposed before the press
            shot.monotonicNs = *monotonic;
            const timespec time{time_t(*monotonic / 1'000'000'000), long(*monotonic % 1'000'000'000)};
            XrTime xrTime = 0;
            std::optional<Pose> head;
            if (XR_SUCCEEDED(convertTime_(instance_, &time, &xrTime))) head = locateHead(xrTime);
            shot.xrTimeNs = xrTime;
            if (head) shot.worldFromHead = *head;
            if (!head) error = "TRACKING LOST, TRY AGAIN";
            else if (!copyImage(image, shot.image)) error = "CANNOT READ IMAGE";
        }

        std::lock_guard lock(mutex_);
        if (state_ != State::Collecting || capture != capture_) return;
        if (!error.empty()) {
            captureError_ = error;
            return;
        }
        shots_[side].push_back(std::move(shot));
        if (shots_[kLeft].size() < kShotsPerSide || shots_[kRight].size() < kShotsPerSide) return;
        savingScan_ = scan_;
        state_ = State::Saving;
        wakeWriter_.notify_one();
    }

    static bool copyImage(AImage* image, YuvImage& out) {
        if (AImage_getWidth(image, &out.width) != AMEDIA_OK || AImage_getHeight(image, &out.height) != AMEDIA_OK) return false;
        std::vector<uint8_t>* planes[] = {&out.y, &out.u, &out.v};
        for (int i = 0; i < 3; ++i) {
            uint8_t* data = nullptr;
            int length = 0, rowStride = 0, pixelStride = 0;
            if (AImage_getPlaneData(image, i, &data, &length) != AMEDIA_OK ||
                AImage_getPlaneRowStride(image, i, &rowStride) != AMEDIA_OK ||
                AImage_getPlanePixelStride(image, i, &pixelStride) != AMEDIA_OK) return false;
            const int width = i ? (out.width + 1) / 2 : out.width, height = i ? (out.height + 1) / 2 : out.height;
            if (int64_t(height - 1) * rowStride + int64_t(width - 1) * pixelStride >= length) return false;
            copyPlane(data, rowStride, pixelStride, width, height, *planes[i]);
        }
        return true;
    }

    void writerLoop() {
        SessionWriter writer;
        int64_t openScan = -1;
        std::unique_lock lock(mutex_);
        while (true) {
            wakeWriter_.wait(lock, [this] { return stopWriter_ || state_ == State::Saving; });
            if (state_ != State::Saving) return;
            const auto [left, right] = closestPair(shots_[kLeft], shots_[kRight]);
            const std::array<Shot, 2> pair{std::move(shots_[kLeft][left]), std::move(shots_[kRight][right])};
            const int64_t scan = savingScan_;
            lock.unlock();

            bool ok = true;
            if (scan != openScan) {
                SessionInfo info;
                info.createdUtc = utcNow();
                info.appVersion = RMSCAN_VERSION;
                info.deviceModel = systemProperty("ro.product.model");
                info.osBuild = systemProperty("ro.build.display.id");
                info.cameras = camera_.calibration();
                const char* storage = android_->activity->externalDataPath;
                ok = storage && writer.open(std::filesystem::path(storage) / "captures", info);
                if (ok) openScan = scan;
            }
            ok = ok && writer.save(pair, writeJpeg);
            if (ok) LOGI("Saved photo %d in %s", writer.frameCount(), writer.directory().c_str());
            else LOGE("Could not save photo in %s", writer.directory().c_str());

            lock.lock();
            saveResult_ = {scan, ok ? writer.frameCount() : 0};
            state_ = State::Idle;
        }
    }

    void shutdown() {
        camera_.stop();  // no more onImage calls after this
        transfer_.reset();  // an unfinished transfer continues at the next start
        if (writer_.joinable()) {
            {
                std::lock_guard lock(mutex_);
                stopWriter_ = true;
            }
            wakeWriter_.notify_one();
            writer_.join();  // finishes a photo that is being saved
        }
        if (instance_) xrDestroyInstance(instance_);  // destroys everything created from it
        if (display_ != EGL_NO_DISPLAY) {
            eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
            if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
            eglTerminate(display_);
        }
    }

    android_app* android_;
    JNIEnv* jni_ = nullptr;
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLConfig config_ = nullptr;
    EGLContext context_ = EGL_NO_CONTEXT;
    EGLSurface surface_ = EGL_NO_SURFACE;

    XrInstance instance_ = XR_NULL_HANDLE;
    XrSession session_ = XR_NULL_HANDLE;
    XrSpace worldSpace_ = XR_NULL_HANDLE, headSpace_ = XR_NULL_HANDLE;
    XrPassthroughFB passthrough_ = XR_NULL_HANDLE;
    XrPassthroughLayerFB passthroughLayer_ = XR_NULL_HANDLE;
    XrActionSet actionSet_ = XR_NULL_HANDLE;
    XrAction photoAction_ = XR_NULL_HANDLE, newScanAction_ = XR_NULL_HANDLE, hapticAction_ = XR_NULL_HANDLE;
    XrAction sendAction_ = XR_NULL_HANDLE, viewAction_ = XR_NULL_HANDLE, grabAction_ = XR_NULL_HANDLE;
    XrAction stickAction_ = XR_NULL_HANDLE, handAction_ = XR_NULL_HANDLE;
    std::array<XrPath, 2> hands_{};
    std::array<XrSpace, 2> handSpaces_{};
    PFN_xrConvertTimespecTimeToTimeKHR convertTime_ = nullptr;
    int64_t format_ = 0;
    Swapchain statusSwapchain_;
    std::array<Swapchain, 2> eyes_;
    GLuint framebuffer_ = 0, depth_ = 0;
    PFNGLFRAMEBUFFERTEXTURE2DMULTISAMPLEEXTPROC attachMultisampled_ = nullptr;
    PFNGLRENDERBUFFERSTORAGEMULTISAMPLEEXTPROC storeMultisampled_ = nullptr;
    bool panelReady_ = false, sessionRunning_ = false, exit_ = false;
    std::string shownStatus_, message_, cameraError_;
    int64_t messageUntilNs_ = 0, nextCameraTryNs_ = 0;
    int photoCount_ = 0;

    std::optional<Transfer> transfer_;
    ModelRenderer renderer_;
    Placement placement_;
    bool viewing_ = false, placeModel_ = false;
    size_t modelIndex_ = 0, modelCount_ = 0;
    int grabbingHand_ = -1;

    StereoCamera camera_;
    std::thread writer_;

    std::mutex mutex_;
    std::condition_variable wakeWriter_;
    // Guarded by mutex_:
    State state_ = State::Idle;
    int64_t scan_ = 0, savingScan_ = 0, capture_ = 0, pressNs_ = 0;
    XrPath captureHand_ = XR_NULL_PATH;
    std::array<std::vector<Shot>, 2> shots_;
    std::string captureError_;
    std::optional<std::pair<int64_t, int>> saveResult_;  // scan, photo count or 0
    bool stopWriter_ = false;
};

}  // namespace

void android_main(android_app* android) { App(android).run(); }
