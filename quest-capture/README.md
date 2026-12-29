# RMScan Capture

A native C++ OpenXR app for Meta Quest 3. It shows passthrough, and each trigger
press saves a photo from the left and right passthrough cameras with their
calibration, timestamps and headset pose. It sends finished scans over Wi-Fi to the
program in [`computer`](../computer/README.md), which builds a 3D model of the object
(about 20 cm), and shows that model in your room at its real size.

**This version has not been run on a headset.** See [What is not tested](#what-is-not-tested).

## Requirements

- Quest 3 or 3S with Horizon OS v76 or later, in
  [developer mode](https://developers.meta.com/horizon/documentation/native/android/mobile-device-setup/)
- A computer with [adb](https://developer.android.com/tools/releases/platform-tools)
- To build: JDK 17 or later, and the Android SDK with platform 34, NDK 27.2.12479018
  and CMake 3.22.1. Android Studio can install all of them.

## Build

```
cd quest-capture
./gradlew assembleDebug
```

On Windows, run `gradlew.bat assembleDebug` instead. If Gradle cannot find the SDK, set `ANDROID_HOME` to its folder. The APK is
`app/build/outputs/apk/debug/app-debug.apk`.

## Install

Connect the headset by USB, accept the debugging prompt in the headset, then run:

```
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

The app appears in the headset's app library as **RMScan Capture**, under
**Unknown Sources**. You can also start it from the computer:

```
adb shell am start -n com.rmscan.capture/android.app.NativeActivity
```

## Take a capture

1. Start the app and allow camera access. The panel below your view shows
   `TRIGGER: TAKE PHOTO` when it is ready.
2. Put the object on a textured, matte surface such as newspaper, in bright, even
   light. Do not move the object or the light during the scan.
3. Hold your head still about 40 cm from the object and press either trigger. Keep
   still until the controller gives a short buzz. A long buzz means that nothing was
   saved, and the panel says why.
4. Move about 10 degrees around the object and repeat. Two circles at different
   heights, about 70 photos in total, are a reasonable start.
   After the first saved photo, the app locks exposure and white balance until the next
   scan, so take the first one from a typical position.
5. Press **A** or **X** to send the scan to the computer. This also starts a new scan.
   Press **B** or **Y** instead to start a new scan without sending this one. Until you
   take the next photo, **A** can still send it.

The photos are taken from the headset, so point your head at the object, slightly
above its centre: the cameras look about 11 degrees down.

Resetting the view, or taking the headset off, starts a new scan folder, because the
position data may no longer line up with the earlier photos.

## See the model

When the controllers buzz and the panel shows `MODEL READY`, click a thumbstick. The model
appears in front of you at real size. Models stay on the headset, newest first.

| Control | While a model is shown |
|---|---|
| Hold the grip | Move and turn the model with your hand |
| Stick left or right | Turn it |
| Stick up or down | Make it larger or smaller |
| **B** or **Y** | Back in front of you, at real size |
| **A** or **X** | Next model |
| Click a stick | Back to taking photos |

## Copy scans by hand

You can also copy the scans to the computer with a USB cable:

```
adb pull /sdcard/Android/data/com.rmscan.capture/files/captures
```

Uninstalling the app deletes its captures and models from the headset.

If something goes wrong, `adb logcat -s RMScan` shows the app's log.

## Capture folder format, version 1

```
captures/
  20260131T120000Z/          one scan, named by its UTC start time
    session.json             calibration, written once
    frames.jsonl             one JSON object per line, one line per trigger press
    images/left/000001.jpg
    images/right/000001.jpg
```

A line is added to `frames.jsonl` only after both of its images are written. If the
app is killed, there may be images without a line or an incomplete last line. Ignore both.

### Poses

Every pose is `{"position": [x, y, z], "orientation_xyzw": [x, y, z, w]}`, in metres,
with a unit quaternion. `a_from_b` converts points from `b` to `a`:
`p_a = R(orientation) * p_b + position`.

| Frame | Axes | Origin |
|---|---|---|
| `world` | x right, y up (against gravity), z backward | Arbitrary, fixed within one scan |
| `head` | x right, y up, z backward | OpenXR `VIEW` space, between the eyes |
| `camera` | x right, y down, z forward (as in OpenCV and COLMAP) | Lens optical centre |

All frames are right-handed. COLMAP stores the inverse of `world_from_camera`.

### session.json

| Field | Meaning |
|---|---|
| `format`, `format_version` | `"rmscan-capture"`, `1` |
| `session_id`, `created_utc` | Folder name, start time |
| `app_version`, `device_model`, `os_build` | What made the capture |
| `cameras.left`, `cameras.right` | One object per camera, described below |

| Camera field | Meaning |
|---|---|
| `image_width`, `image_height` | Size of the saved images. Read it, because it depends on the Horizon OS version |
| `fx`, `fy`, `cx`, `cy` | Pinhole intrinsics in pixels of the saved image. (0, 0) is the top-left corner of the top-left pixel |
| `distortion` | `null` if the headset reports none, otherwise `[k1, k2, k3, p1, p2]`. OpenCV's order is `k1, k2, p1, p2, k3` |
| `head_from_camera` | Fixed pose of the camera on the headset. The two positions give the stereo baseline, and so the scale |
| `raw` | Unchanged Android `CameraCharacteristics` values, to redo the conversion if it proves wrong |

`fx`, `fy`, `cx` and `cy` come from the raw values by taking the largest centred crop
of the sensor with the image's aspect ratio and scaling it to the image size.

### frames.jsonl

Shown on several lines here. In the file, each frame is a single line.

```json
{
  "frame": 1,
  "left": {
    "image": "images/left/000001.jpg",
    "sensor_timestamp_ns": 81234567890123,
    "xr_time_ns": 81234567890123,
    "world_from_head":   {"position": [0, 0, 0], "orientation_xyzw": [0, 0, 0, 1]},
    "world_from_camera": {"position": [0, 0, 0], "orientation_xyzw": [1, 0, 0, 0]}
  },
  "right": {}
}
```

`right` has the same fields as `left`.

| Field | Meaning |
|---|---|
| `frame` | Counts up from 1 and matches the image names |
| `sensor_timestamp_ns` | Image time as Android reports it (start of exposure) |
| `xr_time_ns` | The same moment on the OpenXR clock |
| `world_from_head` | Headset pose at `xr_time_ns` |
| `world_from_camera` | `world_from_head` combined with `head_from_camera` |

The two cameras may not expose at exactly the same moment. The app takes three images
per side and keeps the pair closest in time, and each side has its own pose. Integers
can exceed 2^53, so do not read timestamps as floating-point numbers.

Images are JPEG at quality 95, 4:2:0 source data, converted as BT.601 full range.

## Tests

The calibration maths, clock conversion, image conversion and file writing can be tested
on a computer:

```
mkdir -p build/core_test_out
g++ -std=c++20 tests/core_test.cpp app/src/main/cpp/core.cpp app/src/main/cpp/status_text.cpp -o build/core_test
./build/core_test build/core_test_out
```

The transfer is tested together with the computer program, see its
[README](../computer/README.md#tests). This checks the model file and the placement in the
room, and draws a model with the app's own drawing code (Linux, with Mesa's EGL and GLES):

```
g++ -std=c++20 tests/model_test.cpp app/src/main/cpp/{model,model_renderer,core}.cpp -lEGL -lGLESv2 -o build/model_test
EGL_PLATFORM=surfaceless ./build/model_test MODEL.rmm TEXTURE.rgba WIDTH HEIGHT build/view.ppm
```

## What is not tested

Nothing here has run on a headset yet. These points are assumptions to check first:

- **Drawing in the headset.** The drawing code is tested on a computer. How it joins with
  passthrough, both eyes and the controllers is not.
- **Finding the computer.** Some routers block the broadcast that the app uses. The computer
  program's `--usb` option avoids it.

- **Both cameras at once.** The app streams left and right together, at 1728x1728 if both
  offer it, then 1280x1280, then 1280x960. Meta's native pages do not say whether two
  streams at the largest size work.
- **Lens rotation.** Meta does not document the direction or axes. The conversion follows
  Android's definition, and gives a sensible camera (forward, 11 degrees down) for values
  [logged on a Quest 3](https://github.com/samaust/openftgs-xr/issues/687).
- **Head origin.** Meta says that the lens position is relative to the centre of the headset.
  The app assumes that this is the OpenXR `VIEW` origin.
- **Crop.** The centred crop matches the field of view in the same log, but only for 1280x960.
- **Timestamps.** The app uses the clock that the camera declares, and switches to the other
  one if the image age makes no sense. The pose is for the start of exposure, not its middle.
- **Exposure lock.** Each camera is locked separately after the first saved photo, so left and
  right may still differ slightly. `raw` in `session.json` says whether the headset offers the locks.
- **Colour.** BT.601 full range is Android's usual choice, not confirmed for this camera.

A quick check of poses and scale: photograph a ruler from several positions, rebuild it, and
compare the length.

## Sources

- [Passthrough Camera Access, native overview](https://developers.meta.com/horizon/documentation/native/android/pca-native-overview)
- [Passthrough Camera Access, native documentation](https://developers.meta.com/vr/documentation/native/android/pca-native-documentation/)
- [Native passthrough](https://developers.meta.com/vr/documentation/native/android/mobile-passthrough/)
