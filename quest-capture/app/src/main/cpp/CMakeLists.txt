cmake_minimum_required(VERSION 3.22)
project(rmscan_capture LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenXR REQUIRED CONFIG)

add_library(native_app_glue STATIC ${ANDROID_NDK}/sources/android/native_app_glue/android_native_app_glue.c)
target_include_directories(native_app_glue PUBLIC ${ANDROID_NDK}/sources/android/native_app_glue)

add_library(rmscan_capture SHARED main.cpp core.cpp model.cpp model_renderer.cpp net.cpp status_text.cpp stereo_camera.cpp
    transfer.cpp)
target_compile_options(rmscan_capture PRIVATE -Wall -Wextra -Wno-missing-field-initializers)
target_compile_definitions(rmscan_capture PRIVATE RMSCAN_VERSION="${RMSCAN_VERSION}")
# NativeActivity looks this symbol up by name, so the linker must keep it.
target_link_options(rmscan_capture PRIVATE -u ANativeActivity_onCreate)
target_link_libraries(rmscan_capture PRIVATE native_app_glue OpenXR::openxr_loader OpenXR::headers
    android log EGL GLESv3 camera2ndk mediandk jnigraphics)
