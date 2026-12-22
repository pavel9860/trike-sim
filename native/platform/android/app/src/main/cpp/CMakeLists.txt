cmake_minimum_required(VERSION 3.22)
project(trike_android LANGUAGES C CXX)

set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)  # LTO across the engine modules
add_compile_options(-O3 $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti> $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> -ffunction-sections -fdata-sections -fvisibility=hidden)

get_filename_component(TRIKE_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../.. ABSOLUTE)
set(TRIKE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(TRIKE_BUILD_HOST OFF CACHE BOOL "" FORCE)
set(TRIKE_WERROR OFF CACHE BOOL "" FORCE)  # the host build is the warning gate; clang words them differently
add_subdirectory(${TRIKE_ROOT} engine)

set(GLUE ${ANDROID_NDK}/sources/android/native_app_glue)
add_library(trike SHARED main.cpp audio_out.cpp egl_window.cpp attitude.cpp ${GLUE}/android_native_app_glue.c)
set_source_files_properties(${GLUE}/android_native_app_glue.c PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter")
target_include_directories(trike PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_include_directories(trike SYSTEM PRIVATE ${GLUE})
target_link_libraries(trike PRIVATE trike_app android log aaudio EGL GLESv3)
# The activity entry point is only referenced from Java; 16 KiB pages are required by newer Android versions.
target_link_options(trike PRIVATE -u ANativeActivity_onCreate -Wl,--gc-sections -Wl,-z,max-page-size=16384)
