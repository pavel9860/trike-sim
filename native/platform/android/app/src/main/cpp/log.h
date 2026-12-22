#pragma once
#include <android/log.h>

#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, "trike", __VA_ARGS__)
#define LOGW(...) __android_log_print(ANDROID_LOG_WARN, "trike", __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "trike", __VA_ARGS__)
