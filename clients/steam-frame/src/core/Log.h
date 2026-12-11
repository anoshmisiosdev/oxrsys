// SPDX-License-Identifier: MPL-2.0
//
// Minimal printf-style logging with a replaceable sink (tests capture it; the app writes stderr).

#pragma once

#include <cstdarg>
#include <cstdio>
#include <functional>
#include <string>

namespace oxr::frame
{

enum class LogLevel
{
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3,
};

using LogSink = std::function<void(LogLevel level, const std::string& message)>;

// Replaces the global sink; pass an empty function to restore the default (stderr).
void SetLogSink(LogSink sink);
void SetMinLogLevel(LogLevel level);
LogLevel GetMinLogLevel();

#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 2, 3)))
#endif
void Logf(LogLevel level, const char* format, ...);

} // namespace oxr::frame

#define OXRF_LOGD(...) ::oxr::frame::Logf(::oxr::frame::LogLevel::Debug, __VA_ARGS__)
#define OXRF_LOGI(...) ::oxr::frame::Logf(::oxr::frame::LogLevel::Info, __VA_ARGS__)
#define OXRF_LOGW(...) ::oxr::frame::Logf(::oxr::frame::LogLevel::Warn, __VA_ARGS__)
#define OXRF_LOGE(...) ::oxr::frame::Logf(::oxr::frame::LogLevel::Error, __VA_ARGS__)
