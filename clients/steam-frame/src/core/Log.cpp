// SPDX-License-Identifier: MPL-2.0

#include "Log.h"

#include <atomic>
#include <mutex>
#include <vector>

namespace oxr::frame
{
namespace
{
std::mutex& SinkMutex()
{
    static std::mutex mutex;
    return mutex;
}

LogSink& Sink()
{
    static LogSink sink;
    return sink;
}

std::atomic<int>& MinLevel()
{
    static std::atomic<int> level{static_cast<int>(LogLevel::Info)};
    return level;
}

const char* LevelTag(LogLevel level)
{
    switch (level)
    {
    case LogLevel::Debug:
        return "D";
    case LogLevel::Info:
        return "I";
    case LogLevel::Warn:
        return "W";
    case LogLevel::Error:
        return "E";
    }
    return "?";
}
} // namespace

void SetLogSink(LogSink sink)
{
    std::lock_guard<std::mutex> lock(SinkMutex());
    Sink() = std::move(sink);
}

void SetMinLogLevel(LogLevel level) { MinLevel().store(static_cast<int>(level)); }

LogLevel GetMinLogLevel() { return static_cast<LogLevel>(MinLevel().load()); }

void Logf(LogLevel level, const char* format, ...)
{
    if (static_cast<int>(level) < MinLevel().load())
    {
        return;
    }

    va_list args;
    va_start(args, format);
    va_list copy;
    va_copy(copy, args);
    const int needed = std::vsnprintf(nullptr, 0, format, copy);
    va_end(copy);
    std::string message;
    if (needed > 0)
    {
        std::vector<char> buffer(static_cast<size_t>(needed) + 1);
        std::vsnprintf(buffer.data(), buffer.size(), format, args);
        message.assign(buffer.data(), static_cast<size_t>(needed));
    }
    va_end(args);

    std::lock_guard<std::mutex> lock(SinkMutex());
    if (Sink())
    {
        Sink()(level, message);
        return;
    }
    std::fprintf(stderr, "[oxrsys-frame %s] %s\n", LevelTag(level), message.c_str());
}

} // namespace oxr::frame
