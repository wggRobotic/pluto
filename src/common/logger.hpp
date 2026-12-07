#pragma once

#include <stdarg.h>
#include <time.h>
#include <string>

class Logger
{
public:
    Logger(const std::string& name) : name(name) {}

    void Log(const char* format, ...)
    {
        va_list args;
        va_start(args, format);

        char buffer[10000];
        vsnprintf((char*)buffer, sizeof(buffer), (char*)format, args);

        va_end(args);

        struct timespec ts;
        clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);

        char* start = buffer;
        for (int i = 0;; i++) if (buffer[i] == '\n' || buffer[i] == 0)
        {
            bool end = (buffer[i] == 0);
            buffer[i] = 0;

            printf("[%s] [%lld.%06lld] %s\n", name.c_str(), (long long)ts.tv_sec, (long long)ts.tv_nsec / 1000, start);
            start = &buffer[i+1];

            if (end) break;
        }

        fflush(stdout);
    }
private:
    std::string name;
};
#define LOG_RETURN_FALSE(format, ...) {Log(format, ##__VA_ARGS__); return false;}
#define LOG_RETURN(format, ...) {Log(format, ##__VA_ARGS__); return;}