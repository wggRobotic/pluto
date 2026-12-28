#pragma once

#include <stdint.h>
#include <time.h>
#include <sophus/se3.hpp>
#include <mutex>
#include <atomic>
#include <signal.h>
#include <thread>
#include <fstream>
#include <memory>

#include "parameter_space.hpp"
#include "logger.hpp"
#include "communicator.hpp"
#include "data_types.hpp"

namespace common {

inline double get_time()
{
    timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);

    return (double)ts.tv_sec + (double)ts.tv_nsec*1e-9;
}

inline double get_monotonic_time()
{
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (double)ts.tv_sec + (double)ts.tv_nsec*1e-9;
}

inline void sleep(double duration)
{
    timespec ts{(__time_t)duration, (__syscall_slong_t)(duration * 1000000000) % 1000000000};

    while (clock_nanosleep(CLOCK_MONOTONIC, 0, &ts, &ts) == EINTR);
}

template<typename T>
class Atomic
{
public:
    T value;
    std::mutex m;

    T get()
    {
        T copy;
        m.lock();
        copy = value; 
        m.unlock();
        return copy;
    }
    void set(const T& val)
    {
        m.lock();
        value = val; 
        m.unlock();
    }
};

}