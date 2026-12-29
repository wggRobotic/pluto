#pragma once

#include "static_walk_system/static_walk_system.hpp"
#include "dynamic_walk_system/dynamic_walk_system.hpp"

#include <condition_variable>

class WalkSystemManager : public Logger, ParameterSpace
{
public:
    WalkSystemManager(std::shared_ptr<ParameterSpaceManager> pm, std::shared_ptr<Communicator> com)
      : Logger("walk_system_manager"), ParameterSpace(pm), com(com), static_walk(pm, com), dynamic_walk(pm, com) {}

    std::shared_ptr<Communicator> com;
    StaticWalkSystem static_walk;
    DynamicWalkSystem dynamic_walk;

    enum SystemType
    {
        STATIC = 0,
        DYNAMIC = 1
    } system_type;

    double start_time;

    struct
    {
        bool managed;
        std::thread thread;
        bool stop;

        std::mutex mutex;
        std::condition_variable cv;
        bool should_run;
        double last_time;
    } mpc; 

    bool create(bool manage_mpc)
    {
        auto type = parameter("walk_system_type").asString().getStrict({"static", "dynamic"});
        if (!type) return false;
        if (*type == "static") system_type = SystemType::STATIC;
        if (*type == "dynamic") system_type = SystemType::DYNAMIC;
        
        start_time = -1;

        switch (system_type)
        {
            case SystemType::STATIC:  if (!static_walk.create())  return false; break;
            case SystemType::DYNAMIC: if (!dynamic_walk.create()) return false; break;
        }

        if (mpc.managed = manage_mpc && system_type == SystemType::DYNAMIC)
        {
            mpc.last_time = -1;
            mpc.stop = false;
            mpc.should_run = false;

            mpc.thread = std::thread([this](){
                while(true)
                {
                    {
                        std::unique_lock<std::mutex> lock(mpc.mutex);
                        mpc.cv.wait(lock, [this] {return mpc.should_run || mpc.stop;});
                        if (mpc.stop) return;

                        mpc.should_run = false;
                        dynamic_walk.copy_to_mpc();
                    }

                    dynamic_walk.run_mpc();

                    {
                        std::lock_guard<std::mutex> lock(mpc.mutex);
                        dynamic_walk.copy_from_mpc();
                    }
                }
            });
        }

        return true;
    }

    void destroy()
    {
        if (mpc.managed && system_type == SystemType::DYNAMIC)
        {
            {
                std::lock_guard<std::mutex> lock(mpc.mutex);
                mpc.stop = true;
                mpc.cv.notify_one();
            }
            if (mpc.thread.joinable()) mpc.thread.join();
        }
    }

    bool step(const JointStates& js, const ImuData& imu_data, std::array<joint_pd_values, 4>& pd_values)
    {
        if (start_time < 0) start_time = js.time;
    
        JointStates js_copy = js;           js_copy.time       -= start_time;
        ImuData imu_data_copy = imu_data;   imu_data_copy.time -= start_time;

        switch (system_type)
        {
            case SystemType::STATIC:
                return static_walk.step(js_copy, imu_data_copy, pd_values);

            case SystemType::DYNAMIC:
                if (!mpc.managed) return dynamic_walk.step(js_copy, imu_data_copy, pd_values);

                std::lock_guard<std::mutex> lock(mpc.mutex);

                if (!dynamic_walk.step(js_copy, imu_data_copy, pd_values)) return false;

                double rate = dynamic_walk.get_mpc_rate(); if (rate < 1.0) return true;

                if (js_copy.time - mpc.last_time >= 1.0 / rate)
                {
                    mpc.last_time = js_copy.time;
                    mpc.should_run = true;
                    mpc.cv.notify_one();
                }       
                return true;
        }
        
        return false;
    }
};