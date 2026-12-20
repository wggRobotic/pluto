#include "control/static_walk_system/static_walk_system.hpp"
#include "control/dynamic_walk_system/dynamic_walk_system.hpp"

#include <mujoco/mujoco.h>
#include <simulate/glfw_adapter.h>
#include "simulate_mod.hpp"
#include <simulate/array_safety.h>

namespace mj  = ::mujoco;
namespace mju = ::mujoco::sample_util;

std::atomic_int interrupt = 0;
void handle_sigint(int sig) {printf("Caught interrupt, exiting ... \n"); fflush(stdout); interrupt.store(1);}

class Simulator : public Logger, ParameterSpace
{
public:
    std::thread gui_thread;
    mjvCamera cam; mjvOption opt; mjvPerturb pert;

    mjModel* m = nullptr;
    mjData*  d = nullptr;

    std::unique_ptr<mj::SimulateMod> sim;

    std::atomic<bool> sim_created{false};
    std::string robot_path;

    struct
    {
        int acc_id, gyro_id, quat_id;
        int acc_addr, gyro_addr, quat_addr;
    } imu;

    std::array<joint_pd_values, 4> joint_pd_stored_values;

    struct
    {
        std::string name;
        int aid, jid, ctrl_adr;
        double initial_pos;
    } actuators[12];

    std::shared_ptr<StaticWalkSystem> static_walk;
    std::shared_ptr<DynamicWalkSystem> dynamic_walk;
    bool walk_system_created = false; bool dynamic_system;
    std::shared_ptr<Communicator> com;

    double imu_dt, imu_timer, dt;
    uint32_t read_to_write_steps, post_write_steps, period_steps, step_counter;
    uint32_t mpc_rate, mpc_rate_counter;
    double sim_time_per_frame, sim_time_per_click, sim_time_passed;

    TrajectoryPoint imu_data;

    void step()
    {
        walk_system_created = false;

        if ((imu_timer += dt) >= imu_dt)
        {
            imu_timer = fmod(imu_timer, imu_dt);
            imu_data.ang_vel = Eigen::Vector3d(d->sensordata[imu.gyro_addr], d->sensordata[imu.gyro_addr+1], d->sensordata[imu.gyro_addr+2]);
            imu_data.lin_acc = Eigen::Vector3d(d->sensordata[imu.acc_addr],  d->sensordata[imu.acc_addr +1], d->sensordata[imu.acc_addr +2]);
            imu_data.pose.so3().setQuaternion(Eigen::Quaterniond(d->sensordata[imu.quat_addr], d->sensordata[imu.quat_addr+1], d->sensordata[imu.quat_addr+2], d->sensordata[imu.quat_addr+3]));
        }

        if (step_counter % period_steps == 0)
        {
            JointStates js{.time = d->time};

            for (uint32_t i = 0; i < 12; i++)
            {
                int qpos_adr = m->jnt_qposadr[actuators[i].jid];
                int dof_adr  = m->jnt_dofadr[actuators[i].jid];

                js.legs[i/3].pos[i%3]    = d->qpos[qpos_adr];
                js.legs[i/3].vel[i%3]    = d->qvel[dof_adr];
                js.legs[i/3].torque[i%3] = d->qfrc_actuator[dof_adr];
            }

            if (dynamic_system)
            {
                dynamic_walk->update_imu(imu_data);
                if (mpc_rate_counter % mpc_rate == 1) dynamic_walk->copy_from_mpc();
                
                joint_pd_stored_values = dynamic_walk->step(js);

                if (mpc_rate_counter % mpc_rate == 0)
                {
                    dynamic_walk->copy_to_mpc();
                    dynamic_walk->run_mpc();
                }

                mpc_rate_counter++;
            }
            else
            {
                static_walk->update_imu(imu_data);
                joint_pd_stored_values = static_walk->step(js);
            }
        }

        step_counter++;

        for (uint32_t l = 0; l < 4; l++) { auto& pd = joint_pd_stored_values[l];
            for (uint32_t j = 0; j < 3; j++) {
            
                d->ctrl[actuators[l*3+j].ctrl_adr] =
                    pd.kp(j, j) * (pd.q_target[j] - d->qpos[m->jnt_qposadr[actuators[l*3+j].jid]]) +
                    pd.kd(j, j) * (pd.q_dot_target[j] - d->qvel[m->jnt_dofadr[actuators[l*3+j].jid]]) +
                    pd.ff_torque[j];
            }
        }
         
        mj_step(m, d);

        if (m->opt.disableflags & mjDSBL_AUTORESET) for (mjtWarning w : {mjWARN_BADQACC, mjWARN_BADQVEL, mjWARN_BADQPOS})
        {
            if (d->warning[w].number > 0)
            {
                sim->run = 0;
                mju::strcpy_arr(sim->load_error, mju_warningText(w, d->warning[w].lastinfo));
            }
        }
            
        sim->AddToHistory();
    }

    Simulator(const std::shared_ptr<ParameterManager>& pm) : Logger("simulator"), ParameterSpace(pm) {}

    bool init()
    {
        dynamic_system = parameter("dynamic_system").asBool().get(false);
        
        imu_dt = 1.0 / parameter("sim.imu_frequency").asDouble().get(100.0);
        dt =           parameter("sim.dt")           .asDouble().get(0.001);
        mpc_rate =     parameter("sim.mpc_rate")     .asInt()   .get(3);

        read_to_write_steps = parameter("sim.steps_read_to_write").asInt().get(5);
        post_write_steps =    parameter("sim.steps_post_write")   .asInt().get(5);
        sim_time_per_frame =  parameter("sim.time_per_frame")    .asDouble().get(0.1);
        sim_time_per_click =  parameter("sim.time_per_click")    .asDouble().get(0.01);

        period_steps = read_to_write_steps + post_write_steps;

        com = Communicator::create_communicator(pm);
        if (!com) LOG_RETURN_FALSE("ERROR: Failed to create communicator");
        if (dynamic_system) dynamic_walk = std::make_shared<DynamicWalkSystem>(pm, com);
        else static_walk = std::make_shared<StaticWalkSystem>(pm, com);

        Log("MuJoCo version %s", mj_versionString());
        if (mjVERSION_HEADER != mj_version()) LOG_RETURN_FALSE("Headers and library have different versions");

        const int kErrorLength = 1024; char loadError[kErrorLength] = "";

        mjVFS vfs; mj_defaultVFS(&vfs);
        mjSpec* spec = mj_parse(parameter("sim.model_path").asString().get("error_path").c_str(), nullptr, &vfs, loadError, kErrorLength);

        if (!spec) Log("ERROR: Could not parse model: %s", loadError);
        else
        {
            if (!(m = mj_compile(spec, &vfs))) Log(mjs_getError(spec));
            mj_deleteSpec(spec);
        }
        mj_deleteVFS(&vfs);

        if (!spec || !m) return false;
        if (!(d = mj_makeData(m))) { mj_deleteModel(m); LOG_RETURN_FALSE("ERROR: Failed to create model data"); }

        // actuators
        auto joint_names = parameter("joint_names").asStringArray().getStrict();
        auto initial_positions = parameter("sim.initial_positions").asDoubleArray().getStrict();

        if (!joint_names) {Log("ERROR: StringArray parameter joint_names not set"); goto error;}
        if (joint_names->size() < 12) {Log("ERROR: Only gave %lld joint_names names instead of 12", joint_names->size()); goto error;}
        if (!initial_positions) {Log("ERROR: asDoubleArray parameter sim.initial_positions not set"); goto error;}
        if (initial_positions->size() < 12) {Log("ERROR: Only gave %lld initial positions instead of 12", initial_positions->size()); goto error;}

        for (uint32_t i = 0; i < 12; i++)
        {
            actuators[i].name = joint_names->at(i) + "_motor";
            actuators[i].initial_pos = initial_positions->at(i);

            if ((actuators[i].aid = mj_name2id(m, mjOBJ_ACTUATOR, actuators[i].name.c_str())) == -1)
            { Log("ERROR: Did not find actuator %s in mjcf", actuators[i].name.c_str()); goto error; }

            actuators[i].jid = m->actuator_trnid[2 * actuators[i].aid];

            if (int ctrl_num = m->actuator_ctrlnum[actuators[i].aid]; ctrl_num != 1)
            { Log("ERROR: actuator %s has %d control interfaces", actuators[i].name.c_str(), ctrl_num); goto error;}

            actuators[i].ctrl_adr = m->actuator_ctrladr[actuators[i].aid];
        }

        // IMU
        if ((imu.acc_id  = mj_name2id(m, mjOBJ_SENSOR, "imu_acc")) < 0) {Log("ERROR: Accelerometer imu_acc does not exist"); goto error;}
        if ((imu.gyro_id = mj_name2id(m, mjOBJ_SENSOR, "imu_gyro")) < 0) {Log("ERROR: Gyroscope imu_gyro does not exist"); goto error;}
        if ((imu.quat_id = mj_name2id(m, mjOBJ_SENSOR, "imu_quat")) < 0) {Log("ERROR: Orientation sensor imu_quat does not exist"); goto error;}

        imu.acc_addr  = m->sensor_adr[imu.acc_id]; imu.gyro_addr = m->sensor_adr[imu.gyro_id]; imu.quat_addr = m->sensor_adr[imu.quat_id];

        return true;

    error:
        mj_deleteData(d);
        mj_deleteModel(m);
        return false;
    }

    void run()
    {
        if (!init()) return;

        bool start_paused = parameter("sim.start_paused").asBool().get(false);
        m->vis.global.realtime = parameter("sim.start_speed").asDouble().get(1.0);
        double slowdown_measure_time = parameter("slowdown_measure_time").asDouble().get(0.4);

        gui_thread = std::thread([this](bool start_paused){
            mjv_defaultCamera(&cam); mjv_defaultOption(&opt); mjv_defaultPerturb(&pert);

            sim = std::make_unique<mj::SimulateMod>(std::make_unique<mj::GlfwAdapter>(), &cam, &opt, &pert, false);
            sim->ui1_enable = false;
            sim->info = 1;
            sim->run = (start_paused ? 0 : 1);

            sim_created.store(true);
            sim->RenderLoop();
        }, start_paused);
        while (!sim_created.load()) common::sleep(0.001);
        sim->Load(m, d, robot_path.c_str());

        signal(SIGINT, handle_sigint);

        double last_time = -1, measured_slowdown, last_measured_slowdown_gui_update_time = -1;

        while (sim->exitrequest.load() != 2 && interrupt.load() == 0)
        {
            sim->droploadrequest.exchange(0); sim->uiloadrequest.exchange(0);

            sim->mtx.lock();
            double sleep_time = 0.001;

            m->opt.timestep = dt;

            if (d->time == 0.0)
            {
                for (uint32_t i = 0; i < 12; i++) d->qpos[m->jnt_qposadr[actuators[i].jid]] = actuators[i].initial_pos;
                mj_forward(m, d);

                if (!walk_system_created)
                {
                    if (dynamic_system) {if (!dynamic_walk->create()) { Log("ERROR: Failed to create Dynamic Walk System"); sim->mtx.unlock(); break;}}
                    else if (!static_walk->create()) { Log("ERROR: Failed to create Static Walk System"); sim->mtx.unlock(); break;}
                    
                    walk_system_created = true;

                    sim->AddToHistory();

                    mpc_rate_counter = 0;
                    step_counter = 0;
                    imu_timer = imu_dt;
                    sim_time_passed = 0.0;

                    measured_slowdown = 100.0 / sim->percentRealTime[sim->real_time_index];
                    sim->measured_slowdown = measured_slowdown;

                    for (uint32_t i = 0; i < 4; i++)
                    {
                        joint_pd_stored_values[i].q_target.setZero();
                        joint_pd_stored_values[i].q_dot_target.setZero();
                        joint_pd_stored_values[i].ff_torque.setZero();
                        joint_pd_stored_values[i].kp.setZero();
                        joint_pd_stored_values[i].kd.setZero();
                    }
                }
            }

            if (sim->speed_changed)
            {
                measured_slowdown = 100.0 / sim->percentRealTime[sim->real_time_index];
                sim->measured_slowdown = measured_slowdown;
                sim->speed_changed = false;
            }

            if (sim->run)
            {
                sim_time_passed += sim_time_per_frame * sim->percentRealTime[sim->real_time_index] / 100.0;
                uint32_t steps = 0;
                for (;d->time + dt <= sim_time_passed; steps++) step();

                double this_time = common::get_monotonic_time();
                if (last_time < 0.0) last_time = this_time;

                double delta = this_time - last_time;
                double period_length = steps * dt * 100.0 / sim->percentRealTime[sim->real_time_index];
                double frame_measured_slowdown;

                if (delta < period_length)
                {
                    sleep_time = period_length - delta;
                    last_time += period_length;
                    frame_measured_slowdown = 100.0 / sim->percentRealTime[sim->real_time_index];
                }
                else
                {
                    last_time = this_time;
                    frame_measured_slowdown = delta / (steps * dt);
                }

                double low_pass_alpha = std::min(delta / slowdown_measure_time, 1.0);
                measured_slowdown = low_pass_alpha * frame_measured_slowdown + (1 - low_pass_alpha) * measured_slowdown;

                while (this_time >= last_measured_slowdown_gui_update_time + slowdown_measure_time)
                {
                    sim->measured_slowdown = measured_slowdown;
                    last_measured_slowdown_gui_update_time += slowdown_measure_time;
                }
            }
            else
            {
                sleep_time = 0.05; last_time = -1;

                if (sim->steprequest.load() == 1)
                {
                    measured_slowdown = 100.0 / sim->percentRealTime[sim->real_time_index];
                    sim->measured_slowdown = measured_slowdown;

                    sim_time_passed += sim_time_per_click * sim->percentRealTime[sim->real_time_index] / 100.0;
                    while (d->time + dt <= sim_time_passed) step();
                    
                    sim->steprequest.store(2);
                }
            }

            sim->mtx.unlock();
            common::sleep(sleep_time);
        }

        sim->exitrequest.store(1);
        gui_thread.join();

        mj_deleteData(d);
        mj_deleteModel(m);
    }

};


void sim_main(const std::shared_ptr<ParameterManager>& pm)
{
    Simulator sim(pm);
    sim.run();
}