#include "control/static_walk_system/static_walk_system.hpp"
#include "control/dynamic_walk_system/dynamic_walk_system.hpp"

#include <mujoco/mujoco.h>
#include <simulate/glfw_adapter.h>
#include "simulate_mod.hpp"

std::atomic_int interrupt = 0;
void handle_sigint(int sig) {printf("Caught interrupt, exiting ... \n"); fflush(stdout); interrupt.store(1);}

class Simulator : public Logger, ParameterSpace
{
public:
    std::thread gui_thread;
    mjvCamera cam; mjvOption opt; mjvPerturb pert;

    mjModel* m; mjData* d;

    std::unique_ptr<mujoco::SimulateMod> sim;
    std::atomic<bool> sim_created{false};

    std::shared_ptr<StaticWalkSystem> static_walk;
    std::shared_ptr<DynamicWalkSystem> dynamic_walk;
    bool dynamic_system;
    std::shared_ptr<Communicator> com;

    struct {
        int32_t history_save_period, physics_frame_basis, click_frame_basis;
        int32_t imu_period, imu_delay;
        int32_t motor_feedback_delay, control_frame_delay, motor_command_delay, motor_loop_period;
        int32_t mpc_loop_period, mpc_base_delay, mpc_iteration_delay;
    } steps;

    double dt;
    int32_t step_counter, last_mpc_start_step, current_mpc_delay;

    struct { int acc_id, acc_addr, gyro_id, gyro_addr, quat_id, quat_addr; } imu;

    TrajectoryPoint imu_data;

    struct { std::string name; int aid, jid, ctrl_adr; double initial_pos; } actuators[12];

    JointStates joint_states;
    std::array<joint_pd_values, 4> pd, pd_rec;

    void step()
    {
        if (step_counter % steps.history_save_period == 0) sim->AddToHistory();

        if (step_counter % steps.imu_period == 0) 
        {
            imu_data.ang_vel = Eigen::Vector3d(d->sensordata[imu.gyro_addr], d->sensordata[imu.gyro_addr+1], d->sensordata[imu.gyro_addr+2]);
            imu_data.lin_acc = Eigen::Vector3d(d->sensordata[imu.acc_addr],  d->sensordata[imu.acc_addr +1], d->sensordata[imu.acc_addr +2]);
            imu_data.pose.so3().setQuaternion(Eigen::Quaterniond(d->sensordata[imu.quat_addr], d->sensordata[imu.quat_addr+1], d->sensordata[imu.quat_addr+2], d->sensordata[imu.quat_addr+3]));
        }

        if (step_counter % steps.imu_period == steps.imu_delay)
        {
            if (dynamic_system) dynamic_walk->update_imu(imu_data);
            else                 static_walk->update_imu(imu_data);
        }

        if (step_counter % steps.motor_loop_period == 0)
        {
            for (uint32_t i = 0; i < 12; i++)
            {
                joint_states.legs[i/3].pos[i%3]    = d->qpos[m->jnt_qposadr[actuators[i].jid]];
                joint_states.legs[i/3].vel[i%3]    = d->qvel[m->jnt_dofadr[actuators[i].jid]];
                joint_states.legs[i/3].torque[i%3] = d->qfrc_actuator[m->jnt_dofadr[actuators[i].jid]];
            }
        }

        if (dynamic_system) if (step_counter - last_mpc_start_step >= current_mpc_delay && current_mpc_delay != 0)
        {
            current_mpc_delay = 0;
            dynamic_walk->copy_from_mpc();
        }

        if (step_counter % steps.motor_loop_period == steps.motor_feedback_delay)
        {
            joint_states.time = d->time;

            if (dynamic_system) pd = dynamic_walk->step(joint_states);
            else                pd =  static_walk->step(joint_states);
        }

        if (dynamic_system) if (step_counter - last_mpc_start_step >= steps.mpc_loop_period && current_mpc_delay == 0)
        {
            last_mpc_start_step = step_counter;
            dynamic_walk->copy_to_mpc();
            current_mpc_delay = steps.mpc_base_delay + steps.mpc_iteration_delay * dynamic_walk->run_mpc() + 1;
        }

        if (step_counter % steps.motor_loop_period == steps.motor_feedback_delay + steps.control_frame_delay + steps.motor_command_delay)
        {
            pd_rec = pd;
        }

        for (uint32_t l = 0; l < 4; l++) for (uint32_t j = 0; j < 3; j++)
        {
            d->ctrl[actuators[l*3+j].ctrl_adr] =
                pd_rec[l].kp(j, j) * (pd_rec[l].q_target[j]     - d->qpos[m->jnt_qposadr[actuators[l*3+j].jid]]) +
                pd_rec[l].kd(j, j) * (pd_rec[l].q_dot_target[j] - d->qvel[m->jnt_dofadr [actuators[l*3+j].jid]]) +
                pd_rec[l].ff_torque[j];
        }

        mj_step(m, d);
        step_counter++;
    }

    Simulator(const std::shared_ptr<ParameterSpaceManager>& pm) : Logger("simulator"), ParameterSpace(pm) {}

    bool init()
    {
        dynamic_system = parameter("dynamic_system").asBool().get(false);
        
        steps.history_save_period  = parameter("sim.steps.history_save_period") .asInt().get(5,  0, std::nullopt);
        steps.physics_frame_basis  = parameter("sim.steps.physics_frame_basis") .asInt().get(25, 0, std::nullopt);
        steps.click_frame_basis    = parameter("sim.steps.click_frame_basis")   .asInt().get(25, 0, std::nullopt);
        steps.imu_period           = parameter("sim.steps.imu_period")          .asInt().get(25, 0, std::nullopt);
        steps.imu_delay            = parameter("sim.steps.imu_delay")           .asInt().get(2,  0, std::nullopt);
        steps.motor_feedback_delay = parameter("sim.steps.motor_feedback_delay").asInt().get(5,  0, std::nullopt);
        steps.control_frame_delay  = parameter("sim.steps.control_frame_delay") .asInt().get(1,  0, std::nullopt);
        steps.motor_command_delay  = parameter("sim.steps.motor_command_delay") .asInt().get(5,  0, std::nullopt);
        steps.motor_loop_period    = parameter("sim.steps.motor_loop_period")   .asInt().get(25, 0, std::nullopt);
        steps.mpc_loop_period      = parameter("sim.steps.mpc_loop_period")     .asInt().get(75, 0, std::nullopt);
        steps.mpc_base_delay       = parameter("sim.steps.mpc_base_delay")      .asInt().get(1,  0, std::nullopt);
        steps.mpc_iteration_delay  = parameter("sim.steps.mpc_iteration_delay") .asInt().get(2,  0, std::nullopt);

        dt = parameter("sim.dt").asDouble().get(0.001, 0.0, 0.1);

        if (!(com = Communicator::create_communicator(pm))) LOG_RETURN_FALSE("ERROR: Failed to create communicator");

        if (dynamic_system) dynamic_walk = std::make_shared<DynamicWalkSystem>(pm, com);
        else                static_walk  = std::make_shared<StaticWalkSystem> (pm, com);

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
        auto joint_names = parameter("joint_names").asStringArray().getStrict(12, 0);
        auto initial_positions = parameter("sim.initial_positions").asDoubleArray().getStrict(12, 0);
        if (!joint_names || !initial_positions) goto error;

        for (uint32_t i = 0; i < 12; i++)
        {
            actuators[i].name = joint_names->at(i) + "_motor";
            actuators[i].initial_pos = initial_positions->at(i);

            if ((actuators[i].aid = mj_name2id(m, mjOBJ_ACTUATOR, actuators[i].name.c_str())) == -1) { Log("ERROR: Did not find actuator %s in mjcf", actuators[i].name.c_str()); goto error; }
            if (int ctrl_num = m->actuator_ctrlnum[actuators[i].aid]; ctrl_num != 1) { Log("ERROR: actuator %s has %d control interfaces", actuators[i].name.c_str(), ctrl_num); goto error;}

            actuators[i].jid = m->actuator_trnid[2 * actuators[i].aid];            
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
        double timing_measure_duration = parameter("timing_measure_duration").asDouble().get(0.4);

        gui_thread = std::thread([this](bool start_paused){
            mjv_defaultCamera(&cam); mjv_defaultOption(&opt); mjv_defaultPerturb(&pert);

            sim = std::make_unique<mujoco::SimulateMod>(std::make_unique<mujoco::GlfwAdapter>(), &cam, &opt, &pert, false);
            sim->ui1_enable = false;
            sim->info = 1;
            sim->run = (start_paused ? 0 : 1);

            sim_created.store(true);
            sim->RenderLoop();
        }, start_paused);
        
        while (!sim_created.load()) common::sleep(0.001);
        sim->Load(m, d, "");

        signal(SIGINT, handle_sigint);

        double last_time = -1, measured_rt, last_measured_rt_gui_update_time = -1;

        while (sim->exitrequest.load() != 2 && interrupt.load() == 0)
        {
            sim->mtx.lock();
            double sleep_time = 0.001, target_rt = sim->percentRealTime[sim->real_time_index];

            m->opt.timestep = dt;

            if (sim->did_reset)
            {
                sim->did_reset = false;

                for (uint32_t i = 0; i < 12; i++) d->qpos[m->jnt_qposadr[actuators[i].jid]] = actuators[i].initial_pos;
                mj_forward(m, d);

                if (dynamic_system) {if (!dynamic_walk->create()) { Log("ERROR: Failed to create Dynamic Walk System"); sim->mtx.unlock(); break;}}
                else if (!static_walk->create()) { Log("ERROR: Failed to create Static Walk System"); sim->mtx.unlock(); break;}

                step_counter = 0; last_mpc_start_step = -steps.mpc_loop_period; current_mpc_delay = 0;
                for (uint32_t i = 0; i < 4; i++) pd_rec[i] = joint_pd_values();

                sim->measured_time = measured_rt = target_rt;
            }

            if (sim->speed_changed)
            {
                sim->measured_time = measured_rt = target_rt;
                sim->speed_changed = false;
            }

            if (sim->run)
            {
                int32_t step_count = std::max(1, (int)((double)steps.physics_frame_basis * target_rt / 100.0));
                for (int32_t i = 0; i < step_count; i++) step();
                    
                double this_time = common::get_monotonic_time();
                if (last_time < 0.0) last_time = this_time;
                double delta = this_time - last_time;

                double allowed_max_delta = (double)step_count * dt * 100.0 / target_rt;

                double frame_measured_rt;

                if (delta > allowed_max_delta)
                {
                    last_time = this_time;
                    frame_measured_rt = (double)step_count * dt * 100.0 / delta ;
                }
                else
                {
                    sleep_time = allowed_max_delta - delta;
                    last_time += allowed_max_delta;
                    frame_measured_rt = target_rt;
                }

                double low_pass_alpha = std::min(delta / timing_measure_duration, 1.0);
                measured_rt = low_pass_alpha * frame_measured_rt + (1 - low_pass_alpha) * measured_rt;

                while (this_time >= last_measured_rt_gui_update_time + timing_measure_duration)
                {
                    sim->measured_time = measured_rt;
                    last_measured_rt_gui_update_time += timing_measure_duration;
                }
            }
            else
            {
                sleep_time = 0.05; last_time = -1;

                if (sim->steprequest.load() == 1)
                {
                    sim->measured_time = measured_rt = target_rt;
                    
                    for (int32_t step_count = std::max(1, (int)((double)steps.click_frame_basis * target_rt / 100.0)); step_count > 0; step_count--) step();
                    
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


void sim_main(const std::shared_ptr<ParameterSpaceManager>& pm)
{
    Simulator sim(pm);
    sim.run();
}