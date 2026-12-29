import argparse, sys, pathlib

parser = argparse.ArgumentParser()
parser.add_argument("-d", "-debug", action="store_true")
parser.add_argument("-mpc", action="store_true")
parser.add_argument("-p", "-pause", action="store_true")
parser.add_argument("-s", "-slowdown", type=float, default=1.0, metavar="factor")
args = parser.parse_args()
    
sys.path.append(str(pathlib.Path(__file__).resolve().parent.parent / "build" / ("debug" if args.d else "release") / "bin"))

import pluto

def main():

    initial_leg_state = [0.2, 0.5, -1.0]

    pluto.run_sim({
        "load_description_from_file" : False,
        "description_path" : "",
        "ros.description_wait_tries" : 3,
        "ros.pub_debug_data" : True,

        "walk_system_type" : ("dynamic" if args.mpc else "static"),
        "static_walk.always_stance_pd" : True,
        "stance_amplitude" : 0.001,

        "joint_names" : [
            "FL_hip_joint", "FL_shoulder_joint", "FL_knee_joint",
            "FR_hip_joint", "FR_shoulder_joint", "FR_knee_joint",
            "BL_hip_joint", "BL_shoulder_joint", "BL_knee_joint",
            "BR_hip_joint", "BR_shoulder_joint", "BR_knee_joint",
        ],

        "foot_link_names" : ["FL_paw", "FR_paw", "BL_paw", "BR_paw"],

        "base_stance_position" : [0.15, 0.11],

        "planned_robot_trajectory.dt": 0.03,
        "planned_robot_trajectory.length": 14,

        "initial_cmd_height" : 0.18,

        "cmd_bounds" : {
            "roll_max"    : 0.4, "pitch_max"      : 0.4,
            "height_max"  : 0.2,
            "lin_vel_max" : 1.0, "ang_vel_max"    : 3.5
        },

        "gaits" : [
            {
                "name" : "walk",
                "swing_offsets" : [0.25, 0.75, 0.0, 0.5],
                "swing_duration" : 0.25,
            },
            {
                "name" : "trot",
                "swing_offsets" : [0.0, 0.5, 0.5, 0.0],
                "swing_duration" : 0.4,
            },
            {
                "name" : "pace",
                "swing_offsets" : [0.0, 0.5, 0.0, 0.5],
                "swing_duration" : 0.5,
            },
            {
                "name" : "bound",
                "swing_offsets" : [0.0, 0.0, 0.5, 0.5],
                "swing_duration" : 0.25,
            },
        ],

        "pd" : {
            "natural_frequency" : 300.0,
            "damping_ratio" : 1.0,
            "stance_kp" : [200, 200, 100],
            "stance_kd" : [2.0, 1.0, 0.5]
        },

        "swing_trajectory_sample_count" : 41,

        "swing" : {
            "height" : 0.04,
            "T_0_rel" : 0.2,
            "T_1_rel" : 0.8,
            "jerk_rel" : 1.0
        },

        "mpc" : {
            "debug_log" : False,
            "robot.f_range" : [0.0, 300.0],
            "robot.mu" : 0.6,
            "max_iter" : 100,
            "alpha"    : 0.0001,

            "Q_weights": [
                0.25, 6.5, 10.0,  # roll pitch yaw 
                40.0, 40.0, 50.0,  # x y z
                0.0,  0.0, 0.3,   # roll- pitch- yaw- velocity
                2.0,  2.0, 0.1,   # x- y- z- velocity
                0.0 # g (gravity state) - constant
            ]
        },

        "sim" : {
            "start_speed" : args.s,
            "start_paused" : args.p,
            "model_path" : "config/pluto.mjcf.xml",
    
            "initial_positions": [
                (-1.0 if leg_i % 2 and joint_i == 0 else 1.0) * initial_leg_state[joint_i]
                for leg_i in range(4) for joint_i in range(3)
            ],
    
            # control loop simulation
            "dt" : 0.0001,

            "steps" : {
                "history_save_period" : 20,
                "physics_frame_basis" : 100,
                "click_frame_basis" : 100,

                # with delay
                # "imu_period" : 100,
                # "imu_delay" : 10,

                # "motor_feedback_delay" : 20,
                # "control_frame_delay" : 4,
                # "motor_command_delay" : 20,
                # "motor_loop_period" : 100,

                # "mpc_loop_period" : 100,
                # "mpc_base_delay" : 5,
                # "mpc_iteration_delay" : 10,

                # without delay
                "imu_period" : 100,
                "imu_delay" : 0,

                "motor_feedback_delay" : 0,
                "control_frame_delay" : 0,
                "motor_command_delay" : 0,
                "motor_loop_period" : 50,

                "mpc_loop_period" : 100,
                "mpc_base_delay" : 0,
                "mpc_iteration_delay" : 0, 
            },

            "timing_measure_duration" : 0.2,
        }        
    })

if __name__ == '__main__':
    main()