from pathlib import Path
import sys, os, shutil

build_type = "debug" if "-debug" in sys.argv else "release"
ctrl_type = "torque" if "-mpc" in sys.argv else "position"
    
sys.path.append(str(Path(__file__).resolve().parent.parent / "build" / build_type))

import pluto

def main():

    MUJOCO_PATH = "config/pluto.mjcf.xml"

    with open(MUJOCO_PATH, "r") as f_src:
        os.makedirs("build/config", exist_ok=True)
        with open("build/"+MUJOCO_PATH, "w") as f_dst:
            f_dst.write(f_src.read().replace("</mujoco>", "  <include file=\""+ctrl_type+"_actuators.mjcf.xml\"/>\n</mujoco>"))
            shutil.copy("config/"+ctrl_type+"_actuators.mjcf.xml", "build/config/"+ctrl_type+"_actuators.mjcf.xml")

    initial_leg_state = [0.2, 0.5, -1.0]

    pluto.run_sim({
        "load_description_from_file" : False,
        "description_path" : "",
        "ros.description_wait_tries" : 3,

        "joint_names" : [
            "FL_hip_joint", "FL_shoulder_joint", "FL_knee_joint",
            "FR_hip_joint", "FR_shoulder_joint", "FR_knee_joint",
            "BL_hip_joint", "BL_shoulder_joint", "BL_knee_joint",
            "BR_hip_joint", "BR_shoulder_joint", "BR_knee_joint",
        ],

        "foot_link_names" : ["FL_paw_link", "FR_paw_link", "BL_paw_link", "BR_paw_link"],

        "base_stance_position" : [0.15, 0.13],

        "planned_robot_trajectory.dt": 0.03,
        "planned_robot_trajectory.length": 12,

        "initial_cmd_height" : 0.18,

        "cmd_bounds" :
        {
            "roll_max"    : 0.4, "pitch_max"      : 0.4,
            "height_max"  : 0.2,
            "lin_vel_max" : 0.2, "ang_vel_max"    : 0.4
        },

        "swing_trajectory_sample_count" : 21,

        "swing" : {
            "height" : 0.04,
            "T_0_rel" : 0.2,
            "T_1_rel" : 0.8,
            "jerk_rel" : 1.0
        },

        "mpc" : 
        {
            "debug_log" : False,
            "robot.f_range" : [0.0, 300.0],
            "robot.mu" : 0.6,
            "max_iter" : 100,
            "alpha"    : 0.0001,

            "Q_weights": [
                0.25, 6.5, 10.0,  # roll pitch yaw 
                2.0,  2.0, 50.0,  # x y z
                0.0,  0.0, 0.3,   # roll- pitch- yaw- velocity
                0.2,  0.2, 0.1,   # x- y- z- velocity
                0.0 # g (gravity state) - constant
            ]
        },

        "sim" : 
        {
            "start_paused" : True if "-p" in sys.argv else False,
            "model_path" : "build/"+MUJOCO_PATH,
            "actuators" : [
                "FL_hip_motor", "FL_shoulder_motor", "FL_knee_motor",
                "FR_hip_motor", "FR_shoulder_motor", "FR_knee_motor",
                "BL_hip_motor", "BL_shoulder_motor", "BL_knee_motor",
                "BR_hip_motor", "BR_shoulder_motor", "BR_knee_motor",
            ],
    
            "initial_positions": [
                (-1.0 if leg_i % 2 and joint_i == 0 else 1.0) * initial_leg_state[joint_i]
                for leg_i in range(4) for joint_i in range(3)
            ],
    
            # control loop simulation
            "imu_frequency" : 100.0,
            "dt" : 0.0001,
            "mpc_rate" : 10,

            "steps.read_to_write" : 10,
            "steps.post_write" : 10,
            "steps.per_frame" : 50,
            "steps.per_click" : 20
        }        
    })

if __name__ == '__main__':
    main()