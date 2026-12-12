from pathlib import Path
import sys, os, shutil

build_type = "debug" if "-debug" in sys.argv else "release"
ctrl_type = "torque" if "-mpc" in sys.argv else "position"
    
sys.path.append(str(Path(__file__).resolve().parent.parent / "build" / build_type))

import pluto

def main():

    MUJOCO_PATH = "config/pluto_mujoco.xml"

    with open(MUJOCO_PATH, "r") as f_src:
        os.makedirs("build/config", exist_ok=True)
        with open("build/"+MUJOCO_PATH, "w") as f_dst:
            f_dst.write(f_src.read().replace("</mujoco>", "  <include file=\"mujoco_"+ctrl_type+"_actuators.xml\"/>\n</mujoco>"))
            shutil.copy("config/mujoco_"+ctrl_type+"_actuators.xml", "build/config/mujoco_"+ctrl_type+"_actuators.xml")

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

        "base_foot_offsets" : [0.15, 0.13, 0.17],

        "sim": 
        {
            "model_path" : "build/"+MUJOCO_PATH,
            "actuators" : [
                "FL_motor", "FL_leg_motor", "FL_foot_motor",
                "FR_motor", "FR_leg_motor", "FR_foot_motor",
                "BL_motor", "BL_leg_motor", "BL_foot_motor",
                "BR_motor", "BR_leg_motor", "BR_foot_motor"
            ],
    
            "initial_positions": [
                (-1.0 if leg_i % 2 and joint_i == 0 else 1.0) * initial_leg_state[joint_i]
                for leg_i in range(4) for joint_i in range(3)
            ],
    
            # control loop simulation
            "imu_frequency" : 100.0,
            "dt" : 0.0005,
            "steps.read_to_write" : 10,
            "steps.post_write" : 10,
            "steps.mpc_delay" : 8,
        }        
    })

if __name__ == '__main__':
    main()