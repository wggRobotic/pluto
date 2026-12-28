import pathlib, os, threading, subprocess, argparse

parser = argparse.ArgumentParser()
parser.add_argument("-d", "-debug", action="store_true")
parser.add_argument("-p", "-pause", action="store_true")
args = parser.parse_args()
    

pathlib.Path("build/config/pluto.sdf").parent.mkdir(parents=True, exist_ok=True)
with open("build/config/pluto.sdf", "w") as f:
    subprocess.run(["xacro", "config/pluto.sdf.xacro"], stdout=f, check=True)

def run_gazebo():
    subprocess.run(["gz", "sim", "-g"])

gazebo_thread = threading.Thread(target=run_gazebo, daemon=True)
gazebo_thread.start()

try:
    subprocess.run(
        ["env", f"GZ_SIM_SYSTEM_PLUGIN_PATH={os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}:{str(pathlib.Path(__file__).resolve().parent.parent / 'build' / ('debug' if args.d else 'release') / 'bin')}"] +
        ["gz", "sim"] + ([] if args.p else ["-r"]) + ["-s", "build/config/pluto.sdf"]
    )

except KeyboardInterrupt:
    pass

gazebo_thread.join()


