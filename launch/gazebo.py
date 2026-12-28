import pathlib, os, threading, subprocess

pathlib.Path("build/config/pluto.sdf").parent.mkdir(parents=True, exist_ok=True)
with open("build/config/pluto.sdf", "w") as f:
    subprocess.run(["xacro", "config/pluto.sdf.xacro"], stdout=f, check=True)

def run_gazebo():
    subprocess.run(["gz", "sim", "-g"])

gazebo_thread = threading.Thread(target=run_gazebo, daemon=True)
gazebo_thread.start()

try:
    subprocess.run([
    "env", f"GZ_SIM_SYSTEM_PLUGIN_PATH={os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}:{str(pathlib.Path(__file__).resolve().parent.parent / "build" / "release" / "bin")}",
    "gz", "sim", "-s", "build/config/pluto.sdf"
])

except KeyboardInterrupt:
    pass

gazebo_thread.join()


