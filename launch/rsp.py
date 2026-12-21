import subprocess

def main():
    robot_description = subprocess.check_output(['xacro', 'config/pluto.urdf.xacro'], text=True)

    try:
        subprocess.run(['./build/release/bin/rsp', '--ros-args', '-p', f'robot_description:={robot_description}'])
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()