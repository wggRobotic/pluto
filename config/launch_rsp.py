import subprocess, signal, os

def main():
    robot_description = subprocess.check_output(['xacro', 'config/pluto.urdf.xacro'], text=True)

    try:
        subprocess.run([
            'ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
            '--ros-args', '-p', f'robot_description:={robot_description}'
        ])
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()