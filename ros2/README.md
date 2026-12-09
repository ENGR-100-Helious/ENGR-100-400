# ROS 2 package and Windows handoff

`helious_robot/` is an `ament_python` package. Commit the package source,
`package.xml`, `setup.py`, `setup.cfg`, `resource/helious_robot`, and
`helious_robot/__init__.py`. `colcon build` creates `build/`, `install/`, and
`log/` on the machine where it runs; those directories are ignored by Git.

On the Windows computer, open the command prompt configured for your installed
ROS 2 distribution and its Python interpreter. Put a checkout of the
`feature/ros2-package` branch under your workspace's `src` directory, then
run these commands from the workspace root:

```bat
python -m pip install -r src\ENGR-100-400\ros2\helious_robot\requirements.txt
colcon list
colcon build --packages-select helious_robot --merge-install
call install\local_setup.bat
ros2 pkg executables helious_robot
```

The checkout directory name in the first command can differ; adjust that path
accordingly. Source the installed ROS 2 environment before building. Use the
same Python environment for ROS 2 and the packages in `requirements.txt`.
`colcon list` should find `helious_robot` before you build. The two installed
executables are `motion_control` and `robot_arm`. Running either node requires
the rover's ESP32s to be reachable; building the package does not.

No Mac virtual environment, firmware binary, or previous workspace build
directory needs to be copied to Windows. The package license remains `TODO`
until the team chooses a license for the repository.
