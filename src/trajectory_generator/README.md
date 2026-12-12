# trajectory_generator

ROS 2 Jazzy package for the FSR experimental stand. Generates piecewise-linear
position trajectories (metres, seconds) as waypoints and publishes a complete
`trajectory_msgs/msg/JointTrajectory` once per node run, on a manual request.
No feedback from force measurements is used.

## Structure

- `trajectory_generator/domain/config.py`: immutable scenario and validation.
- `trajectory_generator/domain/generator.py`: waypoint generation and interpolation.
- `trajectory_generator/ros/trajectory_generator_node.py`: ROS parameters,
  message conversion, publication and Trigger service.
- `test/`: domain tests, ROS conversion and communication tests, original ament
  style checks.
- `config/example.yaml`: demonstration parameters, not calibrated values.

## Build and tests

Merge `src/trajectory_generator/` into the repository of the same name, retaining
its existing `docker/` directory. From the repository root, using the existing
Compose service `course`:

```bash
docker compose -f docker/compose.yaml up -d --build
docker compose -f docker/compose.yaml exec course bash
```

If the image lacks dependencies, install them as root in the container (not as
the ordinary `ubuntu` user). For repeatable installations, later add any missing
packages to the repository Dockerfile. For example, from the host:

```bash
docker compose -f docker/compose.yaml exec -u root course bash -c 'apt-get update && apt-get install -y ros-jazzy-rclpy ros-jazzy-rcl-interfaces ros-jazzy-trajectory-msgs ros-jazzy-std-srvs ros-jazzy-ament-copyright ros-jazzy-ament-flake8 ros-jazzy-ament-pep257 python3-pytest'
```

Inside the container:

```bash
cd /workspace
source /opt/ros/jazzy/setup.bash
colcon build --packages-select trajectory_generator --symlink-install
source install/setup.bash
colcon test --packages-select trajectory_generator --event-handlers console_direct+
colcon test-result --verbose
```

To test the domain without ROS, from `src/trajectory_generator/`:

```bash
python3 -m pytest -v test/test_config.py test/test_generator.py
```

To explicitly test the node after sourcing the Jazzy environment and workspace:

```bash
cd /workspace/src/trajectory_generator
python3 -m pytest -v test/test_trajectory_generator_node.py
```

The ROS-specific test module is skipped when `rclpy` is not installed. Run it in
Jazzy and check that all 8 cases are executed, not skipped. The original
copyright test remains disabled pending the choice of project license and headers.

## Manual smoke test (no motor or MuJoCo required)

Use three terminals in the same container. In each, run
`cd /workspace; source /opt/ros/jazzy/setup.bash; source install/setup.bash`.

1. Start the generator on a test topic, isolated from the real controller:

   ```bash
   ros2 run trajectory_generator trajectory_generator_node --ros-args \
     --params-file src/trajectory_generator/config/example.yaml \
     -r /motor_command:=/cw3_demo_command
   ```

2. Start a test subscriber and wait until it is discovered:

   ```bash
   ros2 topic echo /cw3_demo_command trajectory_msgs/msg/JointTrajectory
   ```

3. Request a trajectory:

   ```bash
   ros2 service call /trajectory_generator/start_experiment std_srvs/srv/Trigger '{}'
   ```

   Expect `success: true` and a single message with `joint_names: [test_joint]`,
   positions 0, 0.005, 0.005, 0 m, and times 0, 1, 4, 5 s. A second service
   request should fail until the generator is restarted. Without a matched
   subscriber, the first request should fail and remain retryable.

## Contract with the future controller

- Default output: `/motor_command`, `trajectory_msgs/msg/JointTrajectory`.
- Trigger: `/trajectory_generator/start_experiment` (`std_srvs/srv/Trigger`).
- Positions only; use linear interpolation between waypoints, with relative
  times from the start. In the Jazzy standard joint trajectory controller,
  select the `spline` interpolation method and configure position commands;
  its input topic is `<controller_name>/joint_trajectory`, so remap as needed.
- `header.stamp` is zero (start on processing for the standard controller).
  Actual execution start must be recorded by the controller in simulation time.
- Use the actual prismatic joint name, initial position, safe position/velocity
  limits, a ready controller, synchronized recording and `use_sim_time` for the
  simulation as appropriate. Do not execute demonstration positions on hardware.
- A successful service reply means publication, not confirmed receipt,
  readiness, completion, or accurate position tracking. The subscriber count
  cannot distinguish a controller from a recorder. For now the operator is
  responsible for starting recording and checking readiness before requesting.
- The default ROS parameters are immutable at runtime; restart the node for a
  new scenario. For `direct`, `preload_position` is ignored and the preliminary
  durations must be zero. For `below` and `above`, supply an appropriate
  preload position and positive transition time. `delay` is only between cycles.
- Piecewise-linear trajectories have velocity discontinuities at phase
  boundaries; physical feasibility and force levels are not yet established.

## Verification status

The 60 domain cases were run in plain Python. ROS 2 Jazzy, ament linters,
`colcon`, and Docker are unavailable in the preparation environment. Therefore
ROS communication tests, ROS build and controller/MuJoCo integration remain
unverified. The project maintainer and license placeholders are retained from
its original metadata; select them before release.
