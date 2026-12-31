# Rotary Inverted Pendulum: Energy Swing-Up and LQR Balance in ROS 2

A controller that swings a hanging pendulum up and balances it, in Gazebo simulation. A motor turns the horizontal arm. The pendulum at its end has no motor of its own (a Furuta-type pendulum).

| Swing-up and balance in Gazebo | The mechanism |
|:---:|:---:|
| <img src="docs/swingup_gazebo.gif" width="520" alt="The pendulum swings up and balances in Gazebo"> | <img src="docs/pendulum_cad.png" width="220" alt="CAD model of the rotary inverted pendulum"> |

*One recording from the final course presentation (FRA 502, FIBO, KMUTT, 2025), played at 2× speed. The controller passes the top several times before it catches the pendulum and holds it upright.*

**Jump to:** [Method](#method) · [Structure](#structure) · [Run it](#run-it) · [References](#references)

## In short

- **Problem:** one motor has to control two joints. Balancing needs a linear controller near the top, but getting there from hanging needs a nonlinear one.
- **Method:** add energy until the pendulum nears the top, then switch to LQR. If it falls too far, swing up again.
- **Result:** swing-up took 15.5, 4.3 and 10.2 s in three simulated trials (mean 10.0 s).
- **Limits:** simulation only, and three trials are too few to say how reliable the swing-up is. Balance error and disturbance rejection were not logged.

## Method

```mermaid
flowchart LR
    subgraph GZ["Gazebo, ros2_control"]
        M["Arm motor and<br/>free pendulum"]
    end
    subgraph CN["Controller node, 100 Hz"]
        direction LR
        S["Angles, velocities<br/>and energy"] --> SW{"Near the top<br/>and slow?"}
        SW -->|"no"| EN["Energy swing-up<br/>up to 10 Nm"]
        SW -->|"yes"| LQ["LQR state feedback<br/>up to 5 Nm"]
    end
    M -->|"/joint_states"| S
    EN -->|"/effort_controller/commands"| M
    LQ -->|"/effort_controller/commands"| M
    SW -.->|"/controller_mode"| T["Terminal"]
```

The controller switches between two modes:

```mermaid
stateDiagram-v2
    direction LR
    [*] --> SwingUp: 5 Nm kick for 0.2 s
    SwingUp --> Stabilize: within 0.2 rad of the top and slower than 2 rad/s, for 0.05 s
    Stabilize --> SwingUp: more than 0.7 rad from the top
```

<details>
<summary><b>Equations and gains</b></summary>

θ is the arm angle and α the pendulum angle, with α = 0 hanging and α = π upright.

**Swing-up.** The torque adds energy in phase with the pendulum's motion, and fades out as the energy passes 90% of the target:

```python
u_energy  = pump_sign * energy_gain * (E_desired - E_current) * alpha_dot * cos(alpha) * regulation_factor
u_damping = -damping_gain * theta_dot
tau = u_energy + u_damping          # limited to 10 Nm
```

**Balance.** LQR on the error from upright. The arm angle at the moment of the switch becomes the arm's setpoint, so the arm does not drift:

```python
x_error = [theta - theta_setpoint, alpha - pi, theta_dot, alpha_dot]   # angles wrapped to [-pi, pi]
tau = -K @ x_error                  # limited to 5 Nm
```

| Parameter | Value |
|---|---|
| LQR gains K (θ, α, θ̇, α̇) | 2.400, 9.243, 0.961, −0.447 |
| Energy gain, damping gain | 5.0, 0.11 |
| Control rate | 100 Hz |

The controller uses the values written in [`single_pendulum_swingup_controller.py`](src/single_inverted_pendulum/scripts/single_pendulum_swingup_controller.py). It does not read `config/single_pendulum_swingup_params.yaml`, whose values differ slightly, so editing that file has no effect.

</details>

<details>
<summary><b>What was not measured</b></summary>

The swing-up times come from the final course presentation, and the gains used in those trials were not recorded. This repository has no logged measurements of balance error or disturbance rejection. The disturbance test is built in but set to zero torque by default.

</details>

## Structure

| Package | What it holds |
|---|---|
| [`single_inverted_pendulum`](src/single_inverted_pendulum) | The controller node: swing-up, LQR, mode switching and the optional disturbance |
| [`single_inverted_pendulum_description`](src/single_inverted_pendulum_description) | Robot model (URDF/xacro), meshes and the ros2_control interface |
| [`single_inverted_pendulum_simulation`](src/single_inverted_pendulum_simulation) | Gazebo world, launch file and effort controller setup |

<details>
<summary><b>ROS 2 topics</b></summary>

| Topic | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | Gazebo to controller: arm and pendulum angles and velocities |
| `/effort_controller/commands` | `std_msgs/Float64MultiArray` | Controller to Gazebo: arm torque (the pendulum's entry stays at 0) |
| `/controller_mode` | `std_msgs/String` | Controller to terminal: the current mode |

</details>

## Run it

Needs Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress.

```bash
git clone https://github.com/BhumipatNgamphueak/rotary-inverted-pendulum-ros2.git
cd rotary-inverted-pendulum-ros2
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

```bash
# Terminal 1: simulation
ros2 launch single_inverted_pendulum_simulation simulation_single_launch.py

# Terminal 2: controller, 5 to 7 seconds later (the effort controller loads after about 5 s)
source install/setup.bash
ros2 launch single_inverted_pendulum swingup_controller.launch.py

# Terminal 3: watch the mode change
ros2 topic echo /controller_mode
```

<details>
<summary><b>Install the ROS 2 packages by hand</b></summary>

```bash
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep python3-numpy
sudo apt install -y ros-humble-ros-gz-sim ros-humble-ros-gz-bridge ros-humble-gazebo-ros ros-humble-gazebo-ros2-control
sudo apt install -y ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-controller-manager
sudo apt install -y ros-humble-joint-state-broadcaster ros-humble-effort-controllers
sudo apt install -y ros-humble-xacro ros-humble-urdf ros-humble-robot-state-publisher ros-humble-rviz2
sudo apt install -y ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui
```

To add the ROS 2 package source first, follow the [ROS 2 Humble installation guide](https://docs.ros.org/en/humble/Installation.html).

</details>

<details>
<summary><b>Gazebo cannot find the mesh files</b></summary>

If Gazebo reports `Unable to find file with URI [model://single_inverted_pendulum_description/meshes/...]`, rebuild the two packages and source the workspace again. The launch file sets `GZ_SIM_RESOURCE_PATH` for you.

```bash
colcon build --packages-select single_inverted_pendulum_simulation single_inverted_pendulum_description
source install/setup.bash
```

</details>

## References

1. K. J. Åström, K. Furuta. [Swinging Up a Pendulum by Energy Control](https://doi.org/10.1016/S0005-1098(99)00140-5). Automatica 36(2), 2000. The idea behind the swing-up controller.
2. K. Furuta, M. Yamakita, S. Kobayashi. [Swing-up Control of Inverted Pendulum Using Pseudo-State Feedback](https://cir.nii.ac.jp/crid/1572824501094252160). 1992. Early work on this type of rotary pendulum.

**Software:** [ROS 2 Humble](https://docs.ros.org/en/humble/), [Gazebo](https://gazebosim.org) and [ros2_control](https://control.ros.org).
