# mpc_crazyflie

The `mpc_ws` is a ROS2 Humble workspace that contains a Python package called `mpctraj`. This tutorial assumes you already have Crazyswarm2 (framework communicating your files with the Crazyflie firmware) and [CFlib](https://github.com/bitcraze/crazyflie-lib-python). In our case, `cffly_ws` contains all the necessary files, and this tutorial will only show how to navigate them.
### First time setup

The MPC controller uses [Acados](https://docs.acados.org/) + [CasADI](https://web.casadi.org/). The former solves the MPC optimization problem and uses the latter to pose the problem symbolically. Refer to their corresponding install documentation to set them up in your computer.

- Acados should be a directory located outside the workspace, to be built.
- CasADI should be a python library installable with pip.

### Crazyswarm2

There are three `crazyflie_server.py` files, one corresponding to each of the available backends. There are three possible backends such that there are three server files. The relevant ones for this tutorial correspond to the simulator and CFlib backends. The server files are primarily responsible for receiving the setpoints and sending them to the corresponding backend.

The MPC controller sends RPYT setpoints. The Crazyswarm2 function that allows this, `cmd_vel()`, was commented out in our version. However, a custom implementation was created following the GitHub issue [246](http://github.com/IMRCLab/crazyswarm2/issues/246). Note: Here it is referred always as `cmd_vel()`, but it might go by different names, such as `cmd_vel_legacy_changed()` or `cmdVel()`. This is just a matter of convention. It is important to keep in mind, however, since changing the function name at some place implies having to change it elsewhere.

**Simulator backend:**

- The location of the relevant files is
  `cffly_ws/src/ASIG-Fly/crazyswarm2/crazyswarm2/crazyflie_sim/crazyflie_sim`
  where you can find the server file and the backend file (`crazyflie_sitl.py`).
- Note: in the server file, the `cmd_vel()` function receives the setpoints through the corresponding ROS2 topic, and then calls the `cmd_vel()` function from the SITL file. In is in the SITL file where the setpoints are sent to the simulator.
- The Crazyswarm2 simulator is a simple second order simulator which is extremely forgiving. The controller working in the simulator should only verify that all the communications are in place, not that the controller will transfer to real life.
- The relevant config files can be found within the config directory of `mpctraj`. In theory, there should be no need to modify them.

**CFlib backend:**

- The location of the server file is
  `/crazyswarm2/crazyflie/scripts`
- This file works in the same way as for the sim backend. This time, the setpoints are sent to the so-called "commander", which is the firmware controller as referenced by CFlib.
- The location of the config file is
  `/crazyswarm2/crazyflie/config`
  where you can find the following relevant files:
  - `crazyflies.yaml`: here you can change the address of the drone you use, what variables you want the firmware to log (which creates a ROS2 topic from which you can subscribe to), and the firmware parameters such as what estimator you want or which controller.
    - To find the drone address, you can use `cfclient`, connect the drone via the micro-USB to the laptop, and connect it. Once that is done, click on Connect (left-upward side of the screen), Configure 2.x, and the corresponding address should be in the Radio address box.
  - `motion_capture.yaml`: here you can change the MoCap address/hostname.
  - The two other config files should not be necessary to modify.

### MPC package

This package contains the following relevant files:

- **crazyflie_simplified_model.py:**
  - This file contains the drone's simplified dynamics model, used by the MPC controller for prediction. Given that the MPC is a positional controller (it feeds RPYT setpoints to an inner-attitude controller), the rotational dynamics dynamics are approximated by a first-order response (controlled by the attitude time constant Tau), i.e. how fast the drone responds to the RPYT setpoints. It is written using CasADI.
  - Possible future work:
    - Extend the translational dynamics to include the drag matrix.
    - Extend the rotational dynamics to a higher-order response.
  - Performance of the MPC controller is heavily reliant on this file, particularly on the mass. Always weigh the drone if changes in the payload have been made, and update the mass parameter.

- **fscontroller.py:**
  - This file contains a full-state high level controller using the `cmdFullState()` function from Crazyswarm2, which takes as inputs desired position, velocity, acceleration, yaw and angular velocity.
  - There are two high-level controllers to use (selected in the Crazyswarm2 config file):
    - [Mellinger controller](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/controllers/#mellinger-controller)
    - [PID controller](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/controllers/#cascaded-pid-controller)
    - These high level controllers are also the available controllers for the inner-attitude controllers that take the MPC setpoints.
  - After the relevant commands, to run this file:
    `ros2 run mpctraj traj_fs`

- **mpc.py:**
  - This file contains the Model Predictive Controller (MPC) for trajectory tracking, implemented using acados and the simplified drone dynamics defined in `crazyflie_simplified_model.py`. The controller runs at 100 Hz, using motion capture measurements for position and orientation, and estimates velocity through finite differences (with the onboard Kalman filter estimate as fallback).
  - The main MPC parameters to consider are:
    - **Prediction horizon:** 1.5 s, divided into 50 discretization steps. These parameters can be modified in the `main()` function.
    - **Weight matrices:** The state weighting matrix is `Q = diag([12, 12, 12, 3, 3, 9, 0, 0, 1])`, corresponding to position, velocity and orientation. The input weighting matrix is `R = diag([2, 2, 2, 5])`, corresponding to roll, pitch, yaw rate and thrust. These matrices determine the relative importance of tracking errors and control effort.
    - **Constraints:** Maximum roll and pitch angles of ±25°, yaw rate of ±10°/s, and thrust between 0 and 0.56 N. Additional constraints are imposed on position, velocity and orientation.
    - **Solver:** Sequential Quadratic Programming (SQP), using HPIPM as the QP solver, Gauss-Newton Hessian approximation and explicit Runge-Kutta integration.
  - The controller generates reference states from a polynomial trajectory (`data/polynomials/<trajectory_polynomial>.csv`), including automatic takeoff, trajectory tracking at a fixed height of 0.5 m, and landing. The optimized RPYT commands are sent to the drone through `cmdVel()`, with thrust converted to PWM using a linear approximation.
  - Performance is particularly sensitive to the prediction horizon, weight matrices and constraints. These should be tuned according to the desired tracking accuracy and control aggressiveness.
  - After the relevant commands, to run this file:
    `ros2 run mpctraj traj_mpc`

- **mpc_sim.py:**
  - This file contains the simulation version of MPC implemented in `mpc.py`. The controller runs at 25 Hz, obtaining position and orientation from ROS 2 TF transforms and estimating velocity through finite differences.
  - The main differences from `mpc.py` are the control frequency, prediction horizon, attitude constraints, state estimation and thrust conversion. These parameters can be adjusted to evaluate controller performance in simulation before deployment on the physical drone.
  - After the relevant commands, to run this file:
    `ros2 run mpctraj traj_mpc_sim`

- **pwm_sweep.py:**
  - This file is used to calibrate the relationship between PWM commands and the thrust generated by the Crazyflie motors. The drone is placed on a scale, and different PWM values are applied to measure the corresponding weight difference, which can then be used to estimate thrust.
  - The main parameters to consider are:
    - **Command rate:** 50 Hz, ensuring commands are continuously sent to prevent the Crazyflie watchdog from stopping the motors.
    - **Dwell time:** 6 seconds per PWM value, allowing the scale readings to stabilize.
    - **PWM range:** From 10,000 to 60,000, in increments of 5,000. These values can be modified through `calibration_values`.
  - The script applies each PWM value using `cmdVel()` while keeping roll, pitch and yaw rate at zero. The measured thrust values can then be used to obtain a PWM-to-thrust conversion through curve fitting, which is required by the MPC controller.
  - **Note:** Thrust measurements must be recorded manually.
  - After the relevant commands, to run this file:
    `ros2 run mpctraj pwm_sweep`

- **pwm_thrust_fit.ipynb:**
  - This notebook is used to obtain a linear approximation between PWM commands and the thrust generated by the Crazyflie motors, using experimental measurements collected from the PWM sweep.
  - The linear approximation provides a simple thrust-to-PWM conversion for the MPC controller. If the drone's motors, propellers or thrust characteristics change, the calibration should be repeated and the coefficients updated in `mpc.py`.

### Hardware

The controller runs off-board on a laptop, communicating with the Crazyflie 2.1 through a Crazyradio USB dongle using ROS2 and Crazyswarm2. The pose of the drone is obtained through the MoCap system. It consists of eight Qualisys Miqus 3 cameras, providing high-frequency position and orientation measurements at 100 Hz. For the MoCap to measure the pose, the drone requires a number of reflective tags attached to it. For orientation to be measurable, the tags must be arranged asymmetrically. The measurements are fused with onboard IMU data (accelerometers and gyroscopes) by the Crazyflie's EKF to estimate the drone's state. The drone also has a frame mounted on it, to protect he propellers. The total payload of the drone was 8g (less than the recommended maximum payload of 15g), thus the drone's mass totalling to ~35g.

### Thrust calibration

The MPC outputs thrust in Newtons, whereas the Crazyflie firmware receives dimensionless PWM commands through `cmdVel()`. A calibration experiment was performed to establish the relationship between these two quantities. The drone was fixed on top of a water bottle placed on a digital scale, such that the upward thrust generated by the propellers reduced the apparent weight measured by the scale. The bottle was chosen to prevent the airflow from the propellers from directly hitting the scale platform, which would interfere with the measurements. This setup follows from the linked Bitcraze [article](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/pwm-to-thrust/).

A sequence of PWM commands was applied using `pwm_sweep.py`, and the corresponding thrust was obtained from the difference in scale readings. The measurements were recorded manually and used to obtain a linear fit between PWM and thrust in grams using `pwm_thrust_fit.ipynb`. One the fit is obtained, the inverse of this linear relationship is used in `mpc.py` to convert the MPC thrust output from Newtons to PWM commands before sending them to the firmware.
  - The calibration should be repeated if the motors, propellers, or other relevant hardware characteristics change (which may significantly affect thrust actuation), for a higher chance of successful Sim2Real transfer.
  - The improvised thrust stand may introduce measurement errors due to vibrations or small movements of the drone.
  - At low PWM values, the motors exhibit a deadband where little or no thrust is generated. This behavior is not captured by the linear approximation.

### Run the scripts

To run the drone in the Crazyswarm2 simulator:

**Terminal 1:**

```bash
source ros2 humble
cd mpc_ws
source install/setup.bash
export PYTHONPATH=/<parent_folder_containing_firmware>/crazyflie-firmware/build:$PYTHONPATH
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$ACADOS_SOURCE_DIR/lib/
ros2 launch mpctraj launch.py script:=traj_mpc_sim backend:=sim
```

If everything runs smoothly, you should see Rviz2 opening up with the drone centered at the origin (represented as simply it's coordinate axes). Then the drone should start moving according to the trajectory specified.

To run the drone in real life:

**Terminal 1:**

```bash
source ros2 humble
source install/setup.bash
ros2 launch crazyflie launch.py backend:=cflib
```

This should open Rviz2, with the drone placed where you placed it in the lab, and you should see a few messages verifying successful connection.

**Terminal 2:**

```bash
source ros2 humble
cd mpc_ws
source install/setup.bash
export PYTHONPATH=/<parent_folder_containing_firmware>/crazyflie-firmware/build:$PYTHONPATH
export ACADOS_SOURCE_DIR=/<parent_folder_containing_acados>/acados
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$ACADOS_SOURCE_DIR/lib
export PYTHONPATH=$PYTHONPATH:$ACADOS_SOURCE_DIR/interfaces/acados_template
ros2 run mpctraj traj_mpc
```
Code has been adapted from [here](https://github.com/llanesc/crazyflie_mpc). 
