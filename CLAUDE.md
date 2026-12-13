# CLAUDE.md

## What this is

`talos-torque-control`: the Talos-specific layer (LAAS-CNRS robot "Pyrene") of the Stack-of-Tasks (SoT)
torque-control stack. It provides Python configuration files (gains, motor parameters, estimator and
controller configs) and `create_entities_utils_talos.py`, which wires dynamic-graph entities of
[sot-torque-control](https://github.com/stack-of-tasks/sot-torque-control) (inverse-dynamics / TSID
balance controller, control manager, estimators, trajectory generators) into a controller for Talos in
Gazebo (via `roscontrol_sot_talos`) or on the real robot. One small C++ library (`talos-common`).

This is N. Ramuzat's fork. The checked-out `master` (v1.0.1, May 2020, commit `14faafc`) is identical to
upstream `stack-of-tasks/talos-torque-control`. The work of the associated paper,
Ramuzat, Boria, Stasse, "Passive Inverse Dynamics Control Using a Global Energy Tank for
Torque-Controlled Humanoid Robots in Multi-Contact", IEEE RA-L 2022 (doi 10.1109/LRA.2022.3144767),
lives on the fork's branch `topic/task_energy` (script `script/sim_wrist_force.py`,
`main_sim_wrist_force.py`, doc `doc/forceEnergy.md`) together with the author's forks of
TSID (`topic/task_energy_contact`: `tsid::tasks::TaskEnergy`, `addEnergyTask`) and sot-torque-control
(`topic/task_contact_force_energy`: energy tank in `InverseDynamicsBalanceController`).

## Layout

- `CMakeLists.txt`, `cmake/` (jrl-cmakemodules submodule; its `git://` URL is dead), `package.xml`.
- `src/talos-common.cpp`, `include/sot/torque-control/talos-common.hh` - small helper library.
- `python/dynamic_graph/sot/torque_control/talos/` - configs (`*_conf.py`, `*_sim_conf.py`,
  `motors_parameters*.py`, `joint_pos_ctrl_gains*.py`), `create_entities_utils_talos.py` (graph builder,
  needs `sot_talos_balance`), `main_sim_com_{torque,vel}.py`, `main_ddp_talos.py`.
- `script/` - test launchers (`sim_com.py`, `test_ddp_sinu_effort.py`, `run_test_utils.py`) that send
  the `main_*.py` scripts to a running SoT through ROS (`dynamic_graph_bridge` run_command services).
- `doc/` - Doxygen pages: `installation.md`, `running.md` (Gazebo CoM sinusoid), `ddpRun.md`.

## Build / run (upstream)

Dependencies via robotpkg / ROS (sot-core, dynamic-graph-python, sot-torque-control, TSID, ...), then
`cmake -DCMAKE_INSTALL_PREFIX=... && make install`. Running needs PAL's Talos Gazebo simulation +
`roscontrol_sot_talos`, then `roslaunch talos_data talos_gazebo.launch start_half_sitting:=true`,
`roslaunch roscontrol_sot_talos sot_talos_controller_gazebo_effort.launch`, `python script/sim_com.py torque`.
The paper's force/energy scenario is interactive (press Enter between phases, delete the block in Gazebo).

## Docker (replication)

`Dockerfile` (Ubuntu 20.04 + ROS Noetic apt for pinocchio 3 / sot-core / dynamic-graph-python; from
source: Ramuzat's TSID fork, parametric-curves, ddp-actuator-solver, Ramuzat's sot-torque-control fork,
this checkout, example-robot-data for the Talos URDF). No Gazebo / PAL Talos simulation.

```bash
docker build --progress=plain -t osrr/noelieramuzat__talos-torque-control:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/noelieramuzat__talos-torque-control:demo
```

`docker/run_demo.sh`: (1) imports the installed talos-torque-control configs and instantiates the
sot-torque-control `InverseDynamicsBalanceController` (checks the energy commands `addTaskEnergy`,
`setEnergyTank`); (2) `docker/energy_tank_demo.py` runs the paper's TSID QP with `TaskEnergy` on Talos
(double support, CoM/waist/posture/left-hand tasks, hand reference step), integrating the QP
accelerations (no contact simulator), with and without the energy tank; prints tank energy, alpha/beta/
gamma, passivity-constraint check and `[demo] RESULT: PASS|FAIL`. CSVs go to `$DEMO_OUT` or a temp dir.
