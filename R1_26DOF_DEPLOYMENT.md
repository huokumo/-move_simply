# R1 26DOF MuJoCo Deployment

This project uses the official Unitree R1 26DOF IDL layout.

## Model contract

- `unitree_robots/r1/R1_C++.xml` has 26 simulated actuators.
- The DDS motor slots are sparse and map to `0..13, 15..19, 22..26, 29..30`.
- `29` is `HEAD_PITCH`; `30` is `HEAD_YAW`.
- The ankle command mode is initialized to `PR` (`mode_pr = 0`).
- The bridge publishes `rt/lowstate` with CRC and consumes `rt/lowcmd` at the official R1 slot indices.

## Build

```bash
cd ~/unitree_mujoco/simulate
mkdir -p build
cd build
cmake ..
make -j2
```

The host needs `unitree_sdk2` installed under `/opt/unitree_robotics` and a MuJoCo symlink at `simulate/mujoco`.

## Run R1 simulation

Use a DDS domain that is different from any powered-on real robot:

```bash
cd ~/unitree_mujoco/simulate
./build/unitree_mujoco -r r1 -s scene.xml -i 1 -n lo
```

The simulator is a low-level interface test. A real R1 must remain in a safe state and under the official Unitree startup procedure before any hardware command is sent.

## Sim-to-real checks

1. Subscribe to `rt/lowstate` and verify `mode_machine == 1`.
2. Verify the simulated `HEAD_PITCH` and `HEAD_YAW` states change at slots `29` and `30`.
3. Verify the command CRC and `mode_pr` handling with the official `unitree_sdk2` example.
4. Keep perception and obstacle avoidance outside the low-level bridge. Their final real-robot output should be `LocoClient` velocity commands (`vx`, `vy`, `vyaw`) after the safety checks are complete.
