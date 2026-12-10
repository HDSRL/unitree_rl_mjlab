# Two-G1 simulation: quick reference

Two G1s in one MuJoCo scene, each controlled by its own unchanged `g1_ctrl`, over
the same DDS topics it uses on the real robot. This is the base for the two-robot
payload carrying and the distributed MPC. The single-robot simulator
(`unitree_mujoco`) is untouched; everything here is additive.

## How it fits together

```
                         unitree_mujoco_multi  (one process: physics + viewer + gamepad)
                          |  MultiRobotIO: PD torques in, sensors out, both robots
                          |  SharedGamepad: one gamepad -> both slots (same command)
                          v
              shared memory /multi_g1_sim_data_ipc_v5 (IPC_sim_structs_multi_g1.hpp)
                 slot 0 (robot A)                     slot 1 (robot B)
                    |                                    |
   netns g1a:  g1_shm_bridge 0 lo         netns g1b:  g1_shm_bridge 1 lo
                    |  DDS rt/lowstate, rt/lowcmd,       |
                    |  rt/wirelesscontroller             |
               g1_ctrl --network lo                 g1_ctrl --network lo
```

Each robot gets its own Linux network namespace, so both can use the default topic
names without hearing each other. On hardware, each real robot replaces its
simulator + bridge pair, and `g1_ctrl` sees the same DDS topics either way.

## Which file replaces what

| Single robot | Two robots | What changed |
|---|---|---|
| `simulate/src/main.cc` | `simulate/src/main_multi.cc` | Same physics and viewer; steps both robots, one elastic band per robot |
| `unitree_sdk2_bridge.h`: `d->ctrl` from LowCmd, `d->sensordata` to LowState | `simulate/src/multi_robot_io.h`: `MultiRobotIO` | Same PD law and sensors, for two robots found by name prefix (`a_`, `b_`) |
| `unitree_sdk2_bridge.h`: joystick | `multi_robot_io.h`: `SharedGamepad` | One gamepad to both robots, identical command (same heading, so no mirroring) |
| `unitree_sdk2_bridge.h`: DDS publish / subscribe | `simulate/src/g1_shm_bridge.cc` | Separate program, one per robot, each in its own network namespace |
| (none) | `simulate/src/IPC_sim_structs_multi_g1.hpp` | The link between the two halves above. In `main.cc` both halves shared `mjData` in one process; now they are separate processes, so they need shared memory |
| `simulate/config.yaml` | `simulate/config_multi.yaml` | Only `robot_scene` differs |
| `src/assets/robots/unitree_g1/xmls/scene_g1_27dof.xml` | `.../xmls/scene_two_g1_27dof.xml` | Includes the single scene twice with prefixes `a_` / `b_`; side by side, B 1.2 m to the left of A (+y), same heading |
| `g1_ctrl` | `g1_ctrl` (unchanged) | Run twice, one per namespace |

In short: the old `G1Bridge` was split into a MuJoCo half (`multi_robot_io.h`) and
a DDS half (`g1_shm_bridge.cc`), with shared memory between them.

The shared memory here is **sim only** (it stands in for the robots' hardware).
The hardware-relevant coordination (poses, MPC commands, one e-stop for all robots)
will live in a separate block, `/multi_g1_shared_data_ipc`, outside the simulator.

## Layout: side by side, same heading

Chosen over "facing each other" for the first tests:
- Same command to both robots, no sign flips: any difference between them is a
  robot or policy difference.
- Matches the single-robot tests already run in sim and on hardware.
- Moving the pair along x is forward walking for both (v2.5: 93% of command at
  0.8 m/s, but only 72% backward, which a facing layout would force on one robot).

To switch to facing later: in the scene, `<frame name="robot_b" pos="1.2 0 0" euler="0 0 180">`
(degrees: this file has no `<compiler angle="radian">`, and the included scene's
setting does not carry over), and in `SharedGamepad::update()` negate `lx`, `ly`
for robot B.

## Build

```bash
cd simulate/build
cmake ..
make -j16          # builds unitree_mujoco, unitree_mujoco_multi, g1_shm_bridge
```

## Run (start order)

The namespace script and the exact commands are still to be written; the order is:

1. Create the namespaces `g1a`, `g1b` (loopback up, multicast on, which DDS needs).
2. `./unitree_mujoco_multi` as a normal user. It creates the shared memory.
3. One bridge per namespace:
   `sudo ip netns exec g1a sudo -u $USER ./g1_shm_bridge 0 lo`, the same for `g1b` with `1`.
4. One `g1_ctrl --network lo` per namespace.
5. Both robots hang on their bands: FixStand, lower the bands (keys 7 / 8 act on
   both), then Velocity. Key 9 toggles both bands.

Start with the bands on: without them the robots fall before the first command
arrives, same as the single-robot simulator.

If the simulator is killed (Ctrl+C, crash), the shared memory stays in `/dev/shm`.
That is harmless: the next start removes it first.

## Tested so far

- `IPC_sim_structs_multi_g1.hpp`: two-process read/write test.
- `g1_shm_bridge`: shared memory <-> DDS, lowstate (q, tick, `mode_machine` 6) and
  remote sticks correct, 1 kHz loop.
- `unitree_mujoco_multi` (headless, a stand-in sending the FixStand pose and gains
  from `config.yaml` to both robots, bands on): max joint error 0.028 rad, tilt 3-4 deg,
  same for A and B; real-time rate.
- Not yet: the full chain with two `g1_ctrl`s walking.

## Notes

- **`.h` vs `.hpp`, `.cc` vs `.cpp`:** no difference to the compiler (`#include`
  pastes the file's text). It is naming convention only: `.h` comes from C, `.hpp`
  says "C++ only". Files follow the code they mirror: Unitree's `simulate/src` uses
  `.h` / `.cc`, the IPC header copies PayloadAware's `IPC_shared_structs_multi.hpp`.
- **Logs:** both `g1_ctrl`s write timestamped CSVs to the same folder; started in the
  same second, the names could collide.

## Next stage: carrying a box

`doc/coop_nmpc.md`: the advisor's cooperative NMPC on these two robots (scene
`scene_two_g1_coop.xml`, coordinator `g1_coop_nmpc`, FSM state `CoopNMPC`). The simulator now also
writes ground-truth poses (pelvises, torsos, palms, box) to the shared block (version 5, name `/multi_g1_sim_data_ipc_v5`), `sim_mocap` sends the torso and box poses as Mocap_Est UDP packets, and
`run_two_g1_sim.sh` passes its arguments on (`-s <scene>`).
