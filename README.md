# SO-101 arm: forward kinematics and pick and place

Forward kinematics of the **SO-101** robot arm written from scratch (a chain of
homogeneous transforms), checked in **MuJoCo**, then used for a pick-and-place: in simulation and on the real
arm through [lerobot](https://github.com/huggingface/lerobot).

## Pick and place (simulation)

![SO-101 pick and place in MuJoCo](videos/so101_pick_and_place.gif)

Full video: [videos/so101_pick_and_place.mp4](videos/so101_pick_and_place.mp4). The red cube marks the pick
spot and the green cube the place spot, both computed with the forward kinematics.

## Forward kinematics check

![forward kinematics check in MuJoCo](videos/so101_forward_kinematics.gif)

Full video: [videos/so101_forward_kinematics.mp4](videos/so101_forward_kinematics.mp4). The red cylinder is drawn
where my forward kinematics says the gripper is, and it follows the simulated gripper. Checked numerically against
MuJoCo's own `gripperframe` over 6 random poses, the position agrees to within **5–9 mm**. The remaining
difference is most likely the exact tool point chosen for the last transform (`g_5t`).

## How it works

**Forward kinematics** ([`so101_forward_kinematics.py`](so101_forward_kinematics.py)). The tool pose is the
product of six 4×4 transforms, one per link:

```
g_wt = g_w1(shoulder_pan) · g_12(shoulder_lift) · g_23(elbow_flex) · g_34(wrist_flex) · g_45(wrist_roll) · g_5t
```

Each transform is a fixed offset (from the robot model) plus a fixed rotation (built from `Rx`, `Ry`, `Rz`),
followed by the joint's own rotation about its z axis. Joint angles are in degrees.
`get_forward_kinematics(joints)` returns the gripper's position (m) and orientation (3×3).

**Pick and place** ([`mojoco_forward_kinematics_PnP.py`](mojoco_forward_kinematics_PnP.py)). Six joint-space
waypoints, with the pick and place spots computed by forward kinematics:

| step | what the arm does |
|---|---|
| 1 | above the object, gripper open (pan −45°) |
| 2 | close the gripper: grab |
| 3 | lift (shoulder lift 45° → 20°, the tip rises from ~1 cm to ~12 cm) |
| 4 | swing over to the place side (pan +45°) |
| 5 | lower onto the place spot |
| 6 | open the gripper: release |

**On the real arm** ([`hardware_pick_and_place.py`](hardware_pick_and_place.py)). It uses the same waypoints.
It first prints where to put the object (from forward kinematics), then connects to the SO-101 follower with
lerobot, using the existing calibration and joints in degrees. It moves from the arm's **actual** current
position to each waypoint with [so101-control](https://github.com/vi-vi-3482/so101-control), with steps limited
to 10° for safety. At the end it returns to where it started and disconnects.

## Files
| file | what it is |
|---|---|
| `so101_forward_kinematics.py` | forward kinematics (rotations, the six link transforms, the full chain) |
| `mojoco_forward_kinematics.py` | forward kinematics shown on the simulated arm |
| `mojoco_forward_kinematics_PnP.py` | pick and place in MuJoCo |
| `hardware_pick_and_place.py` | the same pick and place on the real SO-101 |
| `so101_mujoco_utils.py` | MuJoCo helpers: set a pose, send position commands, move smoothly, hold |
| `model/` | SO-101 robot description (URDF + MuJoCo), see [`model/README.md`](model/README.md) |
| `videos/` | the two demo videos (mp4) and their previews (gif) |

## Run it
Uses [uv](https://docs.astral.sh/uv/) and Python 3.12:
```bash
uv sync
uv run mjpython mojoco_forward_kinematics_PnP.py       # pick and place in MuJoCo (Mac: mjpython)
uv run mjpython mojoco_forward_kinematics.py           # forward kinematics on the simulated arm
uv run python hardware_pick_and_place.py               # real arm: set PORT and ROBOT_ID at the top first
```

## Credits
- SO-101 robot model: generated from CAD with [onshape-to-robot](https://github.com/Rhoban/onshape-to-robot);
  STS3215 motor properties adapted from [Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini)
  (details in [`model/README.md`](model/README.md)).
- [so101-control](https://github.com/vi-vi-3482/so101-control) (GPL-3.0) and
  [lerobot](https://github.com/huggingface/lerobot) for the real arm; [MuJoCo](https://mujoco.org) for simulation.
