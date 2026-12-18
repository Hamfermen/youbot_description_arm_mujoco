# KUKA youBot arm in MuJoCo

The fixed-base scene loads a five-joint arm with a two-finger gripper. The arm actuators `tau_1` through `tau_5` accept joint torques in N·m.

Open the scene from the repository root in an environment with MuJoCo installed.

```bash
python -m mujoco.viewer --mjcf=mujoco/models/youbot-arm/scene.xml
```

The `P1`, `A`, and `B` keyframes set example arm poses.
