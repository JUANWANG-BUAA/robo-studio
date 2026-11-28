# robostudio (Python SDK)

Zero-dependency Python push SDK for **RoboStudio** — stream live scalars, 3D point clouds, URDF joint targets, VLA/VLM overlays, and zero-transcode H.264/H.265 NAL units directly from PyTorch, LeRobot, Isaac Lab, MuJoCo, ROS 1, or ROS 2 scripts.

```python
from robostudio import RoboStudioClient

rs = RoboStudioClient("http://127.0.0.1:9000")
rs.log_scalars({"train/loss": 0.031, "eval/ate_rmse": 0.048})
rs.log_points([[1.0, 0.2, 0.5, 0.8], [1.4, -0.3, 0.9, 0.6]])
rs.log_joints({"shoulder_pan": 0.3, "elbow_flex": 0.9})
```

Repository: https://github.com/JUANWANG-BUAA/robo-studio
