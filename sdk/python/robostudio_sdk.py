"""
RoboStudio Zero-Dependency Python SDK (`robostudio_sdk.py`)
===========================================================

Drop-in telemetry, 3D point cloud, pose, VLA action-chunk, and scalar logging
client for PyTorch, LeRobot, Isaac Lab, MuJoCo, ROS 1, and ROS 2 workflows.

Zero third-party dependencies (pure Python 3.8+ stdlib: urllib + json + base64).

Example:
    from robostudio_sdk import RoboStudioClient

    rs = RoboStudioClient("http://127.0.0.1:9000")
    rs.log_scalar("policy/loss", 0.042)
    rs.log_scalars({"ctrl/vx": 0.45, "ctrl/steer_rad": 0.12, "imu/yaw": 1.04})
    rs.log_points([[1.0, 0.2, 0.5, 0.8], [1.4, -0.3, 0.9, 0.6]], reset=False)
    rs.log_joints({"shoulder_pan": 0.25, "shoulder_lift": -0.4, "elbow_flex": 0.85})
    rs.log_vla_overlay(
        prompt="Pick up the red cube and place it in the bin",
        policy_name="pi0-fast-finetuned",
        action_chunk=[{"step": i, "x": 0.2 + i * 0.05, "y": 0.0, "z": 0.4, "yaw_rad": 0.0, "vx": 0.3, "yaw_rate": 0.0, "gripper": 1.0 if i < 10 else 0.0} for i in range(16)],
    )
"""

from __future__ import annotations

import json
import time
import urllib.error
import urllib.request
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple


class RoboStudioClient:
    """Lightweight HTTP push client for live RoboStudio visualization."""

    def __init__(self, base_url: str = "http://127.0.0.1:9000", timeout: float = 2.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def _request(self, method: str, path: str, payload: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        url = f"{self.base_url}{path}"
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(url, data=data, headers=headers, method=method)
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return json.loads(raw) if raw.strip() else {"ok": True}

    def health(self) -> Dict[str, Any]:
        """Check RoboStudio server health and active source."""
        return self._request("GET", "/api/health")

    def log_scalar(self, name: str, value: float, ts_ns: Optional[int] = None) -> Dict[str, Any]:
        """Push a single named scalar signal to the live Signal Plotter."""
        return self.log_scalars({name: float(value)}, ts_ns=ts_ns)

    def log_scalars(self, scalars: Dict[str, float], ts_ns: Optional[int] = None) -> Dict[str, Any]:
        """Push a batch of named scalar signals (e.g. loss, joint error, ATE, torque)."""
        return self._request(
            "POST",
            "/api/ingest/scalars",
            {
                "ts_ns": ts_ns or time.time_ns(),
                "scalars": {k: float(v) for k, v in scalars.items()},
            },
        )

    def log_points(
        self,
        points: Iterable[Sequence[float]],
        *,
        reset: bool = False,
        frame_id: str = "map",
    ) -> Dict[str, Any]:
        """
        Push 3D point cloud into RoboStudio's GPU VBO + Octree LOD pyramid.
        Each point is [x, y, z] or [x, y, z, intensity] in ROS right-handed meters.
        """
        packed: List[List[float]] = []
        for p in points:
            if len(p) >= 4:
                packed.append([float(p[0]), float(p[1]), float(p[2]), float(p[3])])
            elif len(p) == 3:
                packed.append([float(p[0]), float(p[1]), float(p[2]), 0.8])
        return self._request(
            "POST",
            "/api/ingest/points",
            {"frame_id": frame_id, "reset": reset, "points": packed},
        )

    def log_joints(
        self,
        positions: Dict[str, float],
        *,
        robot_id: Optional[str] = None,
        ee_target: Optional[Tuple[float, float, float]] = None,
    ) -> Dict[str, Any]:
        """Update URDF robot joint angles (radians) and optional EE target."""
        body: Dict[str, Any] = {"positions": {k: float(v) for k, v in positions.items()}}
        if robot_id:
            body["robot_id"] = robot_id
        if ee_target is not None:
            body["ee_target"] = [float(ee_target[0]), float(ee_target[1]), float(ee_target[2])]
        return self._request("POST", "/api/robot/joints", body)

    def log_nav_goal(self, x: float, y: float, yaw: float = 0.0) -> Dict[str, Any]:
        """Place a 2D navigation goal beacon in the 3D viewport."""
        return self._request("POST", "/api/nav/goal", {"x": float(x), "y": float(y), "yaw": float(yaw)})

    def log_vla_overlay(
        self,
        *,
        prompt: str,
        policy_name: str = "custom-vla",
        action_chunk: Optional[List[Dict[str, Any]]] = None,
        bboxes_3d: Optional[List[Dict[str, Any]]] = None,
        detections_2d: Optional[List[Dict[str, Any]]] = None,
        vlm_latency_ms: float = 0.0,
        vla_latency_ms: float = 0.0,
    ) -> Dict[str, Any]:
        """Push live VLA action chunks and VLM 2D/3D detections into the 3D scene."""
        return self._request(
            "POST",
            "/api/ingest/vla",
            {
                "prompt": prompt,
                "policy_name": policy_name,
                "vlm_latency_ms": float(vlm_latency_ms),
                "vla_latency_ms": float(vla_latency_ms),
                "action_chunk": action_chunk or [],
                "bboxes_3d": bboxes_3d or [],
                "detections_2d": detections_2d or [],
            },
        )

    def log_h264_nal(
        self,
        annexb_bytes: bytes,
        *,
        cam_id: int = 0,
        width: int = 1920,
        height: int = 1080,
        codec: str = "h264",
    ) -> Dict[str, Any]:
        """Zero-transcode passthrough of hardware-encoded H.264/H.265 Annex-B NAL units into WebCodecs."""
        url = (
            f"{self.base_url}/api/ingest/video"
            f"?cam_id={int(cam_id)}&width={int(width)}&height={int(height)}&codec={codec}"
        )
        req = urllib.request.Request(
            url,
            data=annexb_bytes,
            headers={"Content-Type": "application/octet-stream"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=self.timeout) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return json.loads(raw) if raw.strip() else {"ok": True}

    def add_timeline_mark(self, label: str, kind: str = "mark") -> Dict[str, Any]:
        """Drop an annotated marker on the live timeline."""
        return self._request("POST", "/api/timeline/mark", {"label": label, "kind": kind})

    def slice_episode(
        self,
        start_s: float,
        end_s: float,
        *,
        fmt: str = "mcap",
        tag: str = "success",
        label: str = "sdk_export",
    ) -> Dict[str, Any]:
        """Export a verified MCAP v0 or LeRobot JSONL episode slice."""
        return self._request(
            "POST",
            "/api/episodes/slice",
            {
                "start_s": float(start_s),
                "end_s": float(end_s),
                "format": fmt,
                "tag": tag,
                "label": label,
            },
        )


if __name__ == "__main__":
    import math

    client = RoboStudioClient("http://127.0.0.1:9000")
    print("Health:", client.health())
    for step in range(20):
        t = step * 0.1
        client.log_scalars(
            {
                "sdk/sin_wave": math.sin(t * 2.0),
                "sdk/cos_wave": math.cos(t * 2.0),
                "sdk/policy_loss": 0.25 * math.exp(-t * 0.4) + 0.02,
            }
        )
        time.sleep(0.05)
    print("Streamed 20 live telemetry samples to RoboStudio.")
