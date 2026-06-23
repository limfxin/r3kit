from typing import Dict, Union
import time

import flexivrdk
import numpy as np

from r3kit.devices.robot.base import RobotBase
from r3kit.devices.robot.flexiv.config import RIZON_ID
from r3kit.utils.transformation import xyzquat2mat
from r3kit import INFO


SUPPORTED_FLEXIV_RDK_VERSIONS = {"1.8.0", "1.9.0"}
assert flexivrdk.__version__ in SUPPORTED_FLEXIV_RDK_VERSIONS, (
    f"Only support Flexiv RDK versions {sorted(SUPPORTED_FLEXIV_RDK_VERSIONS)}, "
    f"current version is {flexivrdk.__version__}"
)


class RizonStateReader(RobotBase):
    """Read-only Flexiv Rizon state access.

    This class intentionally avoids control-side operations such as Enable,
    SwitchMode, Tool.Switch, Gripper.Init, and Stop. Use it when another process
    or Flexiv Elements owns robot control and this process only needs state.
    """

    DOF: int = 7

    def __init__(self, id: str = RIZON_ID, name: str = "RizonStateReader") -> None:
        super().__init__(name)
        self.id = id
        self.robot = flexivrdk.Robot(id)
        if INFO:
            print(
                f"[INFO-r3kit] {self.name}: connected to {id}, "
                f"fault={self.fault()}, operational={self.operational()}"
            )

    @staticmethod
    def raw_tcp_pose_to_mat(tcp_pose: Union[np.ndarray, list]) -> np.ndarray:
        vec = np.array(tcp_pose, dtype=np.float64)
        xyz = vec[:3]
        quat_wxyz = vec[3:]
        quat_xyzw = np.array(
            [quat_wxyz[1], quat_wxyz[2], quat_wxyz[3], quat_wxyz[0]],
            dtype=np.float64,
        )
        return xyzquat2mat(xyz, quat_xyzw)

    def fault(self) -> bool:
        return bool(self.robot.fault())

    def operational(self) -> bool:
        return bool(self.robot.operational())

    def _read(self) -> Dict[str, Union[float, np.ndarray, bool]]:
        data = self.robot.states()
        receive_time = time.time() * 1000
        joints = np.array(data.q, dtype=np.float64)
        pose = self.raw_tcp_pose_to_mat(data.tcp_pose)
        return {
            "joints": joints,
            "pose": pose,
            "fault": self.fault(),
            "operational": self.operational(),
            "timestamp_ms": receive_time,
        }

    def get(self) -> Dict[str, Union[float, np.ndarray, bool]]:
        return self._read()

    def joint_read(self) -> np.ndarray:
        return np.array(self.robot.states().q, dtype=np.float64)

    def tcp_read(self) -> np.ndarray:
        return self.raw_tcp_pose_to_mat(self.robot.states().tcp_pose)

    def raw_state(self):
        return self.robot.states()

    def raw_tcp_pose(self) -> np.ndarray:
        return np.array(self.robot.states().tcp_pose, dtype=np.float64)

    def ft_read(self, tcp: bool = True, filtered: bool = True, raw: bool = False) -> np.ndarray:
        data = self.robot.states()
        if raw:
            return np.array(data.ft_sensor_raw, dtype=np.float64)
        if tcp:
            key = "ext_wrench_in_tcp" if filtered else "ext_wrench_in_tcp_raw"
        else:
            key = "ext_wrench_in_world" if filtered else "ext_wrench_in_world_raw"
        return np.array(getattr(data, key), dtype=np.float64)
