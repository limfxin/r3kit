from typing import Iterable, List, Optional, Sequence, Tuple

import flexivtdk


RobotPair = Tuple[str, str]


DEFAULT_CART_INERTIA = [60.0, 60.0, 60.0, 20.0, 20.0, 20.0]
DEFAULT_CART_STIFFNESS_RATIO = [0.1, 0.1, 0.1, 0.005, 0.005, 0.005]
DEFAULT_CART_DAMPING_RATIO = [0.6, 0.6, 0.6, 0.6, 0.6, 0.6]
DEFAULT_JOINT_STIFFNESS_RATIO = [0.02, 0.02, 0.02, 0.02, 0.02, 0.02, 0.02]


class CartesianTeleopLAN:
    """Thin wrapper around flexivtdk.CartesianTeleopLAN.

    This class owns a TDK teleoperation session. Keep it separate from RDK robot
    state readers/controllers so data collection can remain read-only.
    """

    def __init__(
        self,
        robot_pairs: Iterable[RobotPair],
        pair_idx: int = 0,
        cart_inertia: Sequence[float] = DEFAULT_CART_INERTIA,
        stiffness_ratio: Sequence[float] = DEFAULT_CART_STIFFNESS_RATIO,
        damping_ratio: Sequence[float] = DEFAULT_CART_DAMPING_RATIO,
    ) -> None:
        self.robot_pairs = list(robot_pairs)
        self.pair_idx = pair_idx
        self.cart_inertia = list(cart_inertia)
        self.stiffness_ratio = list(stiffness_ratio)
        self.damping_ratio = list(damping_ratio)
        self.teleop = flexivtdk.CartesianTeleopLAN(self.robot_pairs)
        self.initialized = False
        self.started = False

    def init(self, sync_pose: bool = True, setup_impedance: bool = True) -> None:
        self.teleop.Init()
        self.initialized = True

        if sync_pose:
            leader_state, _ = self.teleop.robot_states(self.pair_idx)
            self.teleop.SyncPose(self.pair_idx, leader_state.tcp_pose)

        shaped_cart_inertia = [(True, value) for value in self.cart_inertia]
        self.teleop.SetInertiaShaping(self.pair_idx, shaped_cart_inertia)

        if setup_impedance:
            self.teleop.SetCartesianImpedance(
                self.pair_idx,
                self.stiffness_ratio,
                self.damping_ratio,
            )

    def start(self) -> None:
        if not self.initialized:
            self.init()
        self.teleop.Start()
        self.started = True

    def stop(self) -> None:
        self.teleop.Stop()
        self.started = False

    def activate(self, active: bool = True) -> None:
        self.teleop.Activate(self.pair_idx, active)

    def any_fault(self) -> bool:
        return bool(self.teleop.any_fault())

    def robot_states(self):
        return self.teleop.robot_states(self.pair_idx)

    def digital_inputs(self):
        return self.teleop.digital_inputs(self.pair_idx)

    def sync_nullspace_to_leader(self) -> None:
        leader_q = self.robot_states()[0].q
        self.teleop.SetNullSpacePostures(self.pair_idx, (leader_q, leader_q))

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()


class JointTeleopLAN:
    """Thin wrapper around flexivtdk.JointTeleopLAN."""

    def __init__(
        self,
        robot_pairs: Iterable[RobotPair],
        pair_idx: int = 0,
        stiffness_ratio: Sequence[float] = DEFAULT_JOINT_STIFFNESS_RATIO,
        soft_limit_deg: Optional[float] = 20.0,
    ) -> None:
        self.robot_pairs = list(robot_pairs)
        self.pair_idx = pair_idx
        self.stiffness_ratio = list(stiffness_ratio)
        self.soft_limit_deg = soft_limit_deg
        self.teleop = flexivtdk.JointTeleopLAN(self.robot_pairs)
        self.initialized = False
        self.started = False

    def init(self, sync_pose: bool = True, setup_impedance: bool = True) -> None:
        self.teleop.Init()
        self.initialized = True

        if self.soft_limit_deg is not None:
            self.teleop.SetSoftLimit(self.pair_idx, self.soft_limit_deg)

        if sync_pose:
            self.teleop.SyncPose(self.pair_idx, [])

        if setup_impedance:
            self.teleop.SetJointImpedance(self.pair_idx, self.stiffness_ratio)

    def start(self) -> None:
        if not self.initialized:
            self.init()
        self.teleop.Start()
        self.started = True

    def stop(self) -> None:
        self.teleop.Stop()
        self.started = False

    def activate(self, active: bool = True) -> None:
        self.teleop.Activate(self.pair_idx, active)

    def any_fault(self) -> bool:
        return bool(self.teleop.any_fault())

    def digital_inputs(self):
        return self.teleop.digital_inputs(self.pair_idx)

    def dof(self) -> int:
        return int(self.teleop.DoF(self.pair_idx))

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()


class TransparentCartesianTeleopLAN:
    """Thin wrapper around flexivtdk.TransparentCartesianTeleopLAN."""

    def __init__(
        self,
        robot_pairs: Iterable[RobotPair],
        lan_ip: Optional[List[str]] = None,
        pair_idx: int = 0,
    ) -> None:
        self.robot_pairs = list(robot_pairs)
        self.lan_ip = [] if lan_ip is None else lan_ip
        self.pair_idx = pair_idx
        self.teleop = flexivtdk.TransparentCartesianTeleopLAN(self.robot_pairs, self.lan_ip)
        self.initialized = False
        self.started = False

    def init(self) -> None:
        self.teleop.Init()
        self.initialized = True

    def start(self) -> None:
        if not self.initialized:
            self.init()
        self.teleop.Start()
        self.started = True

    def stop(self) -> None:
        self.teleop.Stop()
        self.started = False

    def engage(self, active: bool = True) -> None:
        self.teleop.Engage(self.pair_idx, active)

    def set_wrench_feedback_scaling(self, factor: float) -> None:
        self.teleop.SetWrenchFeedbackScalingFactor(self.pair_idx, factor)

    def digital_inputs(self):
        return self.teleop.digital_inputs(self.pair_idx)

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.stop()
