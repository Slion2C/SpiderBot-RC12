"""Public SI snapshots. Estimation and Supervisor truth stay separate."""
from dataclasses import dataclass, field
from enum import Enum


class ActionCommand(str, Enum):
    CROUCH='crouch'
    STAND='stand'
    BODY_HOP='body_hop'
    STEP_UP='step_up'
    STEP_DOWN='step_down'
    GAP_CROSS='gap_cross'
    RECOVERY='recovery'
    AIRBORNE_JUMP='airborne_jump_experimental'


@dataclass
class RobotState:
    timestamp: float
    body_pose_estimated: dict
    body_velocity_estimated: list
    imu: list
    joint_position: dict
    joint_velocity: dict
    foot_position: dict
    contact_confidence: dict
    slip_flags: dict
    support_margin: float
    terrain_confidence: float


@dataclass
class ControlStatus:
    active_gait: str
    actual_velocity: list
    speed_limit_reason: str
    action_state: dict
    recovery_state: str
    torque_saturation: bool
    collision_event: bool
    fault_code: str
