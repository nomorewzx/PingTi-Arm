"""Explicit future IL boundary. It must never report fake picking success."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class PickObservation:
    wrist_rgb: np.ndarray
    top_rgb: np.ndarray
    robot_joints: dict
    observed_fruit_track_id: str

class ILPickingPort:
    def act(self,observation:PickObservation):
        raise NotImplementedError('IL picking policy is intentionally deferred in stage 2')
