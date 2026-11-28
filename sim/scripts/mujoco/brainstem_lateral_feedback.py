"""Lateral policy reference for the flat-ground Brainstem simulation experiment."""
from sim.runtime.control.thunder.flat import VelocityFeedback


class LateralVelocityFeedback:
    def __init__(self, max_policy_vy: float):
        self.servo = VelocityFeedback((0.0, max_policy_vy, 0.0))
        self.filtered_vy = 0.0

    def update(self, target_vy: float, measured_vy: float, dt: float) -> float:
        if target_vy == 0:
            self.servo.reset()
            self.filtered_vy = 0.0
            return 0.0
        # Wheel unloading creates sub-stride velocity fluctuations in body odometry.
        self.filtered_vy += dt / (0.25 + dt) * (measured_vy - self.filtered_vy)
        return float(self.servo.update((0.0, target_vy, 0.0), (0.0, self.filtered_vy, 0.0), dt)[1])
