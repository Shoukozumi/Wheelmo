"""Wheel motors with speed control, computed in Python every physics step (torch, no Isaac Lab).

Why not the simulator's built-in velocity drive (an implicit actuator with a damping gain)? With a torque limit
it limit-cycles: once the torque saturates the drive is no longer integrated implicitly, and a 40 N·m step on a
light wheel overshoots the target by several rad/s each physics step, so the torque flips between +-limit forever
(seen on the Staxi at 240 Hz). Here the torque is computed explicitly with gains sized from the wheel's inertia and
the step, which is stable by construction, and applied as a joint effort.

The controller is a PI speed loop, like a BLDC motor controller's:
    command ramp   w_cmd moves toward the target at most ``accel_limit / r`` per second
    torque         tau = kp (w_cmd - w) + integral, clipped to +-torque_limit (integral stops while clipped)
"""

from __future__ import annotations

from dataclasses import dataclass

import torch


@dataclass
class MotorCfg:
    torque_limit: float = 40.0   # [N·m] per wheel
    speed_limit: float = 16.5    # [rad/s] 6 km/h at the 0.101 m tyre radius
    accel_limit: float = 1.0     # [m/s^2] of tyre surface speed: the command ramp
    rotor_inertia: float = 0.02  # [kg·m^2] hub-motor rotor, added to the wheel as joint armature [est]
    gain: float = 0.4            # kp = gain * (wheel + rotor inertia) / dt: 0.4 of a one-step (deadbeat) correction
    integral_time: float = 0.1   # [s] ki = kp / integral_time


class WheelSpeedController:
    """PI speed control for ``num_wheels`` wheels in each of ``num_envs`` environments."""

    def __init__(self, cfg: MotorCfg, num_envs: int, num_wheels: int, dt: float, wheel_radius: float,
                 wheel_inertia: float, device: str | torch.device = "cpu"):
        self.cfg, self.dt = cfg, dt
        self.kp = cfg.gain * (wheel_inertia + cfg.rotor_inertia) / dt
        self.ki = self.kp / cfg.integral_time
        self.max_dw = cfg.accel_limit / wheel_radius * dt  # largest command change per step
        self.command = torch.zeros(num_envs, num_wheels, device=device)   # ramped speed command [rad/s]
        self.integral = torch.zeros(num_envs, num_wheels, device=device)  # [N·m]
        self.torque = torch.zeros(num_envs, num_wheels, device=device)    # last output [N·m]

    def reset(self, env_ids: torch.Tensor | slice = slice(None)) -> None:
        self.command[env_ids] = 0.0
        self.integral[env_ids] = 0.0
        self.torque[env_ids] = 0.0

    def __call__(self, target: torch.Tensor, speed: torch.Tensor) -> torch.Tensor:
        """Motor torque for wheel-speed ``target`` and measured ``speed`` (both (num_envs, num_wheels), rad/s)."""
        lim = self.cfg.speed_limit
        target = target.clamp(-lim, lim)
        self.command += (target - self.command).clamp(-self.max_dw, self.max_dw)
        error = self.command - speed
        raw = self.kp * error + self.integral
        tau_max = self.cfg.torque_limit
        self.torque = raw.clamp(-tau_max, tau_max)
        # integrate only while not pushing further into the limit (anti-windup)
        winding = ((raw > tau_max) & (error > 0)) | ((raw < -tau_max) & (error < 0))
        self.integral = torch.where(winding, self.integral, (self.integral + self.ki * error * self.dt).clamp(-tau_max, tau_max))
        return self.torque


def rolling_resistance(speed: torch.Tensor, load: torch.Tensor, radius: float, crr: float,
                       smooth: float = 0.2) -> torch.Tensor:
    """Drag torque [N·m] on rolling wheels: ``crr * load * radius`` against the spin, smoothed below ``smooth``
    rad/s so a wheel at rest isn't kicked back and forth. ``load`` is each wheel's normal force [N]."""
    return -crr * load * radius * torch.tanh(speed / smooth)
