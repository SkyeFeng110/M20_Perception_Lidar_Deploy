"""M20 wheel-center targets in the hip frame. All positions are in metres."""
import math

import torch


OUTWARD_LIMIT = 0.04
FLAT_RELIEF = 0.035


def outward_target_ceiling(hip, knee, hip_speed, knee_speed, direction):
    """Reserve braking travel using measured wheel speed and position in body x."""
    x = 0.25 * direction * (hip.sin() + (hip + knee).sin())
    dx = 0.25 * direction * (hip.cos() * hip_speed + (hip + knee).cos() * (hip_speed + knee_speed))
    predicted = x + 0.06 * dx.clamp_min(0)
    # The loaded M20 PD servos can yield more than 10 cm. Engage on approach
    # and bound the preload, so an inward request below the ceiling passes.
    return OUTWARD_LIMIT - (5.5 * (predicted + 0.008)).clamp(0, 0.24)


def limit_hip_target(hip, knee, direction, hip_low, hip_high, ceiling):
    """Return the closest feasible hip-y angle for each mechanically bounded pair.

    Both sagittal links are 0.25 m. Hip-x rotates about body x and has no
    effect on the longitudinal projection. Multiplying by direction makes
    front-forward and rear-backward reach positive.
    """
    radius = 0.5 * torch.cos(knee / 2)
    phase = direction * (hip + knee / 2)
    min_hip = (-direction * math.pi / 2 - knee / 2).clamp(hip_low, hip_high)
    min_reach = radius * torch.sin(direction * (min_hip + knee / 2))
    ceiling = torch.maximum(ceiling, min_reach)
    outside = radius * torch.sin(phase) > ceiling
    # On each positive sine lobe, the nearest feasible command is one of
    # the two roots. Reject roots beyond the servo's actual working range.
    angle = torch.asin((ceiling / radius).clamp(-1, 1))
    period = 2 * math.pi * torch.floor((phase - angle) / (2 * math.pi))
    left = direction * (period + angle) - knee / 2
    right = direction * (period + math.pi - angle) - knee / 2
    use_left = ((left >= hip_low) & (left <= hip_high)
                & (((left - hip).abs() <= (right - hip).abs()) | (right < hip_low) | (right > hip_high)))
    other = torch.where((right >= hip_low) & (right <= hip_high), right, min_hip)
    return torch.where(outside, torch.where(use_left, left, other), hip)


def flat_scan(heights):
    return torch.isfinite(heights).all(dim=1) & ((heights.amax(1) - heights.amin(1)) < FLAT_RELIEF)
