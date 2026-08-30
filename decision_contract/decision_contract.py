"""A deterministic, fail-safe decision contract for the perception-to-planning seam.

Given a timestamped, frame-qualified scene measurement, `decide` returns exactly
one of CRUISE / STOP / EMERGENCY_STOP. Unknown or malformed input never
produces a silent default: a missing obstacle-distance reading fails safe to
EMERGENCY_STOP, and an out-of-frame or negative-valued packet is rejected
outright rather than being coerced into a guess.
"""
from dataclasses import dataclass
from enum import Enum


class Decision(str, Enum):
    CRUISE = "cruise"
    STOP = "stop"
    EMERGENCY_STOP = "emergency_stop"


@dataclass(frozen=True)
class SceneState:
    stamp_s: float
    speed_mps: float
    obstacle_distance_m: float | None
    frame: str = "base_link"


def decide(scene: SceneState) -> Decision:
    if scene.stamp_s < 0 or scene.speed_mps < 0:
        raise ValueError("timestamp and speed must be non-negative")
    if scene.frame != "base_link":
        raise ValueError("scene must be expressed in base_link")
    if scene.obstacle_distance_m is None:
        return Decision.EMERGENCY_STOP
    if scene.obstacle_distance_m < 0:
        raise ValueError("obstacle distance must be non-negative")
    threshold = max(2.0, 1.5 * scene.speed_mps)
    return (Decision.STOP if scene.obstacle_distance_m <= threshold
            else Decision.CRUISE)


if __name__ == "__main__":
    for state in (SceneState(1.0, 4.0, 12.0), SceneState(2.0, 4.0, 3.0), SceneState(3.0, 4.0, None)):
        print(state, "->", decide(state).value)
