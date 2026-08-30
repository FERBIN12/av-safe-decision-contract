# AV Safe Decision Contract

Two small, deliberately over-tested Python modules that define the foundation
layer of an autonomous-vehicle stack: an explicit coordinate-frame contract,
and a fail-safe decision rule that sits at the perception-to-planning seam.

Neither module is complicated on its own. The point is failure discipline.
Most autonomy bugs live in the seams between modules, not inside them: a
measurement gets read in the wrong coordinate frame, a stale reading gets
treated as current, an unset value gets treated as "clear road." Both modules
here refuse those failure modes explicitly instead of silently.

## `frames/` — rigid transforms and time alignment

`Pose2D` is a frozen dataclass carrying a 2D pose (`x`, `y`, `yaw`) tagged with
its coordinate frame and timestamp. `transform_point` converts a point between
`map` and `base_link`:

```python
def transform_point(pose: Pose2D, point_xy: tuple[float, float], target_frame: str) -> tuple[float, float]:
```

The direction of the transform is explicit rather than inferred: a target of
`map` consumes a `base_link`-frame point, and a target of `base_link` consumes
a `map`-frame point. Collapsing that distinction — treating the pose's own
frame label as the input point's frame — is a classic source of silently
wrong geometry, so the function signature forces the caller to say which way
they mean.

`assert_time_aligned(a, b, tolerance_s=0.02)` rejects any pair of poses whose
timestamps differ by more than the tolerance, so a planner can't accidentally
fuse a current pose with a stale one just because both happen to be in scope.

Only `map` and `base_link` are supported; any other frame name is rejected
rather than silently passed through.

## `decision_contract/` — the perception-to-planning safety gate

`SceneState` is a frozen dataclass carrying exactly the fields a downstream
planner needs to trust a measurement — timestamp, speed, obstacle distance,
and coordinate frame:

```python
@dataclass(frozen=True)
class SceneState:
    stamp_s: float
    speed_mps: float
    obstacle_distance_m: float | None
    frame: str = "base_link"
```

`decide(scene: SceneState) -> Decision` applies a conservative policy on top
of that contract:

- **Missing measurement fails safe.** `obstacle_distance_m=None` (sensor
  dropout, occlusion, stale detector) always returns `EMERGENCY_STOP`. It is
  never interpreted as "no obstacle."
- **Malformed input is rejected, not guessed.** A negative timestamp,
  negative speed, negative distance, or a scene expressed in any frame other
  than `base_link` raises `ValueError` instead of being silently coerced.
- **The stopping threshold is speed-scaled, not fixed.**
  `threshold = max(2.0, 1.5 * speed_mps)` — the required clearance grows with
  speed, with a 2 m floor for near-stationary scenes, so the same code path
  is reasonable at both parking-lot and highway speeds.
- **`STOP` vs `CRUISE`** is then a simple, auditable comparison against that
  threshold once the input has already been validated.

Every later stage of a stack (camera, LiDAR, tracking, prediction, planning,
control) is expected to plug into the stream of `SceneState` -> `Decision`
values this contract produces, so the fail-safe behavior is enforced once, at
the boundary, instead of being re-implemented — and potentially re-broken —
in every consumer.

## Tests

```bash
cd frames && python3 -m pytest -q test_frames.py
cd decision_contract && python3 -m pytest -q test_decision_contract.py
```

`frames/test_frames.py`:

| Test | Behavior pinned |
|---|---|
| `test_forward_point_rotates_and_translates` | `base_link` -> `map` applies rotation then translation correctly |
| `test_inverse_transform_recovers_point` | Round-tripping `map` -> `base_link` -> `map` recovers the original point |
| `test_time_alignment_rejects_stale_measurement` | Poses more than `tolerance_s` apart are rejected as misaligned |
| `test_unknown_frame_is_rejected` | A frame other than `map`/`base_link` raises, rather than being silently accepted |

`decision_contract/test_decision_contract.py`:

| Test | Behavior pinned |
|---|---|
| `test_clear_scene_cruises` | Normal operation returns `CRUISE` |
| `test_short_gap_stops` | Obstacle inside the speed-scaled threshold returns `STOP` |
| `test_missing_measurement_fails_safe` | `None` distance returns `EMERGENCY_STOP`, never `CRUISE` |
| `test_wrong_frame_is_rejected` | A scene not expressed in `base_link` raises, rather than being silently accepted |

## Run it

```bash
cd frames && python3 frames.py
cd decision_contract && python3 decision_contract.py
```

```
(10.0, 6.0)
SceneState(stamp_s=1.0, speed_mps=4.0, obstacle_distance_m=12.0, frame='base_link') -> cruise
SceneState(stamp_s=2.0, speed_mps=4.0, obstacle_distance_m=3.0, frame='base_link') -> stop
SceneState(stamp_s=3.0, speed_mps=4.0, obstacle_distance_m=None, frame='base_link') -> emergency_stop
```

No dependencies beyond the Python 3.10+ standard library (uses `X | None`
union syntax) and `pytest` for the test suite.
