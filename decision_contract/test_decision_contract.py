from decision_contract import Decision, SceneState, decide


def test_clear_scene_cruises():
    assert decide(SceneState(0.0, 2.0, 10.0)) is Decision.CRUISE


def test_short_gap_stops():
    assert decide(SceneState(0.0, 4.0, 4.0)) is Decision.STOP


def test_missing_measurement_fails_safe():
    assert decide(SceneState(0.0, 4.0, None)) is Decision.EMERGENCY_STOP


def test_wrong_frame_is_rejected():
    try:
        decide(SceneState(0.0, 2.0, 10.0, frame="camera_link"))
    except ValueError:
        pass
    else:
        raise AssertionError("wrong frame must be rejected")
