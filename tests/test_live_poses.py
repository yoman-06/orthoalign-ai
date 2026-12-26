"""Les 30 poses, leur unicité et la persistance du cycle."""
from __future__ import annotations

import random
from pathlib import Path

from orthoalign_live.pose_bank import PoseBank, PoseBankError, load_poses


def test_thirty_unique_poses_and_twelve_tests():
    poses, tests = load_poses()
    assert len(poses) == 30
    assert len(set(poses)) == 30
    assert len(tests) == 12
    assert all(len(pose) == 6 for pose in poses)
    assert all(len(pose) == 6 for pose in tests)
    # Lignes 1–6 : translations (X±, Y±, Z±) ; 7–12 : rotations.
    assert tests[0][0] > 0 and tests[1][0] < 0
    assert tests[2][1] > 0 and tests[3][1] < 0
    assert tests[4][2] > 0 and tests[5][2] < 0
    assert tests[6][3] > 0 and tests[7][3] < 0
    assert tests[8][4] > 0 and tests[9][4] < 0
    assert tests[10][5] > 0 and tests[11][5] < 0


def test_no_repetition_before_exhaustion_and_persistence(tmp_path):
    state = tmp_path / "campaign.json"
    bank = PoseBank(state_path=state, rng=random.Random(7))
    selected = [bank.next_pose()["index"] for _ in range(30)]
    assert len(selected) == 30
    assert sorted(selected) == list(range(30))
    assert bank.remaining() == 0
    restarted = PoseBank(state_path=state)
    assert restarted.remaining() == 0
    again = restarted.next_pose()["index"]
    assert 0 <= again < 30
    assert restarted.remaining() == 29
    assert all(restarted.status()[key] >= 0 for key in ("total", "cycles", "history_count"))


def test_trajectory_is_inverse_order_not_negative_pose(tmp_path):
    bank = PoseBank(state_path=tmp_path / "state.json", rng=random.Random(3))
    selection = bank.next_pose()
    pose = selection["pose"]
    assert selection["forward"] == [[0.0] * 6, [pose[0], 0.0, 0.0, 0.0, 0.0, 0.0], pose]
    assert selection["return"] == [pose, [pose[0], 0.0, 0.0, 0.0, 0.0, 0.0], [0.0] * 6]
    assert selection["return"] != [[-value for value in pose]]
    assert bank.remaining() == 29


def test_history_is_bounded_and_written(tmp_path):
    state = tmp_path / "campaign.json"
    bank = PoseBank(state_path=state, rng=random.Random(5))
    for cycle in range(35):
        selection = bank.next_pose()
        bank.increment_cycles()
        bank.record_completed(index=selection["index"], pose=selection["pose"],
                              forward=selection["forward"], returned=selection["return"],
                              cycles=cycle + 1)
    assert len(bank.history()) == 30
    reloaded = PoseBank(state_path=state)
    assert len(reloaded.history()) == 30
    assert reloaded.status()["cycles"] == 35
    assert reloaded.status()["total"] == 30


def test_bad_plan_is_rejected(tmp_path):
    bad = tmp_path / "plan.json"
    bad.write_text('{"test": [], "poses": []}')
    try:
        load_poses(bad)
    except PoseBankError:
        pass
    else:
        raise AssertionError("plan invalide accepté")


def test_preset_limits_and_invalid_values(tmp_path):
    import json
    import pytest
    from orthoalign_live.pose_bank import DEFAULT_PRESETS, load_presets
    poses, _ = load_poses()
    path = tmp_path / "config.json"
    for bad in ([-0.01, 0, 0, 0, 0, 0], [0, .36, 0, 0, 0, 0],
                [0] * 5, [True] * 6, [float("nan")] * 6, [.00001] * 6):
        doc = json.loads(DEFAULT_PRESETS.read_text())
        doc["fractures"][1]["alignment"] = bad
        path.write_text(json.dumps(doc))
        with pytest.raises(PoseBankError):
            load_presets(path, poses)
