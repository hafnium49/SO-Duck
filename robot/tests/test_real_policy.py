"""onnxruntime itself, as the stages use it: to time the policy, and to keep the Pi busy with it."""
import json
import time

import numpy as np
import pytest

pytest.importorskip("onnxruntime", reason="onnxruntime is not installed here; on the Duck it is")

from soduck import stage, stage_pi  # noqa: E402

import tiny_policy  # noqa: E402


@pytest.fixture
def rig(tmp_path):
    config = tmp_path / "duck_config.json"
    config.write_text(json.dumps({"stage_1": {"free_control": False}}), encoding="utf-8")
    policy = tiny_policy.write(tmp_path / "policy.onnx", np.random.default_rng(5).normal(0, 0.2, (14, 101)))
    return stage.Rig(record=tmp_path, config=config, policy=policy)


def test_the_policy_is_timed(rig):
    infer = rig.infer()
    assert np.allclose(infer()[0], 0.0) and np.shape(infer()[0]) == (1, 14)          # tanh of nothing seen
    assert 0.0 < rig.infer_ms(infer) < 20.0


def test_the_pi_is_kept_busy_with_the_policy_and_watched(rig, monkeypatch):
    monkeypatch.setattr(rig, "free_mb", lambda: 100.0)
    monkeypatch.setattr(rig, "temperature", lambda: 50.0)
    end = rig.busy()
    time.sleep(1.5)
    seen = end()
    assert seen["error"] is None and 20 <= seen["ran"] <= 80, seen["error"]
    assert set(seen["free_mb"]) == {100.0} and set(seen["temperature"]) == {50.0}


def test_a_policy_file_that_is_none_is_said(rig):
    rig.policy.write_bytes(b"not a policy")
    seen = rig.busy()
    time.sleep(0.5)
    assert "InvalidProtobuf" in seen()["error"] or "Protobuf parsing failed" in seen()["error"]


def test_the_policy_runs_on_one_core(rig):
    """Left alone the library keeps a core spinning for each of its threads, and the owner's Pi reached 82 degrees with it."""
    from soduck import policy
    options = policy.session(rig.policy).get_session_options()
    assert options.intra_op_num_threads == options.inter_op_num_threads == 1
