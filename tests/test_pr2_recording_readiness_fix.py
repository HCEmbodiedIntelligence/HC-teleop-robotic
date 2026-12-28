"""Regression tests for recording warmup readiness reset and dataset reader slice affinity return value."""
from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

from middleware.core.recording import reader_affinity


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_ros_recording_executor_clears_seen_in_prepared_with_warmup_reset():
    src = (REPO_ROOT / "middleware/core/recording/ros_recording_executor.py").read_text(encoding="utf-8")
    anchor = "if not accepting_event.is_set():"
    idx = src.index(anchor)
    snippet = src[idx : idx + 350]
    assert "timestamps[t].clear()" in snippet
    assert "message_counts[t] = 0" in snippet
    assert "seen_in_prepared.clear()" in snippet


def test_apply_dataset_affinity_returns_true_when_slice_entered(monkeypatch):
    monkeypatch.delenv("HC_DATASET_CPUS", raising=False)
    monkeypatch.setattr(
        reader_affinity,
        "apply_process_role",
        lambda role, apply_nice=False: SimpleNamespace(applied_slice=True, applied_affinity=False),
    )
    assert reader_affinity.apply_dataset_affinity() is True

    monkeypatch.setattr(
        reader_affinity,
        "apply_process_role",
        lambda role, apply_nice=False: SimpleNamespace(applied_slice=False, applied_affinity=False),
    )
    assert reader_affinity.apply_dataset_affinity() is False
