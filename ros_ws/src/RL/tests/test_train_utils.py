"""Tests for hrl_harvest.train_utils."""

from __future__ import annotations

import time
from pathlib import Path

import pytest

from hrl_harvest.train_utils import train_with_time_limit


class _FakeRunner:
    def __init__(self, step_sleep: float = 0.0) -> None:
        self.step_sleep = step_sleep
        self.loaded: list[str] = []
        self.saved: list[str] = []
        self.learn_calls: list[tuple[int, bool]] = []

    def load(self, path: str) -> None:
        self.loaded.append(path)

    def save(self, path: str) -> None:
        Path(path).write_text("ckpt")
        self.saved.append(path)

    def learn(self, iterations: int, *, init_at_random_ep_len: bool = True) -> None:
        self.learn_calls.append((iterations, init_at_random_ep_len))
        if self.step_sleep > 0:
            time.sleep(self.step_sleep)


def test_train_runs_all_iterations_and_randomizes_only_first(tmp_path: Path) -> None:
    ckpt = tmp_path / "sub" / "model.pt"
    runner = _FakeRunner()
    done = train_with_time_limit(runner, max_iterations=3, checkpoint_path=ckpt)
    assert done == 3
    assert runner.learn_calls == [(1, True), (1, False), (1, False)]
    assert runner.saved == [str(ckpt)]
    assert ckpt.is_file()


def test_train_stops_on_time_limit_and_saves(tmp_path: Path) -> None:
    ckpt = tmp_path / "model.pt"
    runner = _FakeRunner(step_sleep=0.02)
    done = train_with_time_limit(
        runner,
        max_iterations=100,
        checkpoint_path=ckpt,
        time_limit_hours=0.01 / 3600.0,
    )
    assert 1 <= done < 100
    assert runner.saved == [str(ckpt)]


def test_resume_loads_existing_and_errors_on_missing(tmp_path: Path) -> None:
    ckpt = tmp_path / "model.pt"
    runner = _FakeRunner()
    with pytest.raises(FileNotFoundError):
        train_with_time_limit(runner, max_iterations=2, checkpoint_path=ckpt, resume=True)

    ckpt.write_text("existing")
    done = train_with_time_limit(runner, max_iterations=2, checkpoint_path=ckpt, resume=True)
    assert done == 2
    assert runner.loaded == [str(ckpt)]
    assert runner.saved == [str(ckpt)]


def test_invalid_arguments_raise(tmp_path: Path) -> None:
    runner = _FakeRunner()
    with pytest.raises(ValueError):
        train_with_time_limit(runner, max_iterations=-1, checkpoint_path=tmp_path / "a.pt")
    with pytest.raises(ValueError):
        train_with_time_limit(runner, max_iterations=1, checkpoint_path=tmp_path / "a.pt", time_limit_hours=0.0)
