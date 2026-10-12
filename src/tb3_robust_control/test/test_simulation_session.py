"""Prevent duplicate launches while allowing isolated runs on distinct ROS domains."""

import pytest

from tb3_robust_control.simulation_session import SimulationSession


def test_same_domain_rejected_and_lock_released(tmp_path, monkeypatch):
    monkeypatch.delenv('GZ_PARTITION', raising=False)
    first = SimulationSession(domain=0, lock_dir=tmp_path)
    try:
        with pytest.raises(RuntimeError, match='already running on ROS domain 0'):
            SimulationSession(domain=0, lock_dir=tmp_path)
    finally:
        first.close()
    next_run = SimulationSession(domain=0, lock_dir=tmp_path)
    try:
        assert next_run.partition != first.partition
    finally:
        next_run.close()


def test_distinct_domains_can_run_with_separate_gazebo_partitions(tmp_path, monkeypatch):
    monkeypatch.delenv('GZ_PARTITION', raising=False)
    first = SimulationSession(domain=1, lock_dir=tmp_path)
    second = SimulationSession(domain=2, lock_dir=tmp_path)
    try:
        assert first.partition != second.partition
    finally:
        first.close()
        second.close()


def test_explicit_gazebo_partition_is_preserved(tmp_path, monkeypatch):
    monkeypatch.setenv('GZ_PARTITION', 'my_test_partition')
    session = SimulationSession(domain=0, lock_dir=tmp_path)
    try:
        assert session.partition == 'my_test_partition'
    finally:
        session.close()
