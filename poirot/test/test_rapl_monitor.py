# Copyright 2026 Miguel Ángel González Santamarta
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from __future__ import annotations

import os
import time
from pathlib import Path

import pytest

from poirot.utils.rapl_monitor import (
    RATE_WINDOW_US,
    DomainCounter,
    EnergySnapshot,
    IdleWindow,
    RaplMonitor,
    RateWindow,
)


def _write(path: Path, text: str) -> None:
    path.write_text(text)


def _fake_rapl(root: Path, names: list[str]) -> None:
    for index, name in enumerate(names):
        domain = root / f"intel-rapl:0:{index}" if index else root / "intel-rapl:0"
        domain.mkdir(parents=True)
        _write(domain / "name", name + "\n")
        _write(domain / "energy_uj", "1000\n")
        _write(domain / "max_energy_range_uj", "1000000000\n")


def test_prefers_core_domain(tmp_path):
    _fake_rapl(tmp_path, ["package-0", "core", "uncore"])
    monitor = RaplMonitor(str(tmp_path))
    snapshot = monitor.read_snapshot()
    assert snapshot.domain == "core"
    assert snapshot.valid is True
    assert snapshot.energy_uj == 0.0
    assert snapshot.package_energy_uj == 0.0


def test_falls_back_to_package_domain(tmp_path):
    _fake_rapl(tmp_path, ["package-0"])
    monitor = RaplMonitor(str(tmp_path))
    snapshot = monitor.read_snapshot()
    assert snapshot.domain == "package"
    assert snapshot.valid is True


def test_missing_rapl_is_invalid(tmp_path):
    monitor = RaplMonitor(str(tmp_path))
    snapshot = monitor.read_snapshot()
    assert snapshot.valid is False
    assert snapshot.energy_uj == 0.0
    assert snapshot.domain == ""


def test_dynamic_energy_subtracts_idle_baseline():
    # 1000 uJ over 100 ms, 5 uJ/ms idle -> 500 uJ dynamic.
    assert RaplMonitor.dynamic_energy_uj(1000.0, 100_000.0, 0.005) == pytest.approx(500.0)


def test_dynamic_energy_never_negative():
    assert RaplMonitor.dynamic_energy_uj(100.0, 100_000.0, 0.01) == 0.0


def test_idle_window_learns_only_from_idle_windows():
    window = IdleWindow()
    # 250 ms, 8 CPUs, 1% busy -> idle; 250 uJ / 250 ms = 1 uJ/ms.
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US, 8)
    window.update(250_000, 1250.0, 3000.0, RATE_WINDOW_US, 8)
    assert window.rate_uj_per_us == pytest.approx(0.001)
    # A busy process window must not overwrite the idle rate.
    window.update(500_000, 3000.0, 2_000_000.0, RATE_WINDOW_US, 8, 100_000.0)
    assert window.rate_uj_per_us == pytest.approx(0.001)


def test_read_energy_uj_is_package_and_selected_is_core(tmp_path):
    _fake_rapl(tmp_path, ["package-0", "core"])
    monitor = RaplMonitor(str(tmp_path))
    monitor.read_snapshot()
    (tmp_path / "intel-rapl:0" / "energy_uj").write_text("1200\n")
    (tmp_path / "intel-rapl:0:1" / "energy_uj").write_text("1100\n")
    assert monitor.read_energy_uj() == pytest.approx(200.0)
    assert monitor.read_selected_energy_uj() == pytest.approx(100.0)


def test_package_energy_delta_uses_package_fields():
    start = EnergySnapshot(
        energy_uj=0.0,
        package_energy_uj=0.0,
        busy_us=0.0,
        time_us=0,
        valid=True,
        domain="core",
    )
    end = EnergySnapshot(
        energy_uj=100.0,
        package_energy_uj=250.0,
        busy_us=100000.0,
        time_us=100000,
        valid=True,
        domain="core",
    )
    assert RaplMonitor.package_energy_delta_uj(start, end) == 250.0


def test_domain_counter_wraps_around(tmp_path):
    path = tmp_path / "counter"
    path.write_text("900\n")
    fd = os.open(path, os.O_RDONLY)
    counter = DomainCounter(fd=fd, max_uj=1000.0)
    try:
        assert counter.read(fd) == 0.0
        with open(path, "r+") as handle:
            handle.seek(0)
            handle.truncate()
            handle.write("100\n")
        assert counter.read(fd) == 200.0
    finally:
        os.close(fd)


def test_permission_error_during_discovery_is_invalid(tmp_path, monkeypatch):
    def boom(_path):
        raise PermissionError("denied")

    monkeypatch.setattr(os, "listdir", boom)
    monitor = RaplMonitor(str(tmp_path))
    assert monitor.read_snapshot().valid is False


def test_calculate_call_energy_subtracts_idle_rate(tmp_path):
    monitor = RaplMonitor(str(tmp_path))
    monitor._idle_window.rate_uj_per_us = 0.005
    start = EnergySnapshot(
        energy_uj=0.0,
        package_energy_uj=0.0,
        busy_us=0.0,
        package_busy_us=0.0,
        time_us=0,
        valid=True,
        domain="core",
    )
    end = EnergySnapshot(
        energy_uj=1000.0,
        package_energy_uj=1000.0,
        busy_us=100000.0,
        package_busy_us=100000.0,
        time_us=100000,
        valid=True,
        domain="core",
    )
    assert monitor.calculate_call_energy_uj(start, end, 50000.0) == pytest.approx(250.0)


def test_mean_frequency_mhz():
    assert RaplMonitor.mean_freq_mhz(3000.0, 0.0) == 3000.0
    assert RaplMonitor.mean_freq_mhz(2000.0, 4000.0) == 3000.0
    assert RaplMonitor.mean_freq_mhz(0.0, 0.0) == 0.0


def test_snapshot_domain_requires_a_valid_snapshot():
    invalid = EnergySnapshot(valid=False, domain="core")
    valid = EnergySnapshot(valid=True, domain="core")
    assert RaplMonitor.snapshot_domain(invalid, valid) == "core"
    assert RaplMonitor.snapshot_domain(valid, invalid) == "core"
    assert RaplMonitor.snapshot_domain(invalid, invalid) == ""


def test_online_cpu_count_falls_back_to_cpu_count(monkeypatch):
    def boom(_name):
        raise ValueError("unsupported")

    monkeypatch.setattr(os, "sysconf", boom)
    monkeypatch.setattr(os, "cpu_count", lambda: 8)
    assert RaplMonitor.online_cpu_count() == 8


def test_online_cpu_count_is_positive():
    assert RaplMonitor.online_cpu_count() > 0


def _fake_multi_package_rapl(root: Path) -> None:
    for package in (0, 1):
        package_dir = root / f"intel-rapl:{package}"
        package_dir.mkdir()
        _write(package_dir / "name", f"package-{package}\n")
        _write(package_dir / "energy_uj", "1000\n")
        _write(package_dir / "max_energy_range_uj", "1000000000\n")
        for sub_index, sub_name in ((0, "core"), (1, "uncore")):
            sub_dir = root / f"intel-rapl:{package}:{sub_index}"
            sub_dir.mkdir()
            _write(sub_dir / "name", sub_name + "\n")
            _write(sub_dir / "energy_uj", "1000\n")
            _write(sub_dir / "max_energy_range_uj", "1000000000\n")


def test_sums_multiple_packages(tmp_path):
    _fake_multi_package_rapl(tmp_path)
    monitor = RaplMonitor(str(tmp_path))
    snapshot = monitor.read_snapshot()
    assert snapshot.package_count == 2
    assert snapshot.package_valid is True

    (tmp_path / "intel-rapl:0" / "energy_uj").write_text("1200\n")
    (tmp_path / "intel-rapl:1" / "energy_uj").write_text("1300\n")
    (tmp_path / "intel-rapl:0:0" / "energy_uj").write_text("1100\n")
    (tmp_path / "intel-rapl:1:0" / "energy_uj").write_text("1200\n")

    assert monitor.read_energy_uj() == pytest.approx(500.0)
    assert monitor.read_selected_energy_uj() == pytest.approx(300.0)


def test_idle_window_learns_with_high_system_busy_low_process():
    window = IdleWindow()
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US, 8, 0.0)
    window.update(250_000, 1250.0, 2_000_000.0, RATE_WINDOW_US, 8, 100.0)
    assert window.rate_uj_per_us == pytest.approx(0.001)


def test_idle_window_ignores_high_process_cpu():
    window = IdleWindow()
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US, 8, 0.0)
    window.update(250_000, 1250.0, 2_000_000.0, RATE_WINDOW_US, 8, 100_000.0)
    assert window.rate_uj_per_us == 0.0


def test_domain_counter_accepts_zero(tmp_path):
    path = tmp_path / "counter"
    path.write_text("0\n")
    fd = os.open(path, os.O_RDONLY)
    counter = DomainCounter(fd=fd, max_uj=1000.0)
    try:
        assert counter.read(fd) == 0.0
        with open(path, "r+") as handle:
            handle.seek(0)
            handle.truncate()
            handle.write("100\n")
        assert counter.read(fd) == 100.0
    finally:
        os.close(fd)


def test_parse_proc_stat_cpu_line():
    line = "cpu3 100 0 50 200 10 0 5 0 7 3"
    assert RaplMonitor.parse_proc_stat_line_busy_us(line, 100) == 1_550_000.0


def test_socket_attribution_uses_thread_package(tmp_path, monkeypatch):
    _fake_multi_package_rapl(tmp_path)
    cpu_root = tmp_path / "cpus"
    for cpu, package in ((0, 0), (1, 1)):
        topology = cpu_root / f"cpu{cpu}" / "topology"
        topology.mkdir(parents=True)
        (topology / "physical_package_id").write_text(f"{package}\n")
        (topology / "core_type").write_text("1\n")
        (topology / "thread_siblings_list").write_text("0,1\n")

    monkeypatch.setattr(RaplMonitor, "_read_cpu_id", staticmethod(lambda: 1))
    monitor = RaplMonitor(str(tmp_path), cpu_root=str(cpu_root))
    snapshot = monitor.read_snapshot()
    assert snapshot.socket_id == 1
    assert snapshot.socket_valid is True

    (tmp_path / "intel-rapl:1:0" / "energy_uj").write_text("1200\n")
    (tmp_path / "intel-rapl:0:0" / "energy_uj").write_text("1100\n")
    snapshot = monitor.read_snapshot()
    assert snapshot.socket_energy_uj == pytest.approx(200.0)
    assert snapshot.energy_uj == pytest.approx(300.0)


def test_energy_resolution_flag():
    assert RaplMonitor.energy_resolution_ok(150.0) is True
    assert RaplMonitor.energy_resolution_ok(50.0) is False


def test_short_call_package_delta_is_not_cached(tmp_path):
    _fake_rapl(tmp_path, ["package-0", "core"])
    monitor = RaplMonitor(str(tmp_path))
    monitor.read_snapshot()
    (tmp_path / "intel-rapl:0" / "energy_uj").write_text("1100\n")
    snapshot = monitor.read_snapshot()
    assert snapshot.package_energy_uj == pytest.approx(100.0)


def test_rate_window_waits_for_minimum_energy():
    window = RateWindow()
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US)
    window.update(250_000, 1050.0, 3000.0, RATE_WINDOW_US, 0.0, 100.0)
    assert window.rate_uj_per_busy_us == 0.0
    window.update(500_000, 1150.0, 5000.0, RATE_WINDOW_US, 0.0, 100.0)
    assert window.rate_uj_per_busy_us == pytest.approx(150.0 / 4000.0)


def test_topology_cache_is_reused(tmp_path, monkeypatch):
    _fake_rapl(tmp_path, ["package-0", "core"])
    cpu_root = tmp_path / "cpus"
    topology = cpu_root / "cpu1" / "topology"
    topology.mkdir(parents=True)
    (topology / "physical_package_id").write_text("0\n")
    monkeypatch.setattr(RaplMonitor, "_read_cpu_id", staticmethod(lambda: 1))
    monitor = RaplMonitor(str(tmp_path), cpu_root=str(cpu_root))
    monitor.read_snapshot()
    monitor.read_snapshot()
    assert monitor.topology_cache_size == 1


def test_core_type_falls_back_to_max_frequency(tmp_path, monkeypatch):
    _fake_rapl(tmp_path, ["package-0", "core"])
    cpu_root = tmp_path / "cpus"
    for cpu, freq in ((0, 5600000), (1, 4000000)):
        topology = cpu_root / f"cpu{cpu}" / "topology"
        topology.mkdir(parents=True)
        (topology / "physical_package_id").write_text("0\n")
        cpufreq = cpu_root / f"cpu{cpu}" / "cpufreq"
        cpufreq.mkdir(parents=True)
        (cpufreq / "cpuinfo_max_freq").write_text(f"{freq}\n")
    monkeypatch.setattr(RaplMonitor, "_read_cpu_id", staticmethod(lambda: 1))
    monitor = RaplMonitor(str(tmp_path), cpu_root=str(cpu_root))
    assert monitor._core_type(0) == 2
    assert monitor._core_type(1) == 1


def test_nested_core_domain_is_discovered(tmp_path):
    package = tmp_path / "intel-rapl:0"
    core = package / "intel-rapl:0:0"
    core.mkdir(parents=True)
    (package / "name").write_text("package-0\n")
    (package / "energy_uj").write_text("1000\n")
    (package / "max_energy_range_uj").write_text("1000000000\n")
    (core / "name").write_text("core\n")
    (core / "energy_uj").write_text("1000\n")
    (core / "max_energy_range_uj").write_text("1000000000\n")
    monitor = RaplMonitor(str(tmp_path))
    assert monitor._selected_domain == "core"
    assert "core" in monitor._counters


def test_energy_scope_uses_package_busy(tmp_path):
    monitor = RaplMonitor(str(tmp_path), energy_scope="package")
    start = EnergySnapshot(
        energy_uj=0.0,
        busy_us=0.0,
        package_busy_us=0.0,
        time_us=0,
        valid=True,
    )
    end = EnergySnapshot(
        energy_uj=1000.0,
        busy_us=50000.0,
        package_busy_us=200000.0,
        time_us=100000,
        valid=True,
    )
    assert monitor.calculate_call_energy_uj(start, end, 50000.0) == pytest.approx(250.0)
    thread_monitor = RaplMonitor(str(tmp_path), energy_scope="thread")
    assert thread_monitor.calculate_call_energy_uj(start, end, 50000.0) == pytest.approx(
        1000.0
    )


def test_rate_window_uses_package_busy_time(tmp_path):
    package = tmp_path / "intel-rapl:0"
    core = package / "intel-rapl:0:0"
    core.mkdir(parents=True)
    _write(package / "name", "package-0\n")
    _write(package / "energy_uj", "1000\n")
    _write(package / "max_energy_range_uj", "1000000000\n")
    _write(core / "name", "core\n")
    _write(core / "energy_uj", "1000\n")
    _write(core / "max_energy_range_uj", "1000000000\n")

    stat_path = tmp_path / "stat"
    cpu_count = os.cpu_count() or 1

    def write_stat(package_jiffies: int, cpu_jiffies: int) -> None:
        lines = [f"cpu {package_jiffies} 0 0 1000 0 0 0 0 0 0"]
        for cpu in range(cpu_count):
            lines.append(f"cpu{cpu} {cpu_jiffies} 0 0 1000 0 0 0 0 0 0")
        stat_path.write_text("\n".join(lines) + "\n")

    write_stat(0, 0)
    monitor = RaplMonitor(str(tmp_path), proc_stat_path=str(stat_path))
    monitor.read_snapshot()

    # Keep the process busy so the idle window does not learn a rate, and
    # let the 250 ms rate window elapse.
    spin_start = time.perf_counter()
    while time.perf_counter() - spin_start < 0.26:
        pass

    _write(package / "energy_uj", "1500\n")
    _write(core / "energy_uj", "1500\n")
    # 100 package jiffies = 1,000,000 us; 10 CPU jiffies = 100,000 us.
    write_stat(100, 10)
    monitor.read_snapshot()

    # 500 uJ / 1,000,000 us = 0.0005. The single-CPU denominator would
    # produce 0.005.
    assert monitor._rate_window.rate_uj_per_busy_us == pytest.approx(0.0005, rel=1e-6)


def test_idle_window_ignores_callback_duty_cycle():
    window = IdleWindow()
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US, 8, 0.0)
    # 3% process CPU is a 100 Hz / 0.3 ms callback, not idle.
    window.update(250_000, 1250.0, 2_000_000.0, RATE_WINDOW_US, 8, 7_500.0)
    assert window.rate_uj_per_us == 0.0


def test_idle_fraction_env_override(tmp_path, monkeypatch):
    monkeypatch.setenv("POIROT_IDLE_MIN_FRACTION", "0.02")
    monitor = RaplMonitor(str(tmp_path))
    assert monitor._idle_window.min_idle_fraction == pytest.approx(0.02)
