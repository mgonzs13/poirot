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

from pathlib import Path

import pytest

from poirot.utils.rapl_monitor import (
    RATE_WINDOW_US,
    IdleWindow,
    RaplMonitor,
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
    assert RaplMonitor.dynamic_energy_uj(1000.0, 100_000.0, 0.005) == pytest.approx(
        500.0
    )


def test_dynamic_energy_never_negative():
    assert RaplMonitor.dynamic_energy_uj(100.0, 100_000.0, 0.01) == 0.0


def test_idle_window_learns_only_from_idle_windows():
    window = IdleWindow()
    # 250 ms, 8 CPUs, 1% busy -> idle; 250 uJ / 250 ms = 1 uJ/ms.
    window.update(0, 1000.0, 1000.0, RATE_WINDOW_US, 8)
    window.update(250_000, 1250.0, 3000.0, RATE_WINDOW_US, 8)
    assert window.rate_uj_per_us == pytest.approx(0.001)
    # Busy window must not overwrite the idle rate.
    window.update(500_000, 3000.0, 2_000_000.0, RATE_WINDOW_US, 8)
    assert window.rate_uj_per_us == pytest.approx(0.001)
