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

from poirot.utils.rapl_monitor import (
    QUALITY_DOMAIN_FALLBACK,
    QUALITY_FREQ_CHANGED,
    QUALITY_IDLE_NOT_CALIBRATED,
    QUALITY_OVERLAP,
    QUALITY_NESTED,
    QUALITY_SHORT_INTERVAL,
    RaplMonitor,
)


def test_short_interval_flag():
    flags = RaplMonitor.quality_flags(1000.0, 1000.0, False, 3, 3, "core")
    assert flags & QUALITY_SHORT_INTERVAL


def test_nested_flag():
    flags = RaplMonitor.quality_flags(50000.0, 50000.0, True, 3, 3, "core")
    assert flags & QUALITY_NESTED


def test_frequency_change_flag():
    flags = RaplMonitor.quality_flags(50000.0, 50000.0, False, 3, 7, "core")
    assert flags & QUALITY_FREQ_CHANGED
    flags = RaplMonitor.quality_flags(50000.0, 50000.0, False, -1, 7, "core")
    assert flags & QUALITY_FREQ_CHANGED


def test_domain_fallback_flag():
    flags = RaplMonitor.quality_flags(50000.0, 50000.0, False, 3, 3, "package")
    assert flags & QUALITY_DOMAIN_FALLBACK


def test_clean_call_has_no_flags():
    flags = RaplMonitor.quality_flags(50000.0, 50000.0, False, 3, 3, "core")
    assert flags == 0


def test_cycles_from_time_and_frequency():
    assert RaplMonitor.cpu_cycles(1000.0, 3000.0) == 3_000_000.0


def test_data_message_has_energy_context_fields():
    from poirot_msgs.msg import Data

    fields = set(Data.get_fields_and_field_types())
    assert {
        "cpu_id",
        "cpu_freq_mhz",
        "cpu_cycles",
        "cpu_energy_exclusive_uj",
        "cpu_selected_energy_uj",
        "energy_quality_flags",
        "cpu_energy_domain",
    } <= fields


def test_idle_not_calibrated_flag():
    flags = RaplMonitor.quality_flags(
        50000.0, 50000.0, False, 3, 3, "core", 1, False
    )
    assert flags & QUALITY_IDLE_NOT_CALIBRATED


def test_overlap_flag():
    flags = RaplMonitor.quality_flags(
        50000.0, 50000.0, False, 3, 3, "core", 1, True, True
    )
    assert flags & QUALITY_OVERLAP


def test_multi_process_flag():
    flags = RaplMonitor.quality_flags(
        50000.0, 50000.0, False, 3, 3, "core", 1, True, False, 100000.0
    )
    assert flags & 16


def test_gpu_window_flag():
    assert RaplMonitor.gpu_window_flags(1000.0, 2000.0) == 1
    assert RaplMonitor.gpu_window_flags(2000.0, 1000.0) == 0
    assert RaplMonitor.gpu_window_flags(0.0, 1000.0) == 0
