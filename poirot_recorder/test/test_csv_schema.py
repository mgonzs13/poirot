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

HEADER = "timestamp_sec,timestamp_nanosec,"


def test_header_contains_energy_context_columns():
    source = (
        Path(__file__).resolve().parents[1]
        / "src"
        / "poirot_recorder_node.cpp"
    ).read_text()
    for column in [
        "cpu_energy_exclusive_uj",
        "cpu_energy_domain",
        "cpu_id",
        "cpu_freq_mhz",
        "cpu_cycles",
        "energy_quality_flags",
    ]:
        assert column in source
