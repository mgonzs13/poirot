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

import re
from pathlib import Path

ENERGY_FIELDS = [
    "cpu_energy_uj",
    "cpu_total_energy_uj",
    "cpu_energy_exclusive_uj",
    "cpu_energy_domain",
    "cpu_id",
    "cpu_freq_mhz",
    "cpu_cycles",
    "energy_quality_flags",
]


def _source() -> str:
    return (
        Path(__file__).resolve().parents[1]
        / "src"
        / "poirot_recorder_node.cpp"
    ).read_text()


def _header_columns(source: str) -> list[str]:
    block = source.split("void PoirotRecorderNode::write_csv_header()")[1]
    block = block.split("void PoirotRecorderNode::data_callback")[0]
    text = "".join(re.findall(r'<<\s*"([^"]*)"', block))
    return [column for column in text.replace("\n", "").split(",") if column]


def test_header_contains_energy_context_columns():
    source = _source()
    for column in ENERGY_FIELDS:
        assert column in source


def test_schema_version_is_first():
    columns = _header_columns(_source())
    assert columns[0] == "schema_version"


def test_header_has_no_duplicate_columns():
    columns = _header_columns(_source())
    assert len(columns) == len(set(columns))


def test_header_and_row_energy_columns_are_in_the_same_order():
    source = _source()
    columns = _header_columns(source)
    header_positions = [columns.index(field) for field in ENERGY_FIELDS]
    assert header_positions == sorted(header_positions)

    row_block = source.split("// CPU metrics")[1].split("// GPU metrics")[0]
    row_positions = [row_block.index(f"data.{field}") for field in ENERGY_FIELDS]
    assert row_positions == sorted(row_positions)


def test_recorder_supports_backpressure_controls():
    source = _source()
    for token in ["qos_depth", "qos_reliable", "max_file_bytes", "rotate_csv"]:
        assert token in source
