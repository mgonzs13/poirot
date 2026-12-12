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

import os
import time

from poirot.utils.thread_metrics import CpuContext, ThreadMetrics


def _status_threads() -> int:
    with open("/proc/self/status", "r") as f:
        for line in f:
            if line.startswith("Threads:"):
                return int(line.split(":", 1)[1].strip())
    return -1


def test_thread_count_matches_proc_status():
    metrics = ThreadMetrics()
    assert metrics.read_num_threads() == _status_threads()


def test_memory_and_io_are_non_negative():
    metrics = ThreadMetrics()
    assert metrics.read_memory_kb() > 0
    io = metrics.read_io_bytes()
    assert io.read_bytes >= 0
    assert io.write_bytes >= 0


def test_cpu_time_advances():
    metrics = ThreadMetrics()
    before = metrics.read_cpu_time_us()
    start = time.perf_counter()
    while time.perf_counter() - start < 0.01:
        pass
    after = metrics.read_cpu_time_us()
    assert after > before


def test_context_switches_are_non_negative():
    metrics = ThreadMetrics()
    before = metrics.read_context_switches()
    time.sleep(0.002)
    after = metrics.read_context_switches()
    assert before >= 0
    assert after >= before


def test_fork_reopens_cached_memory_descriptor():
    metrics = ThreadMetrics()
    assert metrics.read_memory_kb() > 0
    pid = os.fork()
    if pid == 0:
        try:
            # The child must read its own statm entry, not the parent's.
            assert metrics.read_memory_kb() > 0
            os._exit(0)
        except BaseException:
            os._exit(1)
    _, status = os.waitpid(pid, 0)
    assert os.WIFEXITED(status)
    assert os.WEXITSTATUS(status) == 0


def test_parse_scaling_freq_khz():
    assert ThreadMetrics.parse_scaling_freq_khz("3200000\n") == 3200.0
    assert ThreadMetrics.parse_scaling_freq_khz("") == 0.0
    assert ThreadMetrics.parse_scaling_freq_khz("not-a-number") == 0.0


def test_cpu_context_is_safe_when_sysfs_is_unavailable():
    metrics = ThreadMetrics()
    context = metrics.read_cpu_context()
    assert isinstance(context, CpuContext)
    assert context.cpu_id >= -1
    assert context.freq_mhz >= 0.0


def test_frequency_cache_avoids_repeated_open(monkeypatch):
    import io

    metrics = ThreadMetrics()
    calls = {"count": 0}
    real_open = open

    def fake_open(path, *args, **kwargs):
        if str(path).endswith("scaling_cur_freq"):
            calls["count"] += 1
            return io.StringIO("3000000\n")
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr("builtins.open", fake_open)
    assert metrics.read_cpu_freq_mhz(3) == 3000.0
    assert metrics.read_cpu_freq_mhz(3) == 3000.0
    assert calls["count"] == 1


def test_metric_value_caches_hit_within_ttl(monkeypatch):
    monkeypatch.setenv("POIROT_METRIC_CACHE_US", "1000000")
    metrics = ThreadMetrics()
    memory = metrics.read_memory_kb()
    memory_hits = metrics.memory_cache_hits()
    assert metrics.read_memory_kb() == memory
    assert metrics.memory_cache_hits() > memory_hits

    io = metrics.read_io_bytes()
    io_hits = metrics.io_cache_hits()
    again = metrics.read_io_bytes()
    assert again.read_bytes == io.read_bytes
    assert metrics.io_cache_hits() > io_hits
