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

import ctypes
import os
import time
import resource
import threading
from dataclasses import dataclass

from .sysfs_reader import SysfsReader


@dataclass
class IoBytes:
    """Structure to hold thread I/O byte counts."""

    read_bytes: int = 0
    write_bytes: int = 0


_SCHED_GETCPU_FUNCTION = None
_SCHED_GETCPU_RESOLVED = False


def sched_getcpu() -> int:
    """Return the current CPU, using a cached libc fallback if needed."""
    global _SCHED_GETCPU_FUNCTION, _SCHED_GETCPU_RESOLVED
    try:
        return int(os.sched_getcpu())
    except (AttributeError, OSError):
        pass
    if not _SCHED_GETCPU_RESOLVED:
        _SCHED_GETCPU_RESOLVED = True
        try:
            function = ctypes.CDLL(None).sched_getcpu
            function.restype = ctypes.c_int
            _SCHED_GETCPU_FUNCTION = function
        except (AttributeError, OSError, ValueError):
            _SCHED_GETCPU_FUNCTION = None
    if _SCHED_GETCPU_FUNCTION is None:
        return -1
    cpu = int(_SCHED_GETCPU_FUNCTION())
    return cpu if cpu >= 0 else -1


@dataclass
class CpuContext:
    """CPU the calling thread ran on and its effective frequency."""

    cpu_id: int = -1
    freq_mhz: float = 0.0


class ThreadMetrics:
    """
    Utility class for reading thread-level metrics.

    Provides methods for measuring CPU time, memory, I/O, and context
    switches for the current thread. The process memory and per-thread I/O
    descriptors are cached and read with os.pread; context switches use
    getrusage(RUSAGE_THREAD). All methods are thread-safe and read data for
    the calling thread.
    """

    def __init__(self) -> None:
        """Initialize cached descriptors."""
        self._statm_fd = -1
        self._statm_pid = -1
        self._io_local = threading.local()
        # Short-TTL frequency caches: the cpufreq read sits on the measured
        # start/stop path, so repeated calls must not reopen sysfs.
        self._freq_cache: dict[int, tuple[float, float]] = {}
        self._cpuinfo_cache: tuple[float, dict[int, float]] | None = None
        # Optional value caches for the slow /proc metrics. Disabled by
        # default so per-call deltas stay per-call; enable with
        # POIROT_METRIC_CACHE_US for high-rate workloads.
        self._metric_cache_us = int(
            os.environ.get("POIROT_METRIC_CACHE_US", "0") or 0
        )
        self._memory_cache_time = 0.0
        self._memory_cache_kb = 0
        self._memory_cache_hits = 0

    def __del__(self) -> None:
        """Close the cached process memory descriptor."""
        try:
            if self._statm_fd >= 0:
                os.close(self._statm_fd)
        except OSError:
            pass

    def read_cpu_time_us(self) -> int:
        """
        Read thread CPU time in microseconds.

        Returns:
            CPU time in microseconds.
        """
        try:
            return int(time.clock_gettime(time.CLOCK_THREAD_CPUTIME_ID) * 1_000_000)
        except (OSError, AttributeError):
            return 0

    def read_process_cpu_time_us(self) -> int:
        """
        Read process CPU time in microseconds.

        Returns:
            CPU time in microseconds.
        """
        try:
            return int(
                round(time.clock_gettime(time.CLOCK_PROCESS_CPUTIME_ID) * 1_000_000)
            )
        except (OSError, AttributeError):
            return 0

    @staticmethod
    def parse_scaling_freq_khz(text: str) -> float:
        """Parse a scaling_cur_freq value (kHz) into MHz."""
        try:
            return float(text.strip()) / 1000.0
        except (TypeError, ValueError):
            return 0.0

    def read_cpu_id(self) -> int:
        """Return the CPU the calling thread is running on, or -1."""
        return sched_getcpu()

    def read_cpu_freq_mhz(self, cpu_id: int | None = None) -> float:
        """Return the effective frequency of ``cpu_id`` in MHz."""
        if cpu_id is None or cpu_id < 0:
            cpu_id = self.read_cpu_id()
        if cpu_id < 0:
            return 0.0

        now = time.monotonic()
        cached = self._freq_cache.get(cpu_id)
        if cached is not None and now - cached[1] < 0.1:
            return cached[0]

        freq_path = (
            f"/sys/devices/system/cpu/cpu{cpu_id}/cpufreq/scaling_cur_freq"
        )
        try:
            with open(freq_path, "r") as handle:
                freq = self.parse_scaling_freq_khz(handle.read())
            if freq > 0.0:
                self._freq_cache[cpu_id] = (freq, now)
                return freq
        except OSError:
            pass

        if self._cpuinfo_cache is not None and now - self._cpuinfo_cache[0] < 0.5:
            freq = self._cpuinfo_cache[1].get(cpu_id, 0.0)
        else:
            freqs: dict[int, float] = {}
            current_cpu = -1
            try:
                with open("/proc/cpuinfo", "r") as handle:
                    for line in handle:
                        if line.startswith("processor"):
                            current_cpu = int(line.split(":", 1)[1].strip())
                        elif line.startswith("cpu MHz") and current_cpu >= 0:
                            freqs[current_cpu] = float(
                                line.split(":", 1)[1].strip()
                            )
            except (OSError, ValueError, IndexError):
                freqs = {}
            self._cpuinfo_cache = (now, freqs)
            freq = freqs.get(cpu_id, 0.0)

        if freq > 0.0:
            self._freq_cache[cpu_id] = (freq, now)
        return freq

    def read_cpu_context(self) -> CpuContext:
        """Return the CPU id and effective frequency for this thread."""
        cpu_id = self.read_cpu_id()
        if cpu_id < 0:
            return CpuContext()
        return CpuContext(cpu_id, self.read_cpu_freq_mhz(cpu_id))

    def memory_cache_hits(self) -> int:
        """Return the number of memory-value cache hits."""
        return self._memory_cache_hits

    def io_cache_hits(self) -> int:
        """Return the number of I/O-value cache hits for this thread."""
        return getattr(self._io_local, "hits", 0)

    def read_memory_kb(self) -> int:
        """
        Read process resident memory in KB.

        Returns:
            Memory usage in KB.
        """
        now = time.monotonic()
        if (
            self._metric_cache_us > 0
            and self._memory_cache_kb > 0
            and now - self._memory_cache_time < self._metric_cache_us / 1e6
        ):
            self._memory_cache_hits += 1
            return self._memory_cache_kb

        value = 0
        try:
            pid = os.getpid()
            if self._statm_fd < 0 or self._statm_pid != pid:
                if self._statm_fd >= 0:
                    os.close(self._statm_fd)
                self._statm_fd = os.open("/proc/self/statm", os.O_RDONLY)
                self._statm_pid = pid

            data = os.pread(self._statm_fd, 128, 0).decode("ascii", "ignore")
            fields = data.split()
            if len(fields) >= 2:
                page_kb = os.sysconf("SC_PAGE_SIZE") // 1024
                value = int(fields[1]) * page_kb
        except (OSError, ValueError):
            pass

        if value == 0:
            # Fallback to the full status file.
            try:
                status_path = SysfsReader.get_thread_status_path("status")
                with open(status_path, "r") as f:
                    for line in f:
                        if line.startswith("VmRSS:"):
                            parts = line.split()
                            if len(parts) >= 2:
                                value = int(parts[1])
                                break
            except (OSError, ValueError):
                pass

        if self._metric_cache_us > 0:
            self._memory_cache_time = now
            self._memory_cache_kb = value
        return value

    def read_io_bytes(self) -> IoBytes:
        """
        Read thread I/O bytes.

        Returns:
            IoBytes structure with read and write byte counts.
        """
        now = time.monotonic()
        state = self._io_local
        if (
            self._metric_cache_us > 0
            and getattr(state, "value_time", 0.0) > 0.0
            and now - state.value_time < self._metric_cache_us / 1e6
        ):
            state.hits = getattr(state, "hits", 0) + 1
            return IoBytes(
                getattr(state, "value_read", 0),
                getattr(state, "value_write", 0),
            )

        io_bytes = IoBytes()
        try:
            pid = os.getpid()
            tid = threading.get_native_id()
            fd = getattr(state, "fd", -1)
            if (
                fd < 0
                or getattr(state, "pid", None) != pid
                or getattr(state, "tid", None) != tid
            ):
                if fd >= 0:
                    os.close(fd)
                io_path = SysfsReader.get_thread_status_path("io")
                fd = os.open(io_path, os.O_RDONLY)
                state.fd = fd
                state.pid = pid
                state.tid = tid

            data = os.pread(fd, 512, 0).decode("ascii", "ignore")
            for line in data.splitlines():
                if line.startswith("read_bytes:"):
                    io_bytes.read_bytes = int(line.split(":", 1)[1].strip())
                elif line.startswith("write_bytes:"):
                    io_bytes.write_bytes = int(line.split(":", 1)[1].strip())
        except (OSError, ValueError):
            # Fallback to reopening the thread I/O file.
            try:
                io_path = SysfsReader.get_thread_status_path("io")
                with open(io_path, "r") as f:
                    for line in f:
                        if line.startswith("read_bytes:"):
                            io_bytes.read_bytes = int(
                                line.split(":", 1)[1].strip()
                            )
                        elif line.startswith("write_bytes:"):
                            io_bytes.write_bytes = int(
                                line.split(":", 1)[1].strip()
                            )
            except (OSError, ValueError):
                pass

        if self._metric_cache_us > 0:
            state.value_time = now
            state.value_read = io_bytes.read_bytes
            state.value_write = io_bytes.write_bytes
        return io_bytes

    def read_context_switches(self) -> int:
        """
        Read thread context switches (voluntary + non-voluntary).

        Returns:
            Total number of context switches.
        """
        try:
            usage = resource.getrusage(resource.RUSAGE_THREAD)
            return int(usage.ru_nvcsw + usage.ru_nivcsw)
        except (OSError, AttributeError, ValueError):
            pass

        # Fallback to the status file.
        try:
            status_path = SysfsReader.get_thread_status_path("status")
            voluntary = 0
            nonvoluntary = 0
            with open(status_path, "r") as f:
                for line in f:
                    if line.startswith("voluntary_ctxt_switches:"):
                        voluntary = int(line.split(":", 1)[1].strip())
                    elif line.startswith("nonvoluntary_ctxt_switches:"):
                        nonvoluntary = int(line.split(":", 1)[1].strip())
            return voluntary + nonvoluntary
        except (OSError, ValueError):
            return 0

    def get_pid(self) -> int:
        """
        Get the current thread's PID.

        Returns:
            Thread PID.
        """
        return os.getpid()

    def read_num_threads(self) -> int:
        """
        Read process thread count.

        Returns:
            Number of threads.
        """
        try:
            # Field 20 of /proc/self/stat is num_threads. After the
            # parenthesized comm field, the state is field 3 (index 0), so
            # num_threads is index 17.
            with open("/proc/self/stat", "r") as f:
                line = f.readline()
            close_paren = line.rfind(")")
            if close_paren >= 0:
                fields = line[close_paren + 2 :].split()
                if len(fields) > 17:
                    return int(fields[17])
        except (OSError, ValueError):
            pass

        # Fallback to /proc/self/status.
        try:
            with open("/proc/self/status", "r") as f:
                for line in f:
                    if line.startswith("Threads:"):
                        return int(line.split(":", 1)[1].strip())
        except (OSError, ValueError):
            pass

        return 1
