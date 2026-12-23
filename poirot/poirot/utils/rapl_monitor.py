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
import threading
import time
from dataclasses import dataclass

from poirot.utils.sysfs_reader import SysfsReader
from poirot.utils.thread_metrics import sched_getcpu

RAPL_PATH = "/sys/class/powercap/intel-rapl"
RATE_WINDOW_US = 250_000
MIN_INTERVAL_US = 20_000.0
DOMAIN_PREFERENCE = ("core", "package")
IDLE_MIN_FRACTION = 0.001

QUALITY_OK = 0
QUALITY_SHORT_INTERVAL = 1
QUALITY_NESTED = 2
QUALITY_FREQ_CHANGED = 4
QUALITY_DOMAIN_FALLBACK = 8
QUALITY_MULTI_PROCESS = 16
QUALITY_MULTI_SOCKET = 32
QUALITY_IDLE_NOT_CALIBRATED = 64
QUALITY_OVERLAP = 128
MIN_ENERGY_DELTA_UJ = 100.0
BUSY_CACHE_US = 20_000
PACKAGE_CACHE_US = 100_000
TOPOLOGY_CACHE_US = 5_000_000


@dataclass
class EnergySnapshot:
    """Point-in-time CPU energy and system busy-time reading."""

    energy_uj: float = 0.0
    package_energy_uj: float = 0.0
    busy_us: float = 0.0
    package_busy_us: float = 0.0
    time_us: int = 0
    valid: bool = False
    domain: str = ""
    package_count: int = 0
    package_valid: bool = False
    process_cpu_us: float = 0.0
    cpu_id: int = -1
    socket_id: int = -1
    socket_energy_uj: float = 0.0
    socket_valid: bool = False
    core_type: int = -1
    smt_enabled: bool = False


class DomainCounter:
    """Wrap-aware accumulator for one RAPL powercap domain."""

    def __init__(self, fd: int, max_uj: float) -> None:
        self.fd = fd
        self.initialized = False
        self.last_uj = 0.0
        self.max_uj = max_uj
        self.accumulated_uj = 0.0

    def read(self, fd: int) -> float:
        """Read the raw counter and return the accumulated delta."""
        if fd < 0:
            return -1.0

        try:
            data = os.pread(fd, 64, 0)
            current = float(data.decode("ascii", "ignore").strip())
        except (OSError, ValueError):
            return -1.0
        if current < 0.0:
            return -1.0

        if not self.initialized:
            self.initialized = True
            self.last_uj = current
            return self.accumulated_uj

        if self.initialized:
            if current < self.last_uj:
                if self.max_uj > 0.0:
                    self.accumulated_uj += self.max_uj - self.last_uj + current
            else:
                self.accumulated_uj += current - self.last_uj

        self.last_uj = current
        return self.accumulated_uj

    def close(self) -> None:
        """Close the domain descriptor."""
        if self.fd >= 0:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = -1


class IdleWindow:
    """Lazy estimator of package energy per wall microsecond while idle."""

    def __init__(self) -> None:
        self.rate_uj_per_us = 0.0
        self.initialized = False
        self.start_time_us = 0
        self.start_energy_uj = 0.0
        self.start_busy_us = 0.0
        self.start_process_cpu_us = 0.0
        self.min_idle_fraction = IDLE_MIN_FRACTION

    def update(
        self,
        now_us: int,
        energy_uj: float,
        busy_us: float,
        window_us: int,
        cpu_count: int,
        process_cpu_us: float = 0.0,
    ) -> None:
        """Refresh the idle rate when the profiled process was idle."""
        if not self.initialized:
            self.initialized = True
            self.start_time_us = now_us
            self.start_energy_uj = energy_uj
            self.start_busy_us = busy_us
            self.start_process_cpu_us = process_cpu_us
            return

        if now_us - self.start_time_us < window_us:
            return

        wall_us = now_us - self.start_time_us
        delta_energy_uj = energy_uj - self.start_energy_uj
        delta_process_cpu_us = process_cpu_us - self.start_process_cpu_us
        if (
            delta_energy_uj > 0.0
            and delta_process_cpu_us <= self.min_idle_fraction * wall_us
        ):
            self.rate_uj_per_us = delta_energy_uj / wall_us

        self.start_time_us = now_us
        self.start_energy_uj = energy_uj
        self.start_busy_us = busy_us
        self.start_process_cpu_us = process_cpu_us


class RateWindow:
    """Lazy windowed estimator of energy per system busy microsecond."""

    def __init__(self) -> None:
        self.rate_uj_per_busy_us = 0.0
        self.start_energy_uj = 0.0
        self.start_busy_us = 0.0
        self.start_time_us = 0
        self.initialized = False

    def update(
        self,
        now_us: int,
        energy_uj: float,
        busy_us: float,
        window_us: int,
        idle_rate_uj_per_us: float = 0.0,
        min_energy_uj: float = 0.0,
        max_window_us: int = 1_000_000,
    ) -> None:
        """Refresh the rate when enough energy has accumulated."""
        if not self.initialized:
            self.initialized = True
            self.start_time_us = now_us
            self.start_energy_uj = energy_uj
            self.start_busy_us = busy_us
            return

        if now_us - self.start_time_us < window_us:
            return

        delta_wall_us = now_us - self.start_time_us
        delta_energy_uj = (
            energy_uj
            - self.start_energy_uj
            - idle_rate_uj_per_us * delta_wall_us
        )
        delta_busy_us = busy_us - self.start_busy_us
        if (
            delta_energy_uj < min_energy_uj
            and now_us - self.start_time_us < max_window_us
        ):
            return
        if delta_energy_uj > 0.0 and delta_busy_us > 0.0:
            self.rate_uj_per_busy_us = delta_energy_uj / delta_busy_us

        self.start_time_us = now_us
        self.start_energy_uj = energy_uj
        self.start_busy_us = busy_us


class RaplMonitor:
    """
    Class for monitoring CPU energy consumption via RAPL.
    """

    def __init__(
        self,
        rapl_root: str = RAPL_PATH,
        idle_min_fraction: float = IDLE_MIN_FRACTION,
        cpu_root: str = "/sys/devices/system/cpu",
        energy_scope: str = "",
        proc_stat_path: str = "/proc/stat",
    ) -> None:
        """
        Constructor.

        Args:
            rapl_root: Directory containing the powercap domain entries.
            idle_min_fraction: Busy fraction below which a window is idle.
            cpu_root: Root of the CPU topology tree.
            energy_scope: "package" (default) or "thread".
            proc_stat_path: Path to the proc-stat file (injectable for tests).
        """
        # Mutex for thread-safe RAPL readings
        self._rapl_mutex = threading.Lock()
        # Root of the powercap hierarchy (injectable for tests).
        self._rapl_root: str = rapl_root
        self._cpu_root: str = cpu_root
        self._proc_stat_path: str = proc_stat_path
        scope = energy_scope or os.environ.get("POIROT_ENERGY_SCOPE", "package")
        self._energy_scope = "thread" if scope == "thread" else "package"
        idle_env = os.environ.get("POIROT_IDLE_MIN_FRACTION")
        if idle_env:
            try:
                value = float(idle_env)
                if 0.0 <= value <= 1.0:
                    idle_min_fraction = value
            except ValueError:
                pass
        self._package_ids: list[int] = []
        self._host_max_freq_khz = 0
        self._host_max_freq_khz = self._detect_host_max_freq()
        self._topology_cache: dict[int, tuple[int, int, bool, int]] = {}
        self._busy_cache: dict[int, tuple[int, float, float]] = {}
        self._package_cache: tuple[int, float] = (0, 0.0)
        # Domain name -> sysfs paths (one per package for core/package).
        self._domain_paths: dict[str, list[str]] = {}
        # Domain name -> wrap-aware counters.
        self._counters: dict[str, list[DomainCounter]] = {}
        # Selected domain name (core preferred, package fallback).
        self._selected_domain: str = ""
        # Lazy fallback rate window.
        self._rate_window = RateWindow()
        self._last_dynamic_energy_uj = 0.0
        # Lazy idle-energy window.
        self._idle_window = IdleWindow()
        self._idle_window.min_idle_fraction = idle_min_fraction
        self._idle_min_fraction = idle_min_fraction
        self._cpu_count = self.online_cpu_count()

        # Cached descriptor for /proc/stat.
        self._stat_fd = -1

        self._domain_paths = self._discover_domains()
        self._selected_domain = self.select_domain(self._domain_paths)
        self._stat_fd = self._open_stat_file()

    def __del__(self) -> None:
        """Close the cached descriptors."""
        try:
            for counters in self._counters.values():
                for counter in counters:
                    counter.close()
            if self._stat_fd >= 0:
                os.close(self._stat_fd)
        except (OSError, AttributeError):
            pass

    def _open_stat_file(self) -> int:
        """Open the configured proc-stat file, returning -1 on failure."""
        try:
            return os.open(self._proc_stat_path, os.O_RDONLY)
        except OSError:
            return -1

    @staticmethod
    def attribute_energy(
        delta_energy_uj: float,
        delta_busy_us: float,
        thread_cpu_delta_us: float,
        rate_uj_per_busy_us: float,
    ) -> float:
        """Attribute a measured package-energy delta to a thread."""
        if thread_cpu_delta_us <= 0.0:
            return 0.0

        if (
            delta_energy_uj > 0.0
            and delta_busy_us >= MIN_INTERVAL_US
            and thread_cpu_delta_us >= MIN_INTERVAL_US
        ):
            share = thread_cpu_delta_us / delta_busy_us
            share = max(0.0, min(1.0, share))
            return delta_energy_uj * share

        if rate_uj_per_busy_us > 0.0:
            return rate_uj_per_busy_us * thread_cpu_delta_us

        return 0.0

    @staticmethod
    def parse_proc_stat_line_busy_us(line: str, clk_tck: float) -> float:
        """Parse a `cpu`/`cpuN` /proc/stat line into busy time."""
        parts = line.split()
        if not parts or not parts[0].startswith("cpu") or len(parts) < 9:
            return 0.0

        try:
            values = [float(value) for value in parts[1:9]]
        except ValueError:
            return 0.0

        if clk_tck <= 0:
            clk_tck = 100.0

        busy_jiffies = (
            values[0] + values[1] + values[2] + values[5] + values[6] + values[7]
        )
        return busy_jiffies * 1_000_000.0 / clk_tck

    @staticmethod
    def parse_proc_stat_busy_us(line: str, clk_tck: float) -> float:
        """Parse the aggregate `cpu` line of /proc/stat into busy time."""
        parts = line.split()
        if not parts or parts[0] != "cpu":
            return 0.0
        return RaplMonitor.parse_proc_stat_line_busy_us(line, clk_tck)

    @staticmethod
    def select_domain(domains: dict[str, list[str]]) -> str:
        """Return the preferred RAPL domain present in ``domains``."""
        for name in DOMAIN_PREFERENCE:
            if domains.get(name):
                return name
        return ""

    @staticmethod
    def dynamic_energy_uj(
        delta_energy_uj: float,
        delta_wall_us: float,
        idle_rate_uj_per_us: float,
    ) -> float:
        """Return the non-idle part of a measured energy delta."""
        return max(
            0.0, delta_energy_uj - idle_rate_uj_per_us * max(0.0, delta_wall_us)
        )

    @staticmethod
    def online_cpu_count() -> int:
        """Return the number of online CPUs, falling back to os.cpu_count()."""
        try:
            count = int(os.sysconf("SC_NPROCESSORS_ONLN"))
            if count > 0:
                return count
        except (AttributeError, ValueError, OSError):
            pass
        return os.cpu_count() or 1

    @staticmethod
    def snapshot_domain(
        start: EnergySnapshot, end: EnergySnapshot
    ) -> str:
        """Return a domain name only when the corresponding snapshot is valid."""
        if end.valid and end.domain:
            return end.domain
        if start.valid and start.domain:
            return start.domain
        return ""

    @staticmethod
    def mean_freq_mhz(start_freq_mhz: float, end_freq_mhz: float) -> float:
        """Return the mean of the valid start/end frequency samples."""
        valid = [freq for freq in (start_freq_mhz, end_freq_mhz) if freq > 0.0]
        return sum(valid) / len(valid) if valid else 0.0

    @staticmethod
    def package_energy_delta_uj(
        start: EnergySnapshot, end: EnergySnapshot
    ) -> float:
        """Return the raw package-domain delta for a call."""
        if not start.valid or not end.valid:
            return 0.0
        return end.package_energy_uj - start.package_energy_uj

    @staticmethod
    def quality_flags(
        thread_cpu_delta_us: float,
        delta_busy_us: float,
        has_parent: bool,
        start_cpu_id: int,
        end_cpu_id: int,
        domain: str,
        package_count: int = 1,
        idle_calibrated: bool = True,
        overlap: bool = False,
        process_cpu_delta_us: float = 0.0,
    ) -> int:
        """Return the bitmask of attribution caveats for one call."""
        flags = QUALITY_OK
        if (
            thread_cpu_delta_us < MIN_INTERVAL_US
            or delta_busy_us < MIN_INTERVAL_US
        ):
            flags |= QUALITY_SHORT_INTERVAL
        if has_parent:
            flags |= QUALITY_NESTED
        if start_cpu_id < 0 or end_cpu_id < 0 or start_cpu_id != end_cpu_id:
            flags |= QUALITY_FREQ_CHANGED
        if domain != "core":
            flags |= QUALITY_DOMAIN_FALLBACK
        if package_count > 1:
            flags |= QUALITY_MULTI_SOCKET
        if not idle_calibrated:
            flags |= QUALITY_IDLE_NOT_CALIBRATED
        if overlap:
            flags |= QUALITY_OVERLAP
        if (
            thread_cpu_delta_us > 0.0
            and process_cpu_delta_us > 1.5 * thread_cpu_delta_us
        ):
            flags |= QUALITY_MULTI_PROCESS
        return flags

    @staticmethod
    def gpu_window_flags(wall_time_us: float, gpu_window_us: float) -> int:
        """Return high-byte flags for the GPU sampler window."""
        return 1 if gpu_window_us > wall_time_us > 0.0 else 0

    @property
    def last_dynamic_energy_uj(self) -> float:
        """Return the last dynamic energy delta used for attribution."""
        return self._last_dynamic_energy_uj

    @staticmethod
    def energy_resolution_ok(dynamic_energy_uj: float) -> bool:
        """Return False when a call is below the useful counter resolution."""
        return dynamic_energy_uj >= MIN_ENERGY_DELTA_UJ

    @staticmethod
    def cpu_cycles(cpu_time_us: float, freq_mhz: float) -> float:
        """Return approximate cycles from CPU microseconds and MHz."""
        if cpu_time_us <= 0.0 or freq_mhz <= 0.0:
            return 0.0
        return cpu_time_us * freq_mhz

    def _add_domain(self, domains: dict[str, list[str]], key: str,
                    domain_path: str) -> None:
        """Open one domain counter and append it to the domain bucket."""
        name_path = os.path.join(domain_path, "name")
        energy_path = os.path.join(domain_path, "energy_uj")
        if not os.path.exists(name_path) or not os.path.exists(energy_path):
            return

        max_range_path = os.path.join(domain_path, "max_energy_range_uj")
        max_uj = (
            SysfsReader.read_double(max_range_path)
            if os.path.exists(max_range_path)
            else 0.0
        )
        try:
            fd = os.open(energy_path, os.O_RDONLY)
        except OSError:
            return

        domains.setdefault(key, []).append(domain_path)
        self._counters.setdefault(key, []).append(
            DomainCounter(fd=fd, max_uj=max_uj)
        )

    def _discover_domains(self) -> dict[str, list[str]]:
        """Discover all package/core/uncore domains and open their counters."""
        domains: dict[str, list[str]] = {}
        try:
            if not os.path.isdir(self._rapl_root):
                return domains
            entries = sorted(os.listdir(self._rapl_root))
        except OSError:
            return domains

        packages: list[tuple[str, str]] = []
        for entry in entries:
            domain_path = os.path.join(self._rapl_root, entry)
            name_path = os.path.join(domain_path, "name")
            if not os.path.exists(name_path):
                continue
            domain_name = SysfsReader.read_string(name_path).strip().lower()
            if "package" in domain_name:
                packages.append((entry, domain_path))

        for package_entry, package_path in packages:
            self._add_domain(domains, "package", package_path)
            package_name = SysfsReader.read_string(
                os.path.join(package_path, "name")
            ).strip()
            digits = "".join(ch for ch in package_name if ch.isdigit())
            self._package_ids.append(int(digits) if digits else len(self._package_ids))
            candidates = []
            try:
                candidates.extend(
                    os.path.join(package_path, entry)
                    for entry in os.listdir(package_path)
                )
            except OSError:
                pass
            candidates.extend(
                os.path.join(self._rapl_root, entry)
                for entry in entries
                if entry.startswith(package_entry + ":")
            )
            for sub_path in candidates:
                name_path = os.path.join(sub_path, "name")
                if not os.path.exists(name_path):
                    continue
                sub_name = SysfsReader.read_string(name_path).strip().lower()
                if sub_name == "core":
                    self._add_domain(domains, "core", sub_path)
                elif sub_name == "uncore":
                    self._add_domain(domains, "uncore", sub_path)

        return domains

    def _topology(self, cpu_id: int) -> tuple[int, int, bool]:
        """Return (socket, core_type, smt) for a CPU, cached once."""
        if cpu_id < 0:
            return (-1, -1, False)
        now_us = time.monotonic_ns() // 1_000
        cached = self._topology_cache.get(cpu_id)
        if cached is not None and now_us - cached[3] < TOPOLOGY_CACHE_US:
            return (cached[0], cached[1], cached[2])
        topology = (
            self._socket_for_cpu(cpu_id),
            self._core_type(cpu_id),
            self._smt_enabled(cpu_id),
            now_us,
        )
        self._topology_cache[cpu_id] = topology
        return (topology[0], topology[1], topology[2])

    def _detect_host_max_freq(self) -> int:
        """Return the highest cpuinfo_max_freq across online CPUs."""
        try:
            entries = os.listdir(self._cpu_root)
        except OSError:
            return 0
        maximum = 0
        for entry in entries:
            if not entry.startswith("cpu"):
                continue
            path = os.path.join(
                self._cpu_root, entry, "cpufreq", "cpuinfo_max_freq"
            )
            try:
                with open(path, "r") as handle:
                    maximum = max(maximum, int(handle.read().strip()))
            except (OSError, ValueError):
                continue
        return maximum

    def _core_type(self, cpu_id: int) -> int:
        """Return the hybrid core type (1 = E-core, 2 = P-core), or -1."""
        if cpu_id < 0:
            return -1
        path = os.path.join(
            self._cpu_root, f"cpu{cpu_id}", "topology", "core_type"
        )
        try:
            with open(path, "r") as handle:
                return int(handle.read().strip())
        except (OSError, ValueError):
            pass
        if self._host_max_freq_khz > 0:
            freq_path = os.path.join(
                self._cpu_root,
                f"cpu{cpu_id}",
                "cpufreq",
                "cpuinfo_max_freq",
            )
            try:
                with open(freq_path, "r") as handle:
                    freq = int(handle.read().strip())
                return 1 if freq < 0.85 * self._host_max_freq_khz else 2
            except (OSError, ValueError):
                pass
        return -1

    def _smt_enabled(self, cpu_id: int) -> bool:
        """Return True when the CPU has more than one SMT sibling."""
        if cpu_id < 0:
            return False
        path = os.path.join(
            self._cpu_root, f"cpu{cpu_id}", "topology", "thread_siblings_list"
        )
        try:
            with open(path, "r") as handle:
                siblings = handle.read().strip()
        except OSError:
            return False
        return "," in siblings or "-" in siblings

    def _socket_for_cpu(self, cpu_id: int) -> int:
        """Map a CPU id to the package index used by the counters."""
        if cpu_id < 0:
            return -1
        path = os.path.join(
            self._cpu_root,
            f"cpu{cpu_id}",
            "topology",
            "physical_package_id",
        )
        try:
            with open(path, "r") as handle:
                package_id = int(handle.read().strip())
        except (OSError, ValueError):
            return -1
        try:
            return self._package_ids.index(package_id)
        except ValueError:
            return -1

    def _read_domain_for_socket_uj_locked(
        self, domain: str, socket_id: int
    ) -> float:
        """Read the domain counter for one package; caller holds _rapl_mutex."""
        counters = self._counters.get(domain, [])
        if socket_id < 0 or socket_id >= len(counters):
            return -1.0
        counter = counters[socket_id]
        return counter.read(counter.fd)

    def _read_domain_uj_locked(self, domain: str) -> float:
        """Read and sum all counters for a domain; caller holds _rapl_mutex."""
        counters = self._counters.get(domain, [])
        if not counters:
            return -1.0
        values = [counter.read(counter.fd) for counter in counters]
        valid = [value for value in values if value >= 0.0]
        return sum(valid) if valid else -1.0

    def read_energy_uj(self) -> float:
        """
        Read accumulated package energy in microjoules.

        This keeps the historical package-domain contract used by the
        experiment scripts and by ``cpu_total_energy_uj``.

        Returns:
            Accumulated package energy in microjoules, or -1.0 when RAPL is
            unavailable.
        """
        with self._rapl_mutex:
            return self._read_domain_uj_locked("package")

    def read_package_energy_uj(self) -> float:
        """Read accumulated package-domain energy in microjoules."""
        with self._rapl_mutex:
            return self._read_domain_uj_locked("package")

    def read_selected_energy_uj(self) -> float:
        """Read accumulated selected-domain (core-preferred) energy."""
        with self._rapl_mutex:
            return self._read_domain_uj_locked(self._selected_domain)

    @staticmethod
    def _read_cpu_id() -> int:
        """Return the CPU the calling thread is running on, or -1."""
        return sched_getcpu()

    @staticmethod
    def _read_process_cpu_us() -> float:
        """Return process CPU time in microseconds."""
        try:
            return float(
                time.clock_gettime(time.CLOCK_PROCESS_CPUTIME_ID) * 1_000_000.0
            )
        except (AttributeError, OSError):
            return 0.0

    def _read_busy_us_locked(self, cpu_id: int = -1) -> tuple[float, float]:
        """Read per-CPU and package-wide busy time from /proc/stat."""
        now_us = time.monotonic_ns() // 1_000
        cached = self._busy_cache.get(cpu_id)
        if cached is not None and now_us - cached[0] < BUSY_CACHE_US:
            return cached[1], cached[2]
        if self._stat_fd < 0:
            self._stat_fd = self._open_stat_file()
        if self._stat_fd < 0:
            return 0.0, 0.0

        try:
            data = os.pread(self._stat_fd, 8192, 0)
            lines = data.decode("ascii", "ignore").splitlines()
            clk_tck = float(os.sysconf("SC_CLK_TCK"))
        except (OSError, ValueError, IndexError):
            return 0.0, 0.0

        target = f"cpu{cpu_id}" if cpu_id >= 0 else "cpu"
        cpu_busy = 0.0
        for line in lines:
            if line.startswith(target + " "):
                cpu_busy = self.parse_proc_stat_line_busy_us(line, clk_tck)
                break
        package_busy = self.parse_proc_stat_busy_us(lines[0], clk_tck)
        self._busy_cache[cpu_id] = (now_us, cpu_busy, package_busy)
        return cpu_busy, package_busy

    def _cached_domain_sum_locked(
        self, domain: str, cache: tuple[int, float], now_us: int
    ) -> tuple[float, tuple[int, float]]:
        if now_us - cache[0] < PACKAGE_CACHE_US:
            return cache[1], cache
        value = self._read_domain_uj_locked(domain)
        return value, (now_us, value)

    @property
    def energy_scope(self) -> str:
        """Return the active attribution scope."""
        return self._energy_scope

    @property
    def topology_cache_size(self) -> int:
        """Return the number of cached CPU topology entries."""
        return len(self._topology_cache)

    @property
    def idle_rate_uj_per_us(self) -> float:
        """Return the learned idle energy rate."""
        return self._idle_window.rate_uj_per_us

    def read_snapshot(self) -> EnergySnapshot:
        """
        Read a combined CPU energy and system busy-time snapshot.

        Returns:
            Snapshot; `valid` is False when RAPL is unreadable.
        """
        with self._rapl_mutex:
            cpu_id = self._read_cpu_id()
            socket_id, core_type, smt_enabled = self._topology(cpu_id)
            now_us = time.monotonic_ns() // 1_000
            socket_energy_uj = self._read_domain_for_socket_uj_locked(
                self._selected_domain, socket_id
            )
            package_paths = self._domain_paths.get("package", [])
            single_package = len(package_paths) == 1
            if single_package and socket_energy_uj >= 0.0:
                energy_uj = socket_energy_uj
            else:
                energy_uj = self._read_domain_uj_locked(self._selected_domain)
            if (
                single_package
                and self._selected_domain == "package"
                and socket_energy_uj >= 0.0
            ):
                package_uj = socket_energy_uj
            else:
                package_uj = self._read_domain_uj_locked("package")
            if package_uj < 0.0:
                package_uj = energy_uj

            package_count = len(self._domain_paths.get("package", []))
            cpu_busy_us, package_busy_us = self._read_busy_us_locked(cpu_id)
            snapshot = EnergySnapshot(
                energy_uj=max(0.0, energy_uj),
                package_energy_uj=max(0.0, package_uj),
                busy_us=cpu_busy_us,
                package_busy_us=package_busy_us,
                time_us=now_us,
                valid=energy_uj >= 0.0,
                process_cpu_us=self._read_process_cpu_us(),
                cpu_id=cpu_id,
                socket_id=socket_id,
                socket_energy_uj=max(0.0, socket_energy_uj),
                socket_valid=socket_energy_uj >= 0.0,
                core_type=core_type,
                smt_enabled=smt_enabled,
                domain=self._selected_domain,
                package_count=package_count,
                package_valid=package_count > 0 and package_uj >= 0.0,
            )

            attribution_energy_uj = (
                snapshot.socket_energy_uj
                if snapshot.socket_valid
                else snapshot.energy_uj
            )
            attribution_busy_us = (
                snapshot.package_busy_us
                if self._energy_scope == "package"
                else snapshot.busy_us
            )
            if snapshot.valid:
                self._idle_window.update(
                    now_us,
                    attribution_energy_uj,
                    attribution_busy_us,
                    RATE_WINDOW_US,
                    self._cpu_count,
                    snapshot.process_cpu_us,
                )
                self._rate_window.update(
                    now_us,
                    attribution_energy_uj,
                    attribution_busy_us,
                    RATE_WINDOW_US,
                    self._idle_window.rate_uj_per_us,
                    MIN_ENERGY_DELTA_UJ,
                )

            return snapshot

    def calculate_call_energy_uj(
        self,
        start: EnergySnapshot,
        end: EnergySnapshot,
        thread_cpu_delta_us: float,
    ) -> float:
        """
        Calculate the CPU energy attributed to a profiled call.

        Args:
            start: Snapshot taken at function start.
            end: Snapshot taken at function end.
            thread_cpu_delta_us: Thread CPU time consumed by the call.

        Returns:
            Attributed energy in microjoules (never negative).
        """
        if not start.valid or not end.valid:
            return 0.0

        if (
            start.socket_valid
            and end.socket_valid
            and start.socket_id == end.socket_id
        ):
            delta_energy_uj = end.socket_energy_uj - start.socket_energy_uj
        else:
            delta_energy_uj = end.energy_uj - start.energy_uj
        if self._energy_scope == "package":
            delta_busy_us = end.package_busy_us - start.package_busy_us
        else:
            delta_busy_us = end.busy_us - start.busy_us
        delta_wall_us = max(0, end.time_us - start.time_us)

        with self._rapl_mutex:
            rate_uj_per_busy_us = self._rate_window.rate_uj_per_busy_us
            idle_rate_uj_per_us = self._idle_window.rate_uj_per_us

        dynamic_energy_uj = self.dynamic_energy_uj(
            delta_energy_uj, delta_wall_us, idle_rate_uj_per_us
        )
        self._last_dynamic_energy_uj = dynamic_energy_uj

        return self.attribute_energy(
            dynamic_energy_uj,
            delta_busy_us,
            thread_cpu_delta_us,
            rate_uj_per_busy_us,
        )
