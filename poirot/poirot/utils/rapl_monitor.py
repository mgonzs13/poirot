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
import threading
import time
from dataclasses import dataclass

from poirot.utils.sysfs_reader import SysfsReader

RAPL_PATH = "/sys/class/powercap/intel-rapl"
RATE_WINDOW_US = 250_000
MIN_INTERVAL_US = 20_000.0
DOMAIN_PREFERENCE = ("core", "package")
IDLE_MIN_FRACTION = 0.10

QUALITY_OK = 0
QUALITY_SHORT_INTERVAL = 1
QUALITY_NESTED = 2
QUALITY_FREQ_CHANGED = 4
QUALITY_DOMAIN_FALLBACK = 8
QUALITY_MULTI_PROCESS = 16


@dataclass
class EnergySnapshot:
    """Point-in-time CPU energy and system busy-time reading."""

    energy_uj: float = 0.0
    package_energy_uj: float = 0.0
    busy_us: float = 0.0
    time_us: int = 0
    valid: bool = False
    domain: str = ""


class DomainCounter:
    """Wrap-aware accumulator for one RAPL powercap domain."""

    def __init__(self, fd: int, max_uj: float) -> None:
        self.fd = fd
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
        if current <= 0.0:
            return -1.0

        if self.last_uj > 0.0:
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
        self.min_idle_fraction = IDLE_MIN_FRACTION

    def update(
        self,
        now_us: int,
        energy_uj: float,
        busy_us: float,
        window_us: int,
        cpu_count: int,
    ) -> None:
        """Refresh the idle rate when a mostly idle window has elapsed."""
        if not self.initialized:
            self.initialized = True
            self.start_time_us = now_us
            self.start_energy_uj = energy_uj
            self.start_busy_us = busy_us
            return

        if now_us - self.start_time_us < window_us:
            return

        wall_us = now_us - self.start_time_us
        delta_energy_uj = energy_uj - self.start_energy_uj
        delta_busy_us = busy_us - self.start_busy_us
        idle_capacity_us = wall_us * max(1, cpu_count)
        if (
            delta_energy_uj > 0.0
            and delta_busy_us <= self.min_idle_fraction * idle_capacity_us
        ):
            self.rate_uj_per_us = delta_energy_uj / wall_us

        self.start_time_us = now_us
        self.start_energy_uj = energy_uj
        self.start_busy_us = busy_us


class RateWindow:
    """Lazy windowed estimator of energy per system busy microsecond."""

    def __init__(self) -> None:
        self.rate_uj_per_busy_us = 0.0
        self.start_energy_uj = 0.0
        self.start_busy_us = 0.0
        self.start_time_us = 0

    def update(
        self,
        now_us: int,
        energy_uj: float,
        busy_us: float,
        window_us: int,
        idle_rate_uj_per_us: float = 0.0,
    ) -> None:
        """Refresh the rate when the window has been open for window_us."""
        if self.start_time_us == 0:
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
    ) -> None:
        """
        Constructor.

        Args:
            rapl_root: Directory containing the powercap domain entries.
            idle_min_fraction: Busy fraction below which a window is idle.
        """
        # Mutex for thread-safe RAPL readings
        self._rapl_mutex = threading.Lock()
        # Root of the powercap hierarchy (injectable for tests).
        self._rapl_root: str = rapl_root
        # Domain name -> sysfs path.
        self._domain_paths: dict[str, str] = {}
        # Domain name -> wrap-aware counter.
        self._counters: dict[str, DomainCounter] = {}
        # Selected domain name (core preferred, package fallback).
        self._selected_domain: str = ""
        # Lazy fallback rate window.
        self._rate_window = RateWindow()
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
            for counter in self._counters.values():
                counter.close()
            if self._stat_fd >= 0:
                os.close(self._stat_fd)
        except (OSError, AttributeError):
            pass

    @staticmethod
    def _open_stat_file() -> int:
        """Open /proc/stat, returning -1 on failure."""
        try:
            return os.open("/proc/stat", os.O_RDONLY)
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
    def parse_proc_stat_busy_us(line: str, clk_tck: float) -> float:
        """Parse the aggregate `cpu` line of /proc/stat into busy time."""
        parts = line.split()
        if not parts or parts[0] != "cpu" or len(parts) < 9:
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
    def select_domain(domains: dict[str, str]) -> str:
        """Return the preferred RAPL domain present in ``domains``."""
        for name in DOMAIN_PREFERENCE:
            if name in domains:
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
        return flags

    @staticmethod
    def cpu_cycles(cpu_time_us: float, freq_mhz: float) -> float:
        """Return approximate cycles from CPU microseconds and MHz."""
        if cpu_time_us <= 0.0 or freq_mhz <= 0.0:
            return 0.0
        return cpu_time_us * freq_mhz

    def _discover_domains(self) -> dict[str, str]:
        """Discover package, core, and uncore domains and open their counters."""
        domains: dict[str, str] = {}
        try:
            if not os.path.isdir(self._rapl_root):
                return domains
            entries = sorted(os.listdir(self._rapl_root))
        except OSError:
            return domains

        for entry in entries:
            domain_path = os.path.join(self._rapl_root, entry)
            name_path = os.path.join(domain_path, "name")
            energy_path = os.path.join(domain_path, "energy_uj")
            if not os.path.exists(name_path) or not os.path.exists(energy_path):
                continue

            domain_name = SysfsReader.read_string(name_path).strip().lower()
            if "package" in domain_name:
                key = "package"
            elif domain_name == "core":
                key = "core"
            elif domain_name == "uncore":
                key = "uncore"
            else:
                continue

            if key in domains:
                continue

            max_range_path = os.path.join(domain_path, "max_energy_range_uj")
            max_uj = (
                SysfsReader.read_double(max_range_path)
                if os.path.exists(max_range_path)
                else 0.0
            )
            try:
                fd = os.open(energy_path, os.O_RDONLY)
            except OSError:
                continue

            domains[key] = domain_path
            self._counters[key] = DomainCounter(fd=fd, max_uj=max_uj)

        return domains

    def _read_domain_uj_locked(self, domain: str) -> float:
        """Read an accumulated domain counter; caller holds _rapl_mutex."""
        counter = self._counters.get(domain)
        if counter is None:
            return -1.0
        return counter.read(counter.fd)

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

    def _read_system_busy_us_locked(self) -> float:
        """Read system busy time from /proc/stat; caller holds _rapl_mutex."""
        if self._stat_fd < 0:
            self._stat_fd = self._open_stat_file()
        if self._stat_fd < 0:
            return 0.0

        try:
            data = os.pread(self._stat_fd, 4096, 0)
            line = data.decode("ascii", "ignore").splitlines()[0]
            clk_tck = float(os.sysconf("SC_CLK_TCK"))
        except (OSError, ValueError, IndexError):
            return 0.0

        return self.parse_proc_stat_busy_us(line, clk_tck)

    def read_snapshot(self) -> EnergySnapshot:
        """
        Read a combined CPU energy and system busy-time snapshot.

        Returns:
            Snapshot; `valid` is False when RAPL is unreadable.
        """
        with self._rapl_mutex:
            energy_uj = self._read_domain_uj_locked(self._selected_domain)
            package_uj = self._read_domain_uj_locked("package")
            if package_uj < 0.0:
                package_uj = energy_uj
            now_us = time.monotonic_ns() // 1_000

            snapshot = EnergySnapshot(
                energy_uj=max(0.0, energy_uj),
                package_energy_uj=max(0.0, package_uj),
                busy_us=self._read_system_busy_us_locked(),
                time_us=now_us,
                valid=energy_uj >= 0.0,
                domain=self._selected_domain,
            )

            if snapshot.valid:
                self._idle_window.update(
                    now_us,
                    snapshot.energy_uj,
                    snapshot.busy_us,
                    RATE_WINDOW_US,
                    self._cpu_count,
                )
                self._rate_window.update(
                    now_us,
                    snapshot.energy_uj,
                    snapshot.busy_us,
                    RATE_WINDOW_US,
                    self._idle_window.rate_uj_per_us,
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

        delta_energy_uj = end.energy_uj - start.energy_uj
        delta_busy_us = end.busy_us - start.busy_us
        delta_wall_us = max(0, end.time_us - start.time_us)

        with self._rapl_mutex:
            rate_uj_per_busy_us = self._rate_window.rate_uj_per_busy_us
            idle_rate_uj_per_us = self._idle_window.rate_uj_per_us

        dynamic_energy_uj = self.dynamic_energy_uj(
            delta_energy_uj, delta_wall_us, idle_rate_uj_per_us
        )

        return self.attribute_energy(
            dynamic_energy_uj,
            delta_busy_us,
            thread_cpu_delta_us,
            rate_uj_per_busy_us,
        )
