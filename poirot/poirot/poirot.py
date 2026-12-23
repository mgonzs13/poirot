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
import queue
import resource
import sys
import time
import functools
import threading
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, TypeVar

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import ament_index_python

from poirot_msgs.msg import (
    FunctionCall,
    FunctionStats,
    GpuInfo,
    ProcessInfo,
    ProfilingData,
    SystemInfo,
)

from poirot.utils.co2_manager import Co2Manager
from poirot.utils.rapl_monitor import RaplMonitor, EnergySnapshot
from poirot.utils.gpu_monitor import GpuMonitor, GpuTdpType
from poirot.utils.string_utils import StringUtils
from poirot.utils.system_info_reader import SystemInfoReader
from poirot.utils.thread_metrics import CpuContext, ThreadMetrics

# Type variable for generic function decoration
F = TypeVar("F", bound=Callable[..., Any])


def rusage_cpu_delta_us(before: Any, after: Any) -> float:
    """
    CPU delta (user + system) between two RUSAGE_CHILDREN snapshots.

    Args:
        before: Snapshot taken at profiling start.
        after: Snapshot taken at profiling stop.

    Returns:
        Delta in microseconds, clamped at zero.
    """
    if before is None or after is None:
        return 0.0

    delta_s = (after.ru_utime - before.ru_utime) + (after.ru_stime - before.ru_stime)
    return max(0.0, delta_s * 1_000_000.0)


def reconcile_nested_energy(parent_energy_uj: float, child_energy_uj: float) -> float:
    """
    Reconcile a nested call's inclusive energy with its direct children.

    A container cannot consume less energy than the calls nested inside it.

    Args:
        parent_energy_uj: Inclusive energy attributed to the parent.
        child_energy_uj: Sum of the direct children's inclusive energy.

    Returns:
        The parent energy, raised to the child sum when needed.
    """
    return max(parent_energy_uj, child_energy_uj)


@dataclass
class ThreadProfilingContext:
    """Context structure to hold per-thread profiling data."""

    function_name: str = ""
    file: str = ""
    line: int = 0
    start_time: float = 0.0
    start_cpu_time_us: int = 0
    start_process_cpu_time_us: int = 0
    start_gpu_utilization_us: float = 0.0
    start_mem_kb: int = 0
    start_gpu_mem_kb: int = 0
    start_io_read_bytes: int = 0
    start_io_write_bytes: int = 0
    start_context_switches: int = 0
    start_cpu_snapshot: EnergySnapshot = field(default_factory=EnergySnapshot)
    start_cpu_context: CpuContext = field(default_factory=CpuContext)
    start_gpu_energy_uj: float = 0.0
    include_children: bool = False
    start_children_usage: Any = None
    direct_child_cpu_energy_uj: float = 0.0
    thread_id: int = 0


class Poirot:
    """
    Main class for the Poirot profiler.

    Provides methods to start and stop profiling, retrieve statistics,
    and manage system and process information.
    """

    _instance: Optional["Poirot"] = None
    _instance_pid: Optional[int] = None
    _instance_lock = threading.Lock()

    def __init__(self) -> None:
        """Initialize the Poirot profiler."""
        # System and process info
        self._system_info = SystemInfo()
        self._process_info = ProcessInfo()

        # Verbosity flag
        self._verbose = False

        # Statistics storage
        self._statistics: Dict[str, FunctionStats] = {}
        self._statistics_lock = threading.RLock()
        self._max_functions = max(
            1, int(os.environ.get("POIROT_MAX_FUNCTIONS", "1000"))
        )

        # Process metadata is refreshed every 100 calls, not on every call.
        self._process_data_counter = 0

        # Thread contexts
        self._thread_contexts: Dict[int, List[ThreadProfilingContext]] = {}
        self._open_windows: set[int] = set()
        self._contexts_lock = threading.Lock()

        # Utility instances
        package_path = ament_index_python.get_package_share_directory("poirot")
        iso_country_codes_file_path = os.path.join(package_path, "iso_country_codes.csv")
        self._co2_manager = Co2Manager(iso_country_codes_file_path)
        self._rapl_monitor = RaplMonitor()
        self._gpu_monitor = GpuMonitor()
        self._thread_metrics = ThreadMetrics()
        self._timing_only = os.environ.get("POIROT_TIMING_ONLY", "0") not in (
            "0",
            "",
        )
        self._gpu_sampler_stop = threading.Event()
        self._gpu_sampler_thread = None
        self._gpu_sample_lock = threading.Lock()
        self._gpu_sample = (0.0, 0.0, 0)
        self._publish_queue = None
        self._publish_thread = None
        self._dropped_messages = 0
        if os.environ.get("POIROT_PUBLISH_ASYNC", "0") not in ("0", ""):
            depth = max(1, int(os.environ.get("POIROT_PUBLISH_QUEUE", "1000")))
            self._publish_queue = queue.Queue(maxsize=depth)
            self._publish_thread = threading.Thread(
                target=self._publish_loop, daemon=True
            )
            self._publish_thread.start()
        sampler_hz = int(os.environ.get("POIROT_GPU_SAMPLER_HZ", "0") or "0")
        if sampler_hz > 0 and self._gpu_monitor.is_available():
            period = max(0.01, 1.0 / sampler_hz)
            self._gpu_sampler_thread = threading.Thread(
                target=self._gpu_sampler_loop,
                args=(period,),
                daemon=True,
            )
            self._gpu_sampler_thread.start()

        # ROS 2 integration
        self._node: Optional[Node] = None
        self._publisher = None

        # Initialize ROS 2 node and publisher
        node_name = f"poirot_{StringUtils.generate_uuid()}_node"
        self._node = Node(node_name, use_global_arguments=False)

        qos_depth = int(os.environ.get("POIROT_QOS_DEPTH", "100"))
        qos_reliable = os.environ.get("POIROT_QOS_RELIABLE", "1") not in ("0", "")
        qos = QoSProfile(
            depth=max(1, qos_depth),
            reliability=(
                ReliabilityPolicy.RELIABLE
                if qos_reliable
                else ReliabilityPolicy.BEST_EFFORT
            ),
        )
        self._publisher = self._node.create_publisher(ProfilingData, "poirot/data", qos)

        # Auto-configuration
        self._auto_configure()
        self._read_process_data()

    def _gpu_sampler_loop(self, period_s: float) -> None:
        """Advance the GPU energy accumulator off the callback path."""
        while not self._gpu_sampler_stop.is_set():
            try:
                energy = self._gpu_monitor.read_process_energy_uj()
                metrics = self._gpu_monitor.read_process_metrics()
                utilization = self._gpu_monitor.read_process_utilization_us()
                with self._gpu_sample_lock:
                    self._gpu_sample = (
                        energy,
                        utilization,
                        metrics.mem_used_kb,
                    )
            except Exception:
                pass
            self._gpu_sampler_stop.wait(period_s)

    def _publish_loop(self) -> None:
        """Publish queued profiling messages off the callback path."""
        while True:
            msg = self._publish_queue.get()
            if msg is None:
                return
            self._publisher.publish(msg)

    def _gpu_metrics(self) -> tuple[float, float, int]:
        """Return GPU energy, utilization time, and memory use."""
        if self._gpu_sampler_thread is not None:
            with self._gpu_sample_lock:
                return self._gpu_sample
        metrics = self._gpu_monitor.read_process_metrics()
        return (
            self._gpu_monitor.read_process_energy_uj(),
            self._gpu_monitor.read_process_utilization_us(),
            metrics.mem_used_kb,
        )

    @property
    def dropped_messages(self) -> int:
        """Return the number of profiling messages dropped by the async queue."""
        return self._dropped_messages

    def _stop_workers(self) -> None:
        """Stop the background sampler and publisher."""
        if self._publish_queue is not None:
            self._publish_queue.put(None)
            if self._publish_thread is not None:
                self._publish_thread.join(timeout=1.0)
                self._publish_thread = None
        self._gpu_sampler_stop.set()
        if self._gpu_sampler_thread is not None:
            self._gpu_sampler_thread.join(timeout=1.0)
            self._gpu_sampler_thread = None

    def shutdown(self) -> None:
        """Stop background workers and drop the singleton."""
        self._stop_workers()
        Poirot.reset_instance()

    def _auto_configure(self) -> None:
        """Auto-configure the profiler."""

        # Detect system information
        self._detect_system_info()

    def _detect_system_info(self) -> None:
        """Detect system information."""
        system_reader = SystemInfoReader()

        # CPU info
        cpu_info = system_reader.read_cpu_info()
        self._system_info.cpu_info.model = cpu_info.model
        self._system_info.cpu_info.cores = cpu_info.cores

        # Memory info
        mem_info = system_reader.read_memory_info()
        self._system_info.cpu_info.mem_total_kb = mem_info.total_kb

        # OS info
        os_info = system_reader.read_os_info()
        self._system_info.os_name = os_info.name
        self._system_info.os_version = os_info.version
        self._system_info.hostname = os_info.hostname

        # GPU detection
        if self._gpu_monitor.is_available():
            gpu_info = self._gpu_monitor.get_gpu_info()
            self._system_info.gpu_info.model = gpu_info.model
            self._system_info.gpu_info.vendor = gpu_info.vendor
            self._system_info.gpu_info.index = gpu_info.index
            self._system_info.gpu_info.mem_total_kb = gpu_info.mem_total_kb
            self._system_info.gpu_info.tdp_watts = gpu_info.tdp_watts

            gpu_tdp_type_map = {
                GpuTdpType.NO_TDP_TYPE: GpuInfo.NO_TDP_TYPE,
                GpuTdpType.NVIDIA_TDP_TYPE: GpuInfo.NVIDIA_TDP_TYPE,
                GpuTdpType.AMD_TDP_TYPE: GpuInfo.AMD_TDP_TYPE,
            }
            self._system_info.gpu_info.tdp_watts_type = gpu_tdp_type_map.get(
                gpu_info.tdp_type, GpuInfo.NO_TDP_TYPE
            )

            self._system_info.gpu_info.available = True
            self._system_info.gpu_info.power_monitoring = gpu_info.power_monitoring
        else:
            self._system_info.gpu_info.available = False
            self._system_info.gpu_info.power_monitoring = False

        # CO2 factor
        co2_info = self._co2_manager.get_co2_info()
        self._system_info.co2_info.country_code = co2_info.country_code
        self._system_info.co2_info.date = co2_info.date
        self._system_info.co2_info.co2_factor_loaded = co2_info.co2_factor_loaded
        self._system_info.co2_info.co2_factor_kg_per_kwh = co2_info.co2_factor_kg_per_kwh

    def _read_process_data(self) -> None:
        """Read process-level data."""
        self._process_info.pid = self._thread_metrics.get_pid()
        self._process_info.threads = self._thread_metrics.read_num_threads()

    def start_profiling(
        self,
        function_name: str,
        file: str,
        line: int,
        include_children: bool = False,
    ) -> None:
        """
        Start profiling a function.

        Args:
            function_name: Name of the function being profiled.
            file: Source file where the function is defined.
            line: Line number in the source file.
            include_children: When True, the CPU time and attributed energy of
                any child process reaped during the call are folded into the
                call's values. Uses resource.getrusage(RUSAGE_CHILDREN), which
                is process-wide: overlapping profiled windows may
                mis-attribute child usage.
        """
        if self._process_data_counter % 100 == 0:
            self._read_process_data()
        self._process_data_counter += 1

        # Build context for this call. The expensive start-side snapshots are
        # taken before the measured window opens, so the profiler's own
        # start-up cost is not charged to the profiled call.
        ctx = ThreadProfilingContext()
        ctx.thread_id = threading.get_ident()
        ctx.function_name = function_name
        ctx.file = file
        ctx.line = line
        ctx.include_children = include_children
        if include_children:
            try:
                ctx.start_children_usage = resource.getrusage(resource.RUSAGE_CHILDREN)
            except OSError:
                # On failure, disable child accounting instead of
                # mis-attributing.
                ctx.include_children = False

        if not self._timing_only and self._gpu_monitor.is_available():
            (
                ctx.start_gpu_energy_uj,
                ctx.start_gpu_utilization_us,
                ctx.start_gpu_mem_kb,
            ) = self._gpu_metrics()
        else:
            ctx.start_gpu_utilization_us = 0.0
            ctx.start_gpu_mem_kb = 0
            ctx.start_gpu_energy_uj = 0.0

        if not self._timing_only:
            ctx.start_mem_kb = self._thread_metrics.read_memory_kb()
            io_bytes = self._thread_metrics.read_io_bytes()
            ctx.start_io_read_bytes = io_bytes.read_bytes
            ctx.start_io_write_bytes = io_bytes.write_bytes
            ctx.start_context_switches = self._thread_metrics.read_context_switches()
            ctx.start_cpu_snapshot = self._rapl_monitor.read_snapshot()
            ctx.start_cpu_context = self._thread_metrics.read_cpu_context()
        ctx.start_cpu_time_us = self._thread_metrics.read_cpu_time_us()
        ctx.start_process_cpu_time_us = self._thread_metrics.read_process_cpu_time_us()
        ctx.start_time = time.perf_counter()

        # Push context onto this thread's stack
        thread_id = threading.get_ident()
        with self._contexts_lock:
            if thread_id not in self._thread_contexts:
                self._thread_contexts[thread_id] = []
            self._thread_contexts[thread_id].append(ctx)
            self._open_windows.add(thread_id)

    def stop_profiling(self) -> None:
        """Stop profiling the current function."""
        # Capture all end-of-function metrics first, before any admin overhead.
        end_time = time.perf_counter()
        end_cpu_time_us = self._thread_metrics.read_cpu_time_us()
        end_process_cpu_time_us = self._thread_metrics.read_process_cpu_time_us()
        end_mem_kb = 0
        end_io_read_bytes = 0
        end_io_write_bytes = 0
        end_context_switches = 0
        end_cpu_context = CpuContext()
        end_cpu_snapshot = EnergySnapshot()

        if not self._timing_only:
            end_mem_kb = self._thread_metrics.read_memory_kb()
            end_io_bytes = self._thread_metrics.read_io_bytes()
            end_io_read_bytes = end_io_bytes.read_bytes
            end_io_write_bytes = end_io_bytes.write_bytes
            end_context_switches = self._thread_metrics.read_context_switches()
            end_cpu_context = self._thread_metrics.read_cpu_context()
            end_cpu_snapshot = self._rapl_monitor.read_snapshot()

        # Child usage must be read at the call boundary, together with the
        # other end metrics. Peek at the top context's flag without popping it.
        thread_id = threading.get_ident()
        with self._contexts_lock:
            stack = self._thread_contexts.get(thread_id, [])
            include_children = bool(stack) and stack[-1].include_children

        end_children_usage = None
        if include_children:
            try:
                end_children_usage = resource.getrusage(resource.RUSAGE_CHILDREN)
            except OSError:
                end_children_usage = None

        # GPU metrics
        end_gpu_utilization_us = 0.0
        end_gpu_mem_kb = 0
        end_gpu_energy_uj = 0.0
        if not self._timing_only and self._gpu_monitor.is_available():
            (
                end_gpu_energy_uj,
                end_gpu_utilization_us,
                end_gpu_mem_kb,
            ) = self._gpu_metrics()

        # Pop context from this thread's stack and compute its attributed CPU
        # energy. The context lock is released before attribution, which
        # briefly takes the RAPL lock (other threads can hold it during
        # snapshot I/O).
        thread_id = threading.get_ident()
        with self._contexts_lock:
            stack = self._thread_contexts.get(thread_id, [])
            if not stack:
                return
            has_parent = len(stack) > 1
            overlap = any(tid != thread_id for tid in self._open_windows)
            ctx = stack.pop()
            if not stack:
                del self._thread_contexts[thread_id]
                self._open_windows.discard(thread_id)
            thread_cpu_delta_us = float(end_cpu_time_us - ctx.start_cpu_time_us)

        child_cpu_delta_us = (
            rusage_cpu_delta_us(ctx.start_children_usage, end_children_usage)
            if ctx.include_children
            else 0.0
        )
        combined_cpu_delta_us = thread_cpu_delta_us + child_cpu_delta_us

        cpu_energy_uj = self._rapl_monitor.calculate_call_energy_uj(
            ctx.start_cpu_snapshot, end_cpu_snapshot, combined_cpu_delta_us
        )
        combined_dynamic_energy_uj = self._rapl_monitor.last_dynamic_energy_uj

        child_energy_uj = 0.0
        if ctx.include_children:
            child_energy_uj = self._rapl_monitor.calculate_call_energy_uj(
                ctx.start_cpu_snapshot, end_cpu_snapshot, child_cpu_delta_us
            )

        # Calculate deltas
        wall_time_delta_us = (end_time - ctx.start_time) * 1_000_000.0
        process_cpu_delta_us = float(
            end_process_cpu_time_us - ctx.start_process_cpu_time_us
        )
        system_cpu_delta_us = wall_time_delta_us * float(self._system_info.cpu_info.cores)

        cpu_total_energy_delta_uj = self._rapl_monitor.package_energy_delta_uj(
            ctx.start_cpu_snapshot, end_cpu_snapshot
        )
        cpu_selected_energy_delta_uj = (
            end_cpu_snapshot.energy_uj - ctx.start_cpu_snapshot.energy_uj
            if ctx.start_cpu_snapshot.valid and end_cpu_snapshot.valid
            else 0.0
        )
        gpu_energy_delta_uj = end_gpu_energy_uj - ctx.start_gpu_energy_uj
        gpu_window_us = (
            int(self._gpu_monitor.last_interval_us)
            if self._gpu_monitor.is_available()
            else 0
        )

        # CPU energy was attributed after the context pop, using the combined
        # thread + child CPU basis when include_children is enabled.
        child_cpu_energy_uj = ctx.direct_child_cpu_energy_uj
        thread_cpu_energy_uj = reconcile_nested_energy(
            cpu_energy_uj, child_cpu_energy_uj
        )
        cpu_energy_exclusive_uj = thread_cpu_energy_uj - child_cpu_energy_uj

        if has_parent:
            with self._contexts_lock:
                parent_stack = self._thread_contexts.get(thread_id, [])
                if parent_stack:
                    parent_stack[-1].direct_child_cpu_energy_uj += (
                        thread_cpu_energy_uj
                    )

        # Total energy
        total_energy_uj = thread_cpu_energy_uj + gpu_energy_delta_uj

        # Prepare FunctionCall message
        call = FunctionCall()
        if self._node is not None:
            call.timestamp = self._node.get_clock().now().to_msg()

        call.data.wall_time_us = int(wall_time_delta_us)
        call.data.cpu_time_us = int(combined_cpu_delta_us)
        call.data.process_cpu_time_us = int(process_cpu_delta_us)
        call.data.system_cpu_time_us = int(system_cpu_delta_us)
        call.data.mem_kb = end_mem_kb - ctx.start_mem_kb
        call.data.io_read_bytes = end_io_read_bytes - ctx.start_io_read_bytes
        call.data.io_write_bytes = end_io_write_bytes - ctx.start_io_write_bytes
        call.data.ctx_switches = end_context_switches - ctx.start_context_switches
        call.data.cpu_energy_uj = thread_cpu_energy_uj
        call.data.child_cpu_time_us = int(child_cpu_delta_us)
        call.data.child_energy_uj = child_energy_uj
        call.data.cpu_total_energy_uj = cpu_total_energy_delta_uj
        call.data.cpu_selected_energy_uj = cpu_selected_energy_delta_uj

        cpu_freq_mhz = self._rapl_monitor.mean_freq_mhz(
            ctx.start_cpu_context.freq_mhz, end_cpu_context.freq_mhz
        )
        cpu_id = (
            end_cpu_context.cpu_id
            if end_cpu_context.cpu_id >= 0
            else ctx.start_cpu_context.cpu_id
        )
        delta_busy_us = (
            end_cpu_snapshot.busy_us - ctx.start_cpu_snapshot.busy_us
            if ctx.start_cpu_snapshot.valid and end_cpu_snapshot.valid
            else 0.0
        )
        cpu_energy_domain = self._rapl_monitor.snapshot_domain(
            ctx.start_cpu_snapshot, end_cpu_snapshot
        )
        call.data.cpu_id = cpu_id
        call.data.cpu_freq_mhz = cpu_freq_mhz
        call.data.cpu_cycles = self._rapl_monitor.cpu_cycles(
            combined_cpu_delta_us, cpu_freq_mhz
        )
        call.data.cpu_energy_exclusive_uj = cpu_energy_exclusive_uj
        call.data.energy_quality_flags = self._rapl_monitor.quality_flags(
            combined_cpu_delta_us,
            delta_busy_us,
            has_parent,
            ctx.start_cpu_context.cpu_id,
            end_cpu_context.cpu_id,
            cpu_energy_domain,
            end_cpu_snapshot.package_count,
            self._rapl_monitor.idle_rate_uj_per_us > 0.0,
            overlap,
            process_cpu_delta_us,
        )
        call.data.cpu_energy_domain = cpu_energy_domain

        # GPU data
        call.data.gpu_utilization_percent = (
            max(
                0.0,
                min(
                    100.0,
                    (end_gpu_utilization_us - ctx.start_gpu_utilization_us)
                    / wall_time_delta_us
                    * 100.0,
                ),
            )
            if wall_time_delta_us > 0.0
            else 0.0
        )
        call.data.gpu_mem_kb = end_gpu_mem_kb - ctx.start_gpu_mem_kb
        call.data.gpu_energy_uj = gpu_energy_delta_uj
        call.data.gpu_window_us = gpu_window_us
        high_flags = self._rapl_monitor.gpu_window_flags(
            wall_time_delta_us, gpu_window_us
        )
        if not end_cpu_snapshot.package_valid:
            high_flags |= 2
        if not (
            ctx.start_cpu_snapshot.socket_valid
            and end_cpu_snapshot.socket_valid
            and ctx.start_cpu_snapshot.socket_id == end_cpu_snapshot.socket_id
        ):
            high_flags |= 4
        if end_cpu_snapshot.core_type == 1:
            high_flags |= 8
        if end_cpu_snapshot.smt_enabled:
            high_flags |= 16
        if not self._rapl_monitor.energy_resolution_ok(
            combined_dynamic_energy_uj
        ):
            high_flags |= 32
        if self._rapl_monitor.energy_scope == "package":
            high_flags |= 64
        call.data.energy_quality_flags_high = high_flags

        call.data.total_energy_uj = total_energy_uj

        # Calculate CO2
        UJ_TO_KWH = 1.0 / 1e6 / 3600.0 / 1000.0
        KG_TO_UG = 1e9
        energy_kwh = call.data.total_energy_uj * UJ_TO_KWH
        call.data.co2_ug = (
            energy_kwh * self._system_info.co2_info.co2_factor_kg_per_kwh * KG_TO_UG
        )

        with self._statistics_lock:
            if (
                ctx.function_name not in self._statistics
                and len(self._statistics) >= self._max_functions
            ):
                self._statistics.pop(next(iter(self._statistics)))
            if ctx.function_name not in self._statistics:
                self._statistics[ctx.function_name] = FunctionStats()
            stats = self._statistics[ctx.function_name]
            stats.name = ctx.function_name
            stats.file = ctx.file
            stats.line = ctx.line
            stats.call_count += 1
            stats.call = call

        if self._verbose:
            print(
                f"[PROFILE] {ctx.function_name} | "
                f"Wall: {call.data.wall_time_us}us | "
                f"CPU: {call.data.cpu_time_us}us | "
                f"Child CPU: {call.data.child_cpu_time_us}us | "
                f"Mem: {call.data.mem_kb}KB | "
                f"IO R/W: {call.data.io_read_bytes}/{call.data.io_write_bytes}B | "
                f"CtxSw: {call.data.ctx_switches} | "
                f"CPU Energy: {call.data.cpu_energy_uj:.4f}uJ | "
                f"Child Energy: {call.data.child_energy_uj:.4f}uJ | "
                f"GPU Energy: {call.data.gpu_energy_uj:.4f}uJ | "
                f"Total Energy: {call.data.total_energy_uj:.4f}uJ | "
                f"CO2: {call.data.co2_ug:.4f}ug",
                file=sys.stderr,
            )

        self._publish_stats(stats)

    def _publish_stats(self, stats: FunctionStats) -> None:
        """Publish profiling statistics."""
        if self._publisher is None:
            return

        msg = ProfilingData()
        msg.schema_version = ProfilingData.SCHEMA_VERSION
        msg.system_info = self._system_info
        msg.process_info = self._process_info
        msg.function = stats
        msg.timestamp = msg.function.call.timestamp
        msg.dropped_messages = self._dropped_messages

        if self._publish_queue is not None:
            try:
                self._publish_queue.put_nowait(msg)
            except queue.Full:
                self._dropped_messages += 1
        else:
            self._publisher.publish(msg)

    @classmethod
    def reset_instance(cls) -> None:
        """Drop the singleton so the next get_instance() creates a fresh one."""
        with cls._instance_lock:
            instance = cls._instance
            cls._instance = None
            cls._instance_pid = None
        if instance is not None:
            instance._stop_workers()

    @classmethod
    def get_instance(cls) -> "Poirot":
        """
        Get the singleton instance of the Poirot profiler.

        Returns:
            Reference to the singleton Poirot instance.
        """
        with cls._instance_lock:
            pid = os.getpid()
            if cls._instance is None or cls._instance_pid != pid:
                cls._instance = Poirot()
                cls._instance_pid = pid
            return cls._instance

    @classmethod
    def set_verbose(cls, verbose: bool) -> None:
        """
        Set verbosity level for logging.

        Args:
            verbose: True to enable verbose logging, False to disable.
        """
        cls.get_instance()._verbose = verbose

    @classmethod
    def print_system_info(cls) -> None:
        """Print system information to stderr."""
        instance = cls.get_instance()
        info = instance._system_info

        print("\n" + "=" * 64, file=sys.stderr)
        print("              SYSTEM INFORMATION", file=sys.stderr)
        print("=" * 64, file=sys.stderr)
        print(f"OS:       {info.os_name}", file=sys.stderr)
        print(f"OS Version: {info.os_version}", file=sys.stderr)
        print(f"Hostname: {info.hostname}", file=sys.stderr)
        print(f"CPU:      {info.cpu_info.model}", file=sys.stderr)
        print(f"Cores:    {info.cpu_info.cores}", file=sys.stderr)
        print(f"Memory:   {info.cpu_info.mem_total_kb // 1024} MB", file=sys.stderr)
        print("-" * 64, file=sys.stderr)
        print(
            f"GPU:      {info.gpu_info.model if info.gpu_info.available else 'Not available'}",
            file=sys.stderr,
        )

        if info.gpu_info.available:
            print(f"GPU Vendor: {info.gpu_info.vendor}", file=sys.stderr)
            print(f"GPU Memory: {info.gpu_info.mem_total_kb // 1024} MB", file=sys.stderr)
            print(f"GPU TDP:  {info.gpu_info.tdp_watts:.4f} W", file=sys.stderr)
            print(
                f"GPU Power Mon: {'Yes' if info.gpu_info.power_monitoring else 'No'}",
                file=sys.stderr,
            )

        print("-" * 64, file=sys.stderr)
        print(f"Country:  {info.co2_info.country_code}", file=sys.stderr)
        print(
            f"CO2 Loaded: {'Yes' if info.co2_info.co2_factor_loaded else 'No'}",
            file=sys.stderr,
        )
        print(f"CO2: {info.co2_info.co2_factor_kg_per_kwh:.4f} kg/kWh", file=sys.stderr)
        print("=" * 64, file=sys.stderr)


def profile_function(func: F) -> F:
    """
    Decorator to automatically profile a function's execution.

    This decorator starts profiling upon function entry and stops profiling
    upon function exit, ensuring that profiling is correctly managed even
    in the presence of exceptions or early returns.

    Args:
        func: The function to profile.

    Returns:
        The wrapped function.

    Example:
        @profile_function
        def my_function():
            # Function code here
            pass
    """

    @functools.wraps(func)
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        profiler = Poirot.get_instance()

        # Get the fully qualified function name
        qualname = func.__qualname__ if hasattr(func, "__qualname__") else func.__name__

        # Add file and line information
        file = os.path.abspath(func.__code__.co_filename)
        line = func.__code__.co_firstlineno

        profiler.start_profiling(qualname, file, line)
        try:
            return func(*args, **kwargs)
        finally:
            profiler.stop_profiling()

    return wrapper  # type: ignore


def profile_function_with_children(func: F) -> F:
    """
    Decorator to profile a function including its reaped child processes.

    Like profile_function, but when the function blocks on a child process
    (subprocess, popen, system), the child's CPU time and an attributed share
    of CPU energy are folded into the call's metrics. Uses
    resource.getrusage(RUSAGE_CHILDREN), which is process-wide: overlapping
    profiled windows may mis-attribute child usage.

    Args:
        func: The function to profile.

    Returns:
        The wrapped function.
    """

    @functools.wraps(func)
    def wrapper(*args: Any, **kwargs: Any) -> Any:
        profiler = Poirot.get_instance()

        qualname = func.__qualname__ if hasattr(func, "__qualname__") else func.__name__

        file = os.path.abspath(func.__code__.co_filename)
        line = func.__code__.co_firstlineno

        profiler.start_profiling(qualname, file, line, include_children=True)
        try:
            return func(*args, **kwargs)
        finally:
            profiler.stop_profiling()

    return wrapper  # type: ignore
