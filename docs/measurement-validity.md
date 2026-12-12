# Measurement Validity

POIROT reports per-call wall time, CPU time, memory, I/O, GPU, energy, and CO2. The numbers are only comparable when the measurement context is comparable. This page records what each metric means and when it should not be used.

## CPU time is scheduled time, not wall time

`cpu_time_us` is the thread (plus reaped child) CPU time from the operating system clock. It counts only intervals in which the thread was executing. Time spent descheduled, waiting for a core, or runnable but not running does not count.

CPU seconds are also frequency-dependent: the same instruction stream takes fewer seconds at a higher clock. On a host with a scaling governor, two runs of the same code can show different CPU times because the core was at a different frequency. Use `cpu_freq_mhz` and `cpu_cycles` to see the operating point, and fix the governor/frequency before comparing implementations.

## RAPL domains: core is preferred over package

POIROT reads the Linux `powercap` counters. The selected domain is reported in `cpu_energy_domain`:

- `core` is the sum of the CPU cores. It excludes uncore and most package-level static power, so it is the better numerator for per-callback CPU energy.
- `package` includes the cores, uncore, and package overhead. It is reported in `cpu_total_energy_uj` for aggregate accounting but is a poor per-call numerator when the callback has low duty cycle.

When the `core` domain is absent, POIROT falls back to `package` and sets `QUALITY_DOMAIN_FALLBACK`. Treat that as a warning, not a validation.

On a multi-package host, totals are summed across packages. Attribution uses the package the thread ran on (`cpu_id` → `physical_package_id`). If the start and end sockets differ, or the mapping is unavailable, POIROT falls back to the summed total and sets `QUALITY_SOCKET_FALLBACK`.

## Idle-subtracted dynamic energy

RAPL package/core counters include static and leakage power. POIROT learns an idle energy rate from windows in which the _profiled process_ was genuinely idle. The default threshold is **0.1% of wall time**; `POIROT_IDLE_MIN_FRACTION` overrides it. A 3–5% duty callback must not be classified as idle, or its energy is folded into the baseline and then subtracted. It subtracts the learned baseline before attributing a call:

```text
dynamic_energy = max(0, measured_delta - idle_rate * delta_wall_time)
```

The remaining dynamic energy is allocated by the call's share of system busy time. This is a first-order model. It assumes that a busy CPU-microsecond costs the same on every active core and that the idle rate is stable over the run. It is not a substitute for an external power meter, and it does not make overlapping calls separable.

For short calls, the 250 ms fallback rate is also idle-subtracted. A call below the RAPL counter resolution is still a window-level estimate, not a per-call measurement. Low-duty callbacks are especially sensitive: the fallback rate is a window estimate, not a per-call measurement.

## Caching

The frequency read and the `/proc` descriptors are cached. `POIROT_METRIC_CACHE_US` additionally caches the memory and I/O **values** for the given TTL (microseconds). It is disabled by default, because a cached value turns per-call memory/I/O deltas into window-level values. Enable it only for high-rate workloads where that trade-off is acceptable. The RAPL counters and busy-time snapshots have their own short caches; they are not affected by this option.

## Energy quality flags

`energy_quality_flags` is a bitmask:

| Flag                      | Value | Meaning                                                                                                                |
| ------------------------- | ----: | ---------------------------------------------------------------------------------------------------------------------- |
| `QUALITY_OK`              |     0 | No caveat recorded.                                                                                                    |
| `QUALITY_SHORT_INTERVAL`  |     1 | The call or busy-time interval is below 20 ms; the fallback rate was used or the delta is near the counter resolution. |
| `QUALITY_NESTED`          |     2 | The call is nested inside another profiled call. Use `cpu_energy_exclusive_uj` for leaf-only accounting.               |
| `QUALITY_FREQ_CHANGED`    |     4 | The thread migrated between CPUs or the frequency could not be read; `cpu_freq_mhz` and `cpu_cycles` are approximate.  |
| `QUALITY_DOMAIN_FALLBACK` |     8 | The `core` domain was unavailable and `package` was used.                                                              |
| `QUALITY_MULTI_PROCESS`   |    16 | Reserved for cgroup-aware multi-process accounting.                                                                    |

`cpu_energy_exclusive_uj` excludes direct child calls. For nested regions, aggregate the leaves or use the exclusive value, not the parent total. When the parent's window estimate is below the sum of its direct children, the parent is raised to that sum before the exclusive value is computed, so leaf energies remain additive instead of silently dropping child work.

The high byte (`energy_quality_flags_high`) carries the remaining caveats:

| Flag                         | Value | Meaning                                                                 |
| ---------------------------- | ----: | ----------------------------------------------------------------------- |
| `QUALITY_GPU_WINDOW`         |     1 | The GPU energy read covers a longer window than the call.               |
| `QUALITY_PACKAGE_FALLBACK`   |     2 | The package-domain total was unavailable; the selected domain was used. |
| `QUALITY_SOCKET_FALLBACK`    |     4 | Per-socket attribution was not possible; the summed total was used.     |
| `QUALITY_HYBRID_CORE`        |     8 | The call ran on an E-core.                                              |
| `QUALITY_SMT`                |    16 | The CPU has SMT siblings enabled.                                       |
| `QUALITY_COUNTER_RESOLUTION` |    32 | The dynamic energy delta is below the useful counter resolution.        |
| `QUALITY_PACKAGE_SCOPE`      |    64 | Attribution used the package-wide busy-time denominator.                |

`busy_us` is the busy time of the CPU the thread ran on, and `package_busy_us` is the aggregate busy time across all CPUs. The default `POIROT_ENERGY_SCOPE=package` divides by `package_busy_us`, so shares across processes and threads on different cores sum to at most one. `POIROT_ENERGY_SCOPE=thread` keeps the per-CPU denominator for isolated single-core runs. The package-wide denominator is the correct default for multi-core and multi-process workloads; the per-thread mode over-allocates when several cores are active.

Coverage against the raw core-domain delta therefore falls below one when other processes keep cores busy: the call receives its share of the measured delta, not the whole delta. This is the intended behavior of the fair-share denominator, not a loss of attribution. To validate per-call accuracy, compare against an incremental reference measured under the same background or on an otherwise idle host.

Because the rate is measured from the package counter and the active busy time, the first-order P-core/E-core power difference enters the estimate without a per-core calibration. In `thread` scope the denominator is the CPU the call ran on, so that CPU's power is carried directly by its rate. In the default `package` scope the rate is shared across the package and the hybrid effect is averaged over the active cores. POIROT therefore reports `QUALITY_HYBRID_CORE` and `QUALITY_SMT` as diagnostics rather than applying a separate calibrated weight. A calibrated P/E/SMT weight model remains future work.

On multi-socket hosts, per-socket attribution is the primary path. When the start and end sockets differ or the CPU-to-package mapping is unavailable, POIROT falls back to the summed total and sets `QUALITY_SOCKET_FALLBACK`; that fallback uses global busy time and is explicitly a coarser result.

## When per-call energy is not valid

- **External CPU load.** Other processes change the package energy and the busy-time denominator. Do not compare per-call energy across runs with different background load.
- **Overlapping concurrent calls.** Two calls that run at the same time cannot be separated by a package-wide counter. The paper's concurrent ranking result is not resolved for this reason.
- **Calls below the counter resolution.** Use the window-level fallback and treat the value as an estimate.
- **Frequency or governor changes mid-run.** The CPU-time and energy bases change; fix the frequency or discard the run.

## How to compare two implementations

1. Fix the governor and frequency (`userspace` or `performance` with a fixed set speed) and record `scaling_cur_freq`.
2. Isolate the measured core (`cpuset`/`isolcpus`) and close background work.
3. Run baseline and profiled versions in alternating order, with the same workload, duration, and repetitions.
4. Report `cpu_freq_mhz`, `cpu_cycles`, and `cpu_energy_domain` with the result. Prefer cycles over CPU seconds when the frequency is not fixed.
5. Keep the paired confidence interval and the quality flags; do not quote an absolute cost from one host as portable.

The recorder writes `schema_version` as its first CSV column and supports `qos_depth`, `qos_reliable`, `max_file_bytes`, and `flush_interval_rows` for backpressure and rotation. `flush_interval_rows=1` flushes every row and protects against data loss on a crash at the cost of a write syscall per call; the default 100 trades some crash durability for throughput. Rotation uses numbered suffixes (`.1`, `.2`, ...). Publisher QoS can be overridden with `POIROT_QOS_DEPTH` and `POIROT_QOS_RELIABLE`.

Each `ProfilingData` message still carries the full `SystemInfo` and `ProcessInfo`. `POIROT_PUBLISH_ASYNC=1` moves that serialization off the callback path; it does not remove the per-message metadata cost. A separate latched metadata topic would remove it, but is not part of the current schema.
