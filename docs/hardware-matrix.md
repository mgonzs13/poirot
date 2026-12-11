# Hardware and Environment Matrix

Use this checklist when validating a new host. Mark each row pass/fail/skip and
attach the command and raw log.

| Area | Case | Expected |
|---|---|---|
| RAPL | package + core present | `cpu_energy_domain == "core"`, `package_valid == true` |
| RAPL | core absent, package present | `QUALITY_DOMAIN_FALLBACK` set |
| RAPL | permission denied | zero energy, `valid == false`, no crash |
| RAPL | counter wrap | monotonic accumulated energy |
| Topology | single socket | `package_count == 1` |
| Topology | dual socket | `package_count == 2`, `QUALITY_MULTI_SOCKET` set |
| Topology | thread migrates | `QUALITY_SOCKET_FALLBACK` or valid per-socket split |
| cpufreq | `scaling_cur_freq` present | non-zero `cpu_freq_mhz` |
| cpufreq | absent | `cpu_freq_mhz == 0`, `QUALITY_FREQ_CHANGED` |
| Hybrid | P-core | `core_type == 2`, no `QUALITY_HYBRID_CORE` |
| Hybrid | E-core | `core_type == 1`, `QUALITY_HYBRID_CORE` set |
| SMT | sibling list present | `QUALITY_SMT` set |
| GPU | NVML available | non-zero GPU energy/utilization |
| GPU | no GPU | zero GPU fields, no crash |
| Timing-only | `POIROT_TIMING_ONLY=1` | only wall/CPU time non-zero |
| Fork | child after `fork()` | child gets fresh stats/descriptors |
| Multi-process | two processes | `QUALITY_MULTI_PROCESS`, coverage reported |
| Recorder | max size rotation | numbered files, header repeated |
| Recorder | async publish | drops counted, no unbounded queue |
| Python | no `os.sched_getcpu` | libc fallback returns a valid CPU |

## Hosts to cover

- 1 laptop, 1 desktop, 1 dual-socket server (if available).
- Intel hybrid and non-hybrid.
- SMT on and off.
- Container without `powercap` permission.
- GPU present and absent.

AMD CPU energy is out of scope by decision.
