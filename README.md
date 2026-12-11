# POIROT (PrOfIling RObotics Tool)

<p align="center">
  <img src="./docs/logo.png" width="50%" />
</p>

---

**POIROT** is a comprehensive profiling and monitoring framework for ROS 2 applications that provides detailed insights into function performance, resource consumption, energy usage and CO2 emissions. With its htop-like terminal interface, real-time data visualization and CSV recording capabilities, POIROT enables developers to optimize their robotic systems for performance and sustainability, acting as a keen investigator of code inefficiencies.

---

<div align="center">

[![License: Apache-2](https://img.shields.io/badge/GitHub-Apache-2)](https://opensource.org/license/apache-2)
[![GitHub release](https://img.shields.io/github/release/mgonzs13/poirot.svg)](https://github.com/mgonzs13/poirot/releases)
[![Code Size](https://img.shields.io/github/languages/code-size/mgonzs13/poirot.svg?branch=main)](https://github.com/mgonzs13/poirot?branch=main)
[![Last Commit](https://img.shields.io/github/last-commit/mgonzs13/poirot.svg)](https://github.com/mgonzs13/poirot/commits/main)

[![GitHub issues](https://img.shields.io/github/issues/mgonzs13/poirot)](https://github.com/mgonzs13/poirot/issues)
[![GitHub pull requests](https://img.shields.io/github/issues-pr/mgonzs13/poirot)](https://github.com/mgonzs13/poirot/pulls)
[![Contributors](https://img.shields.io/github/contributors/mgonzs13/poirot.svg)](https://github.com/mgonzs13/poirot/graphs/contributors)

[![Python Formatter Check](https://github.com/mgonzs13/poirot/actions/workflows/python-formatter.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/python-formatter.yml?branch=main)
[![C++ Formatter Check](https://github.com/mgonzs13/poirot/actions/workflows/cpp-formatter.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/cpp-formatter.yml?branch=main)

| ROS 2 Distro |                                                                                                    Build and Test                                                                                                    |
| :----------: | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------: |
|   **Foxy**   |        [![Foxy Build](https://github.com/mgonzs13/poirot/actions/workflows/foxy-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/foxy-build-test.yml?branch=main)         |
| **Galatic**  |  [![Galactic Build](https://github.com/mgonzs13/poirot/actions/workflows/galactic-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/galactic-build-test.yml?branch=main)   |
|  **Humble**  | [![Humble Build and Test](https://github.com/mgonzs13/poirot/actions/workflows/humble-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/humble-build-test.yml?branch=main) |
|   **Iron**   |        [![Iron Build](https://github.com/mgonzs13/poirot/actions/workflows/iron-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/iron-build-test.yml?branch=main)         |
|  **Jazzy**   |       [![Jazzy Build](https://github.com/mgonzs13/poirot/actions/workflows/jazzy-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/jazzy-build-test.yml?branch=main)       |
|  **Kilted**  |     [![Kilted Build](https://github.com/mgonzs13/poirot/actions/workflows/kilted-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/kilted-build-test.yml?branch=main)      |
| **Lyrical**  |    [![Lyrical Build](https://github.com/mgonzs13/poirot/actions/workflows/lyrical-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/lyrical-build-test.yml?branch=main)    |
| **Rolling**  |    [![Rolling Build](https://github.com/mgonzs13/poirot/actions/workflows/rolling-build-test.yml/badge.svg?branch=main)](https://github.com/mgonzs13/poirot/actions/workflows/rolling-build-test.yml?branch=main)    |

</div align="center">

## Table of Contents

- [Features](#features)
- [Measurement Validity](#measurement-validity)
- [Installation](#installation)
- [Usage](#usage)
- [Demos](#demos)
  - [Quick Start Demo](#quick-start-demo)
  - [Running with TUI](#running-with-tui)
  - [Recording Data to CSV](#recording-data-to-csv)

## Features

- **Core Profiling Library (poirot)**: Automatic system detection, comprehensive metrics (timing, memory, I/O, energy, CO2), low overhead, ROS 2 integration.
- **Terminal User Interface (poirot_tui)**: Real-time table and graphs, interactive controls.
- **CSV Recorder (poirot_recorder)**: Records profiling data to CSV for analysis.
- **Demo Applications (poirot_demos)**: Examples for ROS 2 profiling.
- **Message Definitions (poirot_msgs)**: Custom ROS 2 messages for profiling data.

## Measurement Validity

CPU time is scheduled time and depends on the CPU frequency. POIROT reports the selected RAPL domain, the effective frequency, an approximate cycle count, and an `energy_quality_flags` bitmask for every call. It prefers the `core` domain and subtracts an idle baseline before attributing energy. Read [docs/measurement-validity.md](docs/measurement-validity.md) before comparing implementations or quoting energy numbers across hosts; fix the frequency and isolate the core for a fair comparison.

## Installation

```shell
cd ~/ros2_ws/src
git clone https://github.com/mgonzs13/poirot
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
```

To run the tests:

```shell
colcon test --packages-select poirot
colcon test-result --verbose
```

### API Keys Setup

POIROT uses the Ember Climate API to fetch real CO2 emission factors for energy consumption calculations. To enable CO2 monitoring, you need to obtain a free API key from [Ember](https://ember-energy.org/data/api/) and set it as an environment variable:

```shell
export EMBER_KEY="your_api_key_here"
```

Without this key, the CO2 factor is not loaded, CO2 is reported as zero, and the profiling message sets `co2_factor_loaded` to false. The energy fields remain valid.

### RAPL Permissions Setup

POIROT uses RAPL (Running Average Power Limit) to monitor CPU energy consumption by reading from `/sys/class/powercap/intel-rapl/*/energy_uj` files. These files typically require special permissions to access. To resolve permission issues, create a `rapl` group and configure the appropriate permissions:

```shell
# Create rapl group
sudo groupadd rapl

# Add your user to the rapl group
sudo usermod -a -G rapl $USER

# Install sysfsutils
sudo apt install sysfsutils -y

# Run the following script to add the required lines to /etc/sysfs.conf
for rapl_dir in /sys/class/powercap/intel-rapl*; do
    if [ -f "$rapl_dir/energy_uj" ]; then
        domain=$(basename "$rapl_dir")
        sudo echo "mode class/powercap/$domain/energy_uj = 0440" | sudo tee -a /etc/sysfs.conf
        sudo echo "owner class/powercap/$domain/energy_uj = root:rapl" | sudo tee -a /etc/sysfs.conf
    fi
done

# Restart the sysfsutils service.
sudo systemctl restart sysfsutils

# Reboot or log out and back in for group changes to take effect
# You can also run the following command to activate the changes to groups:
newgrp rapl
```

After following these steps, POIROT should be able to read energy consumption data without permission errors.

### GPU Setup

POIROT's GPU monitor uses `nvidia-smi` for NVIDIA GPUs and `rocm-smi` for AMD GPUs to collect GPU metrics such as power consumption and utilization. Ensure these tools are installed on your system. Without these tools, GPU monitoring will not be available.

GPU sampling is the most expensive metric source. To disable it and reduce the per-call profiling cost, set `POIROT_DISABLE_GPU=1`. GPU utilization, GPU memory, and GPU energy are then reported as zero, while the CPU, memory, I/O, and CO2 metrics remain active.

### Overhead and Optimized Reads

The default configuration keeps full per-call resolution and uses the optimized read paths:

- RAPL `energy_uj` and `/proc/stat` descriptors are opened once and read with `pread`.
- `/proc/self/statm` is opened once and read with `pread` for resident memory.
- Each thread caches its `/proc/self/task/<tid>/io` descriptor and reads it with `pread`.
- Thread CPU time uses `clock_gettime(CLOCK_THREAD_CPUTIME_ID)`; context switches use `getrusage(RUSAGE_THREAD)`.
- The process thread count is read from field 20 of `/proc/self/stat` and refreshed every 100 calls, not on every call.
- The profiler no longer copies a full `FunctionStats` record through a map before publishing.

The Python implementation mirrors these optimizations: cached `/proc/self/statm` and per-thread `/proc/.../io` descriptors, `getrusage(RUSAGE_THREAD)` for context switches, `/proc/self/stat` for the thread count, and process metadata refreshed every 100 calls. A short local benchmark measures about **100 µs per empty Python call** with GPU monitoring disabled; the C++ path is faster because it avoids the Python interpreter and Python ROS message overhead.

On the validation host, an empty profiled call in the C++ CPU-only configuration costs about **41 µs**. At 100 Hz the full CPU-only configuration adds about **1.3 percentage points** of CPU load; at 1 kHz it adds about **9 percentage points**. Absolute values depend on the CPU governor, frequency, and background load.

Optional reduced-cost modes in the C++ implementation:

- `POIROT_DISABLE_GPU=1` disables GPU monitoring. This is also honored by the Python implementation.
- `POIROT_DISABLE_ENERGY=1` disables RAPL and reports energy and CO2 as zero.
- `POIROT_TIMING_ONLY=1` reports only wall time and CPU time; memory, I/O, context switches, energy, CO2, and GPU are zero.
- `POIROT_GPU_SAMPLER_HZ=<hz>` moves GPU sampling to a background thread (Python and C++).
- `POIROT_PUBLISH_ASYNC=1` publishes from a queue; `POIROT_PUBLISH_QUEUE=<n>` sets its depth.
- `POIROT_RT_SAFE=1` makes the async publish queue non-blocking (best effort, not hard real-time).
- `POIROT_QOS_DEPTH=<n>` and `POIROT_QOS_RELIABLE=0|1` override the publisher QoS.
- `POIROT_MAX_FUNCTIONS=<n>` bounds the Python statistics map (default 1000).
- `POIROT_ENERGY_SCOPE=package|thread` selects the attribution denominator (default `package`).
- `POIROT_CO2_CACHE=<path>` and `POIROT_CO2_MAX_AGE_S=<s>` control the CO2 factor cache.

Background RAPL sampling and slow-metric stride are not part of the current implementation. They were evaluated and removed because they reduce per-call energy or resource resolution.

The static system, process, and function metadata is still included in every `ProfilingData` message for compatibility. Sending it once and using IDs would require a message-schema and consumer change; it has not been done.

### Threading and Multi-Process Behavior

Each thread has its own profiling context stack, wall/CPU timers, context-switch counter, and I/O byte counters. Thread CPU time and context switches are thread-local. Memory is the **process** resident-set change, not a per-thread allocation counter; concurrent allocations are attributed to the call that observes the RSS change.

RAPL and GPU energy are shared resources:

- RAPL exposes package-level energy. POIROT splits the package delta among profiled calls in proportion to CPU time. Concurrent calls on different threads share the same package energy, so overlapping per-call energy values are approximate and can overlap. The raw package delta is also reported.
- NVML reports per-process GPU utilization and energy. When several processes share the GPU, the per-process share is approximate.

Multiple processes each create their own POIROT instance and publisher. Timing, CPU time, memory, and I/O are measured per process, and the TUI/recorder distinguish processes by PID. Energy and CO2 are **not** isolated per process: every POIROT process reads the same system-wide RAPL package counter, so concurrent POIROT processes can double-count package energy. For multi-process energy accounting, use one aggregator, cgroup-level energy measurement, or avoid concurrent per-process RAPL attribution.

ROS 2 publication is thread-safe, but messages from multiple threads are serialized by the middleware. At high callback rates, publication and DDS delivery become part of the per-call cost.

## Usage

1. **Add dependency in `package.xml`**:

   ```xml
   <depend>poirot</depend>
   ```

2. **Update `CMakeLists.txt`**:

   ```cmake
   find_package(poirot REQUIRED)

   add_executable(your_node src/your_node.cpp)
   target_link_libraries(your_node
     poirot::poirot
   )
   ```

3. **Instrument your C++ code**:

   ```cpp
   #include "rclcpp/rclcpp.hpp"
   #include "poirot/poirot.hpp"

   using namespace poirot;

   class MyNode : public rclcpp::Node {
   public:
     MyNode() : Node("my_node") {
       // Create timer, subscribers, etc.
       timer_ = create_wall_timer(
         std::chrono::seconds(1),
         std::bind(&MyNode::timer_callback, this));
     }

   private:
     void timer_callback() {
       PROFILE_FUNCTION();  // Automatically profiles this function

       // Your function logic here...
     }

     rclcpp::TimerBase::SharedPtr timer_;
   };

   int main(int argc, char* argv[]) {
     rclcpp::init(argc, argv);
     auto node = std::make_shared<MyNode>();
     rclcpp::spin(node);
     rclcpp::shutdown();
     return 0;
   }
   ```

4. **Instrument your Python code**:

```python
import rclpy
from rclpy.node import Node
from poirot import profile_function

class MyNode(Node):

    def __init__(self) -> None:
        super().__init__("my_node")

        # Create a timer that fires every 1 second
        self.timer = self.create_timer(1.0, self.timer_callback)

    @profile_function # Automatically profiles this function
    def timer_callback(self) -> None:
        # Your function logic here...

def main() -> None:
    rclpy.init()
    node = MyNode()
    executor = rclpy.executors.SingleThreadedExecutor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        publisher_node.destroy_node()
        subscriber_node.destroy_node()

if __name__ == "__main__":
    main()
```

## Demos

### Quick Start Demo

The fastest way to see POIROT in action is to run the demo application with the TUI monitor:

**Terminal 1** - Run the C++ demo node with profiling:

```bash
ros2 run poirot_demos demo_node
```

Or for the Python demo node with profiling:

```bash
ros2 run poirot_demos demo_node.py
```

**Terminal 2** - Run the TUI monitor:

```bash
ros2 run poirot_tui poirot_tui
```

You should see a live table displaying profiling metrics for the demo node's timer and subscription callbacks, including wall time, CPU usage, memory consumption, energy and CO2 emissions.

https://github.com/user-attachments/assets/d55aa278-0150-41a6-b064-2ef51294a8c5

### Running with TUI

The TUI provides multiple views and interactive controls:

#### TUI Controls

**General Navigation**:

- `Q` / `ESC` - Quit
- `Tab` / `Shift+Tab` - Next/Previous tab
- `←` / `→` - Previous/Next tab
- `1-0` - Jump to specific tab
- `C` - Clear all data
- `Mouse` - Click to interact

**Table View**:

- `↑` / `K` / `↓` / `J` - Navigate rows
- `PgUp` / `PgDn` - Page up/down
- `Home` / `G` - First row
- `End` / `Shift+G` - Last row
- `H` / `L` - Scroll table left/right horizontally
- `S` - Cycle sort column
- `R` / `O` - Toggle sort order

**Graph Views**:

- `↑` / `K` / `↓` / `J` - Navigate function list
- `Space` / `Enter` - Toggle selected function in graph
- `A` - Enable all functions
- `N` - Disable all functions

#### Available Tabs

1. **Table** - Main table view with all profiling data
2. **Wall** - Wall time graph over time
3. **CPU** - CPU time graph over time
4. **Mem** - Memory usage graph over time
5. **IO-R** - I/O read bytes graph over time
6. **IO-W** - I/O write bytes graph over time
7. **Ctx** - Context switches graph over time
8. **CPU Enrg** - Energy consumption graph over time by the CPU
9. **GPU Enrg** - Energy consumption graph over time by the GPU
10. **Enrg** - Energy consumption graph over time
11. **CO2** - CO2 emissions graph over time

### Recording Data to CSV

To record profiling data for offline analysis:

**Terminal 1** - Run your ROS 2 application:

```bash
ros2 run poirot_demos demo_node
```

**Terminal 2** - Start the recorder:

```bash
ros2 run poirot_recorder poirot_recorder_node --ros-args -p csv_file_path:=/tmp/profiling_data.csv
```

The CSV file will contain comprehensive profiling data including timestamps, function names, call counts, timing metrics, memory usage, I/O statistics, energy consumption, CO2 emissions and system information. The first column is `schema_version`; see `docs/schema-policy.md`.

Recorder parameters: `qos_depth` (default 10), `qos_reliable` (default true), `max_file_bytes` (0 = unlimited), `flush_interval_rows` (default 100), and `max_rotated_files` (0 = unlimited). Rotation writes numbered `.1`, `.2`, ... files.
