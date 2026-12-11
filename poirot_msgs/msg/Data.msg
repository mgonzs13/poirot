int64 wall_time_us                    # Wall clock time in microseconds
int64 cpu_time_us                     # CPU time in microseconds
int64 process_cpu_time_us             # Process CPU time in microseconds
int64 system_cpu_time_us              # Total system CPU time in microseconds
float64 gpu_utilization_percent       # Percentage of GPU used

int64 mem_kb                          # Memory change during call in KB
int64 gpu_mem_kb                      # GPU memory used during call in KB

int64 io_read_bytes                   # Bytes read during call
int64 io_write_bytes                  # Bytes written during call
int64 ctx_switches                    # Context switches during call

float64 cpu_energy_uj                 # CPU energy consumed in microjoules
float64 cpu_total_energy_uj           # Total package energy consumed in microjoules
float64 cpu_selected_energy_uj        # Raw selected-domain (core) energy in microjoules
float64 gpu_energy_uj                 # GPU energy consumed in microjoules
float64 total_energy_uj               # Total energy (CPU + GPU) in microjoules
float64 co2_ug                        # CO2 emissions in micrograms

int64 child_cpu_time_us               # Child-process CPU time in microseconds
float64 child_energy_uj               # Child-process attributed CPU energy in microjoules

uint8 QUALITY_OK=0
uint8 QUALITY_SHORT_INTERVAL=1
uint8 QUALITY_NESTED=2
uint8 QUALITY_FREQ_CHANGED=4
uint8 QUALITY_DOMAIN_FALLBACK=8
uint8 QUALITY_MULTI_PROCESS=16
uint8 QUALITY_MULTI_SOCKET=32
uint8 QUALITY_IDLE_NOT_CALIBRATED=64
uint8 QUALITY_OVERLAP=128
uint8 QUALITY_GPU_WINDOW=1
uint8 QUALITY_PACKAGE_FALLBACK=2
uint8 QUALITY_SOCKET_FALLBACK=4
uint8 QUALITY_HYBRID_CORE=8
uint8 QUALITY_SMT=16
uint8 QUALITY_COUNTER_RESOLUTION=32
uint8 QUALITY_PACKAGE_SCOPE=64

int32 cpu_id                          # CPU the thread ran on at the call boundary
float64 cpu_freq_mhz                  # Effective CPU frequency during the call
float64 cpu_cycles                    # Approximate CPU cycles for the call
float64 cpu_energy_exclusive_uj       # CPU energy excluding nested child calls
uint8 energy_quality_flags            # Bitmask of attribution quality caveats
uint8 energy_quality_flags_high       # High-byte quality caveats
string cpu_energy_domain              # RAPL domain used for attribution
int64 gpu_window_us                   # Interval covered by the GPU energy read
