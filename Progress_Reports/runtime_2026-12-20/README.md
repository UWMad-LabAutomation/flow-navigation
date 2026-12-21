# Offline FLOW runtime measurements · 2026-12-20

Spatial indexing reduced median collision-check time **61.8%** with 40
attempted marks. The isolated benchmark excludes other MPPI work, ROS
transport, executors, Gazebo and hardware. [Raw trials](bench.csv)

| Measurement | Before | After | Change |
|---|---:|---:|---:|
| Height map load | 22.55 ms | 10.38 ms | −54.0% |
| Batch, 0 marks | 4.84 ms | 4.39 ms | −9.2% |
| Batch, 8 marks | 10.28 ms | 7.35 ms | −28.5% |
| Batch, 40 marks | 19.60 ms | 7.48 ms | −61.8% |
| p95, 40 marks | 22.38 ms | 9.99 ms | −55.3% |
| Estimated batches/s, 40 marks | 51.0 | 133.6 | +161.8% |
| Paced CPU, 40 marks | 42.2% | 17.2% | −25 points |
| p95 interval error, 40 marks | 0.115 ms | 0.102 ms | overlapping ranges |
| Batch, 160 marks | 56.71 ms | 8.37 ms | −85.2% |
| p95 interval error, 160 marks | 16.43 ms | 0.100 ms | −99.4% |
| C++ peak RSS | 32,672 KiB | 21,584 KiB | −33.9% |
| AMCL callback | 363 µs | 106 µs | −70.8% |
| AMCL p95 | 789.3 µs | 146.5 µs | −81.4% |
| Rail sweep | 644.4 µs | 199.9 µs | −69.0% |
| Rail peak allocation | 135,793 B | 33,613 B | −75.2% |
| Python peak RSS | 52,428 KiB | 52,648 KiB | +0.4% |
| AMCL map setup | 5.8 µs | 181.8 µs | +176 µs |

## Method and changes

Baseline `b36ab01` included local build settings. Five alternating pairs ran
on Ryzen 5 3600, Ubuntu 24.04.5 WSL2, Jazzy, GCC 13.3, Python 3.12.3 and
NumPy 1.26.4. Values are medians across runs. Capacity uses reciprocal
median time. Peak RSS covers each harness separately.

[Height checks](height.cpp) use contiguous static candidates and 4 × 4
tiles for live marks. Exact collision tests retain file order. Dense unknown
grids can increase retained capacity. The private 197 × 283 map has seven
components and 5 cm cells. Each refresh checks 1,000 synthetic trajectories
up to 48 samples from lab spawn. Masks and duplicates reduce active marks.

After five warmups and 30 timed batches, a separate 20 Hz loop measured
p95 absolute interval error from 50 ms. Neither version missed a period at
40 marks. At 160, misses fell from 150/150 to zero. WSL2 CPU accounting
exceeded 100% under saturation, so CPU comparisons use 40 marks.

[Python tests](navigation.py) use 181-bin scans, fixed clock, immediate TF,
no-op publication and 50 rail intervals. After 30 warmups, time 500 calls
or 50 map builds. Tracemalloc covers ten separate calls. Precomputing wall
matches raised peak setup allocation from 504 to 172,528 bytes. The first
scan recovered the extra time. Rail checks reject nonoverlap before rotation
and resolve names only on hits.

The 40-mark median ranged from 19.21–20.46 ms before and 6.50–8.74 ms
after. Sub-millisecond jitter differences overlap across trials. A miss
means computation exceeded the 50 ms deadline. The next batch starts
immediately after overruns. Throughput estimates leave controller rates
unchanged.

## Reproduction

After `./flow build robot_navigation`, set `HEIGHT_MAP` to the generated
lab `height_map.txt`. Run from the workspace root without starting ROS nodes.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1
report=Progress_Reports/runtime_2026-12-20
work=$(mktemp -d)
mkdir -p "$work/base/robot_costmap_plugins"
header=robot_costmap_plugins/height_map.hpp
git show "b36ab01:src/robot_costmap_plugins/include/$header" > "$work/base/$header"
for module in localization_scan rail_clearance; do
  git show "b36ab01:src/robot_navigation/robot_navigation/$module.py" > "$work/$module.py"
done
sed 's/from robot_navigation\./from /' "$report/navigation.py" > "$work/before.py"
flags=build/robot_costmap_plugins/CMakeFiles/test_height_map.dir/flags.make
for version in before after; do
  include=src/robot_costmap_plugins/include
  if [[ $version == before ]]; then include=$work/base; fi
  g++ -std=c++17 -O3 -I"$include" $(sed -n 's/^CXX_INCLUDES = //p' "$flags") \
    "$report/height.cpp" -o "$work/$version" -L/opt/ros/jazzy/lib -lnav2_costmap_2d_core -pthread
done
for trial in 1 2 3 4 5; do
  versions="before after"
  if ((trial % 2 == 0)); then versions="after before"; fi
  for version in $versions; do
    script=$report/navigation.py
    if [[ $version == before ]]; then script=$work/before.py; fi
    echo "$trial $version"
    timeout 32 taskset -c 2 "$work/$version" "$HEIGHT_MAP"
    timeout 24 taskset -c 2 python3 "$script" "$HEIGHT_MAP"
  done
done
```

## Validation

Nine packages built. Tests increased from 129 to 132 passing. Dependency,
launch argument, linking and whitespace checks passed. Runtime code changed
+98/−40 lines and regression tests added 58.

Sanitized C++ comparisons agreed on 240,000 queries and reasons. Python
matched 187,226 endpoints, 800 serialized scans and 3,000 sweeps.
Cases covered changed costs, unknown lift, grid boundaries, rotations,
margins, reloads and full sweeps. Both builds rejected 239, 551, 551 and
567 trajectories respectively. Input scans stayed unchanged. ROS frame
IDs were aligned to avoid uninitialized serialization padding.

Interfaces,
rates, safety checks and Omni tuning stayed unchanged. Live controller
jitter, DDS, SLAM, docking and Thor/Pi performance remain unverified.
Profile cloud transport, collision-monitor subscriptions and live TF waits
before considering composition or executor changes. Such changes require
approval. No physical robot movement commands were sent.
