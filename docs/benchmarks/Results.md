# Collision benchmark results

All 24 variants passed the all-pairs oracle across the two modes. The 3,840 measured ticks are in [simulation.csv](simulation.csv) and [replay.csv](replay.csv).

## Setup

| Parameter | Value |
| --- | --- |
| Machine | AMD Ryzen AI Max+ 395, 32 logical CPUs, 30.5 GiB visible RAM |
| System | Ubuntu 26.04.1 LTS, Linux 7.0.0-44-generic, x86-64 |
| Build | Salvage Belt 0.6.0, working tree based on `9ee7fcb7b58b`; GCC 15.2.0, CMake 4.2.3, C++23, Release, `-O3 -DNDEBUG`, IPO enabled |
| Execution | One worker pinned to logical CPU 12, seed 42, fixed step 1/120 s, contact response enabled |
| Sampling | 12 warm-up ticks and 32 measured ticks per cold start, five repetitions per variant |
| Initial field | Half spheres and half boxes, size range 0.5–1.5 world units, initial velocity components in ±4 units/s, inverse mass in 0.25–2 |
| Uniform and clustered | The generator uses a cube spanning ±24 world units on each axis. The clustered case scales the coordinates by 0.25 and offsets the half-spaces along X to create two groups. |

Run from the repository root after building the Release binaries. On Linux, choose an available logical CPU to reproduce the pinning.

```bash
for mode in simulation replay; do
  taskset -c 12 ./build/bin/salvage-headless --mode "$mode" --algorithm all \
    --scenario uniform,clustered --workers 1 --bodies 128,768 --seed 42 \
    --warmup 12 --steps 32 --repetitions 5 \
    --json "${mode}.json" --csv "${mode}.csv"
done
```

The simulator excludes validation and preparation from the measured ticks. Simulation times the full physics step. Replay feeds each variant the same ordered pre-response poses and times detection, including index maintenance, search, normalization, and narrow phase. Each number below summarizes the five means of 32 ticks. The CSV files use seconds and bytes and include all measured phases and work counters. Empty cells are inapplicable in that mode.

## Measured timings

| Scenario | Bodies | Algorithm | Full tick median / p95 (µs) | Replay detection median / p95 (µs) |
| --- | ---: | --- | ---: | ---: |
| Uniform | 128 | Brute force | 7.03 / 7.16 | 4.06 / 4.29 |
| Uniform | 128 | K-d tree | 17.48 / 18.49 | 11.38 / 12.01 |
| Uniform | 128 | Sweep and prune | 5.62 / 5.82 | 3.11 / 3.38 |
| Uniform | 768 | Brute force | 605.98 / 612.98 | 420.42 / 428.54 |
| Uniform | 768 | K-d tree | 418.52 / 418.90 | 292.75 / 293.93 |
| Uniform | 768 | Sweep and prune | 177.83 / 178.88 | 121.35 / 122.04 |
| Clustered | 128 | Brute force | 13.63 / 13.81 | 7.10 / 7.22 |
| Clustered | 128 | K-d tree | 39.98 / 40.96 | 25.64 / 26.73 |
| Clustered | 128 | Sweep and prune | 19.37 / 19.55 | 11.11 / 11.31 |
| Clustered | 768 | Brute force | 851.10 / 970.56 | 667.26 / 668.83 |
| Clustered | 768 | K-d tree | 648.35 / 830.76 | 559.67 / 562.53 |
| Clustered | 768 | Sweep and prune | 354.77 / 393.70 | 247.24 / 248.94 |

Sweep and prune had the lowest full-tick median in both 768-body scenes. It was 3.41× faster than brute force in the uniform field and 2.40× faster in the clustered field. At 128 clustered bodies, brute force had the lowest median. In the 768-body uniform replay, median per-tick index maintenance was 50.36 µs for the k-d tree and 7.42 µs for sweep and prune. The per-tick measurements show how much budget the index consumes before pair checks begin.

In the 768-body clustered simulation, the estimated peak index and pair-buffer storage was 194 KiB for brute force, 209 KiB for the k-d tree, and 212 KiB for sweep and prune. These estimates measure reserved buffers for collision work. Whole-process memory includes additional storage.

This run compares two field distributions and one seed on a shared desktop. It measures serial execution over short runs. Crossover sizes, scheduling effects, and scaling across worker counts require additional measurements.
