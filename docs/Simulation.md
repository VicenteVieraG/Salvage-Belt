# Simulation design

The raylib application and the terminals use the same `salvage::core::Simulation`. The core owns the world, integrator, collision detection, response, and timings. The graphical session handles fixed ticks and submits a ship force by body ID. The renderer consumes borrowed body, candidate, and contact views and converts core vectors to raylib types. Structures expose their debug geometry on request.

## Seeded fields

The default step is 1/120 s and gravity is zero. Bounds define the initial placement region. The belt is open and bodies can drift outside the spawn region. To reproduce a visual comparison, cold-start both runs, retain the same settings, and compare the same number of ticks. The free-camera controls and Explorer follow camera supply no forces to the world.

Generation uses `splitmix64-per-body-v1`. A body stream starts at the mixed value of the seed plus its dense ID. It draws the collider extents, velocity components, inverse mass, and position, in that order. The integer-to-double conversion uses the upper 53 bits and scales them by 2⁻⁵³. A stable ID-ordered placement pass redraws only the position of each rejected body until its AABB is disjoint from all previously accepted AABBs or the attempt budget is exhausted. Initial field generation is repeatable across worker counts on the same build.

The visual Explorer offers body counts from 64 to 32,768, doubling at each preset. One third of the bodies, rounded down, are debris. The initial cubic volume grows with body count within each density setting. Drift sets the component speed range and the actual initial velocity comes from the seeded draw. Applying settings or changing algorithms builds a new world and index, clears result buffers and metrics, and pauses at tick zero. The selected overlays stay available. For every simulation body, the Colliders overlay draws its collision shape and the AABBs overlay draws its outer bounding box. The index, candidate, and contact overlays have drawing limits.

The desktop app renders without an application FPS cap. The visual session advances at most eight fixed ticks' worth of frame time after a stall. The desktop app uses the last tick's cost to reduce the number of catch-up ticks when the scene gets expensive. Pausing clears the pending tick accumulator. Single-step executes one configured tick. The CLI executes its configured number of ticks directly.

The Explorer shows simulated time as completed ticks multiplied by the fixed step. Wall-clock time measures elapsed time while the run is active, including rendering and stalls, plus time spent executing manual steps. Both clocks reset with the field. The real-time factor divides simulated time by wall-clock time. A value of 1.00x means the simulation is keeping pace with real time.

Average FPS is the number of frames completed while the Explorer runs divided by their combined duration, including slow frames. Pausing freezes the average. A cold restart clears it.

## Colliders and response

Asteroids use spheres. Debris uses a box, a two-box L-bracket, or a three-box U-yoke. All three broad phases index the outer AABB of each body. The narrow phase tests the solid pieces and keeps the deepest child contact per body pair. Equal depths use a stable part order. The collider overlay draws the individual pieces. All dynamics are translational. The rescue craft uses a spherical proxy of radius 3.25 and the wreck uses three static boxes with zero inverse mass. The rendered craft can yaw and pitch. Its collision shape is independent of that orientation. Near the wreck, the docking rig applies a position-correcting force to the same dynamic ship. It still receives impulses from contacts. The lift, cradle, and capsule artwork follow an authored animation timeline.

Each tick integrates the bodies, refreshes bounds, updates the broad phase, normalizes and sorts candidate pairs by ID, tests exact shape contact, and resolves the confirmed contacts. Tangency counts as contact. Sphere/sphere, sphere/box, and box/box tests select deterministic normals for coincident centers and tied axes. Shape dimensions and inverse masses must be finite and nonnegative.

The sequential solver applies up to 16 velocity passes and eight positional passes in stable contact order. It mixes restitution by maximum and friction by geometric mean. Restitution is suppressed below a closing speed of 0.5 world units/s. Positional passes correct 80% of overlap beyond the 10⁻⁵ world-unit slop, weighted by inverse mass. The discrete detector samples the integrated pose, so sufficiently fast bodies can pass through each other between ticks. The tests exercise that limitation.

## Broad phase

| Strategy | Index and search |
| --- | --- |
| Brute force | Tests the AABB of every unordered pair. The expected examined count is N(N − 1)/2. |
| K-d tree BSP | Rebuilds each tick, rotating the split axis X, Y, Z and splitting at the median center. Leaves hold at most eight bodies unless a larger set all spans the split. A body touching or crossing a plane stays at the split node. A query visits a child only when its own AABB can extend into that child's side. |
| Sweep and prune | Keeps the order of X intervals between ticks. Checks whether the order changed before sorting by minimum X and body ID. The scan stops when the next minimum exceeds the current maximum, so coincident ends reach the full AABB test. |

The headless oracle tests exact contacts for every unordered pair independently of the three broad phases. In simulation mode it checks the resolved state as well. Spatial hash grid, dynamic BVH, and WebAssembly are planned extensions.

Salvage Belt and Salvage Analytics show the latest tick's body-pair AABB tests and the active algorithm's accumulated total. Each call to the AABB overlap test counts once. Index construction, traversal, and pruning contribute to the broad-phase timings. Analytics retains separate totals when switching algorithms live. A cold restart clears the counts. Benchmark repetitions count from their first warmup tick, and older reports can show a running total over their recorded measurements.

## Distant ring rendering

The visualizer places Saturn and the middle-distance rocks in world space. The rocks are instanced from a low-poly mesh and shrink out of view near the playable field and at the outer edge of their range. They carry no collision state.

The sky shader reconstructs a world-space viewing ray for each pixel. It intersects several thin layers around the ring plane, clips the samples to Saturn's annulus, and shades the material using a position-based pattern of bands, gaps, and debris flecks. The shader blends flecks and narrow bands into the surrounding dust as they become too small to resolve. The starfield depends on the ray direction, while the ring pattern also responds to camera position.
