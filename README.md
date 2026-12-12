# BIM MEP Router

**Constraint-Aware Orthogonal 3D Routing for BIM Environments**

A straight pipe run can cross beams even if its sampled endpoints are clear. This Python study searches a 3D lattice for short pipe centrelines with few bends, checks each complete segment and reopens the simplified IFC4 export to compare actual solids with the paths.

**Demo result.** Seven initial pipe–obstacle clashes, three validated routes, 29 m of pipe, eight bends and 11 straight IFC segments. The search expanded 9,427 direction states. In a separate crossing case, reversing priority changed feasibility from one pipe to both.

![Live routing inspector with original paths and verified segments](evidence/demo.png)

[Watch the barrier failure](evidence/demo.gif) · [Earlier interface](evidence/before.png) · [Initial audit](evidence/AUDIT.md) · [Interview guide](INTERVIEW_GUIDE.md)

## Run locally

From the repository root, use a dedicated Python 3.12 environment. The demo has no network or API dependency after installation.

~~~bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install ".[dev]"
python -m pytest -ra
ruff check .
python -m streamlit run app/router_app.py
~~~

Select **Close the room with a barrier**. Only the sprinkler can still route. The warning and table identify failed systems. Only successful, rechecked segments are downloadable. The original conflict count concerns obstacles, while route validation also includes earlier pipes.

## From geometry to a verified file

~~~mermaid
flowchart LR
  A[Room or selected IFC boxes] --> B[Inset room and mark blocked edges]
  B --> C[Directional A*]
  C --> D[Reconstruct turns]
  D --> E[Independent segment checks]
  E -->|reserve accepted pipes| B
  E --> F[IFC4 export]
  F --> G[Schema and world mesh checks]
~~~

[The search](engine/router.py) accepts metre coordinates on a grid anchored at the local origin. Decimal coordinates must be integer multiples of the step. Invalid, off-grid, coincident, outside, boundary-violating and blocked endpoints have explicit statuses. No clipping, snapping or implicit penetrations. The demo uses a 10 × 8 × 3.5 m room, three round pipes, four columns, two beams and a thin obstruction. The third system is now a water return.

### Discrete objective and proof

A state (x, y, z, d) records the incoming signed axis. The first state has no incoming direction. Each of six moves costs h plus λ if direction changes, with h > 0 in metres and λ ≥ 0 in metre equivalents. Total cost is L + λB. A reversal would also count as a direction change. Removing a backtrack strictly reduces length without adding direction changes. A shortest route therefore has no reversal.

The heuristic is h times Manhattan distance in grid indices. One transition reduces it by at most h and costs at least h. It is consistent, zero at the goal and admissible. Strict cost improvements, stale-entry rejection and a finite grid guarantee termination. The first goal removed from the heap has minimum cost over feasible discrete paths with prior reservations fixed, up to floating-point arithmetic. Resolution changes the feasible set. There is no continuous or global multi-pipe optimality claim.

### Collision and validation

The room shrinks by radius plus clearance on all six faces. Tangency to its inset boundary is allowed. Obstacle boxes expand by the same margin. Existing orthogonal centrelines expand by both radii plus clearance. Touching those expanded boxes counts as blocked. This L∞ envelope is conservative around corners. A small numerical guard is applied to comparisons.

For a positive-axis grid edge, overlap on its moving axis requires the edge end to reach the lower bound and its start to precede the upper bound. The two fixed coordinates must lie in the other intervals. Binary searches and array slices mark entire ranges of edges, including those with two clear endpoints. The [regression](tests/test_reference.py) puts a 0.14 m expanded barrier between nodes one metre apart. A node-only search would cross it.

[Independent validation](engine/validation.py) checks exact endpoints, positive orthogonal segments, the inset room, analytic interval gaps, earlier pipes, reversals and nonadjacent centreline intersections. It does not model finite-radius elbows, self-clearance between nearby parallel legs, supports or installation access. The [Dijkstra oracle](tests/test_reference.py) builds adjacency by enumerating every pair of free cells. It compares 12 small configurations including unreachable cases.

[IFC export](engine/ifc.py) checks each accepted path again and writes to a private temporary location. It creates a new metre-based IFC4 project with spatial containment, oriented round extrusions, system ID, sequence and clearance. It reopens the file, runs IfcOpenShell validation with EXPRESS rules, compares inventory and storey, box bounds, axial limits and radial distances of world vertices to 10⁻⁷ m. Only a passing file replaces the requested output. The file represents simplified solid envelopes. There are no ports, fittings, pipe walls, flow networks, design-code checks or edits to the source IFC.

## Evidence and limits

~~~bash
python -m benchmarks.run_benchmark
python -m benchmarks.plot
python -m evidence.compare
~~~

[Raw trials](evidence/scaling.json) contain three warmed repetitions per case, individual stages, statuses, validation attempts, valid-only totals and a separate tracemalloc run. Peak values cover traced Python allocations during solving and exclude some native memory. Geometry preparation includes input and axis preparation after the scenario exists. IFC time includes validation. The validation rate and routing rate both use all requested pipes as denominator because a route is only successful after validation.

![Median timing by trial](evidence/benchmark.svg)

| Case | Valid | States | Median solve ms | Length m | Bends | Cost m | Peak KiB |
|---|---:|---:|---:|---:|---:|---:|---:|
| Control, 0.25 m | 1/1 | 782 | 2.14 | 6 | 2 | 9 | 532 |
| Fine, 0.125 m | 1/1 | 3,786 | 9.28 | 6 | 2 | 9 | 2,900 |
| Coarse, 0.50 m | 1/1 | 130 | 0.43 | 6 | 2 | 9 | 64 |
| Five boxes at fixed raw volume | 1/1 | 562 | 1.66 | 6 | 2 | 9 | 446 |
| Wider obstacles | 1/1 | 2,154 | 4.97 | 7.5 | 2 | 10.5 | 1,202 |
| Four systems | 4/4 | 2,801 | 6.98 | 24 | 8 | 36 | 545 |
| Four times the room volume | 1/1 | 786 | 2.21 | 6 | 2 | 9 | 591 |
| Shorter run | 1/1 | 740 | 2.13 | 5 | 2 | 8 | 483 |
| No penalty | 1/1 | 482 | 1.02 | 6 | 3 | 6 | 140 |
| Sealed | 0/1 | 8,837 | 17.70 | — | — | — | 2,150 |
| A then B | 1/2 | 21 | 0.20 | 5 | 0 | 5 | 31 |
| B then A | 2/2 | 633 | 1.68 | 7 | 2 | 10 | 512 |
| Demo | 3/3 | 9,427 | 22.29 | 29 | 8 | 41 | 4,539 |

These are small, controlled examples on Apple M5, Python 3.12.16. More obstacles did not necessarily mean more expansions. Positions, effective inflated volume and reachable states also matter. The larger room left the optimal corridor almost unchanged. A first pipe through B's start blocked B. B first allowed A to detour. The cost of incomplete layouts is a partial sum and cannot be compared directly to complete layouts.

[Original profiling](evidence/profile.txt) found 8.043 of 8.580 solver seconds in repeated collision checks. Under the same demo dimensions, priorities, radii, endpoints, step, clearance and penalty, [before](evidence/router-repeat.json) and [after](evidence/after-repeat.json) medians were 1,601.649 and 22.593 ms over three runs after a warm-up. Lengths and bends agreed. Boundary semantics also changed, so the timing difference cannot be attributed solely to caching. Separate checked IFC export dominated the new demo at 844 ms median. This is a local measurement, with no real-time guarantee.

For N grid nodes, at most 6N + 1 direction states have constant out-degree. Search takes O(N log N) time and O(N) space in the bounded-degree model. Marking M boxes can take O(MN) in the worst case. Final validation for S compressed segments takes O(SM + S²). The implementation rejects grids above two million raw cells per search. This guard cannot guarantee memory availability. Later routes are sequential and can fail even if another ordering works.

## Real IFC probe

[RestageIFC v1.0.0](https://zenodo.org/records/21470658) by Chu Han Wu, Görkem Can Ertemli, Martin von Hilchen, Sigrid Brell-Cokcan and Marit Zöcklein describes the demonstrator at RWTH Aachen's Reference Construction Site. © 2026 Chair of Individualized Production in Architecture, RWTH Aachen University and Construction Robotics GmbH. [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The IFC4 file is unchanged and distributed by the source. Only derived measurements are included here. Download Restage_IP_ALL_MULTI_001.ifc from the record and check MD5 45b7223611d7a07e748c608bcbb1767b before reproducing.

~~~bash
python -m benchmarks.real /path/to/Restage_IP_ALL_MULTI_001.ifc
~~~

[The example](benchmarks/real.py) considered 191 beams and zero columns, selected 12 bounding boxes intersecting a 6 × 2 × 2 m region at world origin (0.5, −2.25, 1.4) m and subtracted that origin. The [first trial](evidence/real-blocked.json) ended at local (1, 1.75, 1) inside a keep-out zone. The [second trial](evidence/real.json) explicitly chose a different terminal at (1, 1.375, 1), with start (1, 0.25, 1), 40 mm radius, 60 mm clearance and 125 mm grid. Its straight path clashed with two beams. A 1.625 m route with two bends passed against the selected boxes. These are experimental terminals. Their positions were chosen for the trial. Other structure and building systems are excluded. World bounding boxes can overblock concave or rotated solids.

## Verification and next steps

See [local tests](evidence/local-checks.txt), [environment](evidence/environment.txt) and [CI definition](.github/workflows/ci.yml). The next engineering question is whether elbow envelopes and minimum straight lengths change feasibility. Reliable port geometry and fitting specifications are prerequisites.

Ali Nakhaee · Computational Engineering & Spatial AI · Research background at the University of Stuttgart, ICD and IMPRS-IS. No repository license has been selected. MIT is an option for the owner's consideration.
