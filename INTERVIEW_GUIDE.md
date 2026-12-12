# BIM MEP Router interview guide

## Walk through a route

Run the [demo](README.md#run-locally). Identify the seven original obstacle hits. The chilled-water route is 10.5 m with two bends. At a 1.5 m penalty it costs 13.5 m. The three systems cost 41 m in total. Close the barrier and explain why a valid sprinkler route cannot establish a complete layout. Reopen it and inspect the eleven exported straight segments.

## Search and proofs

1. **What problem is solved?** Find a minimum-cost orthogonal centreline on a bounded lattice for one round pipe, given fixed obstacles and earlier reservations. [route_all](engine/router.py) repeats that single-pipe problem in priority order.

2. **Why include direction?** Two paths can reach one cell with different continuation costs. Suppose arrival along X costs 5, along Y costs 5.5 and the only remaining move is Y. A bend penalty of 2 makes the second arrival cheaper overall. Keeping only the cheapest cell label could discard the optimum.

3. **What are the cost units?** A grid edge costs the step in metres. A direction change adds λ measured in equivalent metres. The initial direction is −1 and incurs no turn. A designer must supply the preference. It is not a fitted fabrication price.

4. **Why is Manhattan distance admissible?** Each axis-aligned step reduces at most one absolute index difference by one. Reaching the goal requires at least the sum of those differences in steps. Multiplying by the step length lower-bounds travel alone, and penalties are nonnegative.

5. **How do you prove consistency?** For adjacent states s and t, h(s) − h(t) ≤ step ≤ cost(s,t). The inequality also holds when the move points away from the goal. The goal heuristic is zero. This justifies terminating when the cheapest queued goal state is removed.

6. **What prevents infinite loops?** The bounded lattice has at most six incoming directions per cell plus the start sentinel. Every edge has positive length. The heap receives only strict improvements and stale entries are skipped. Exhaustion means NO_PATH on that graph.

7. **How are turns reconstructed?** Follow predecessor states from the goal. Retain the predecessor position where the incoming direction changes, add endpoints and reverse the list. Straight runs become one segment. Each interior waypoint then corresponds to a bend.

8. **Does a reversal count?** Any direction change costs a penalty. A backtrack adds two steps and cannot decrease the necessary number of transitions between its surrounding directions. Deleting it is cheaper. The independent validator rejects adjacent reversal in supplied geometry.

9. **How does resolution affect optimality?** A narrow corridor may contain no grid line. A finer aligned grid can expose a shorter route or restore feasibility. Different grids may be nonnested. A* proves optimality only on its own graph with fixed prior reservations.

10. **Why reject off-grid endpoints?** A silent shift changes the problem. Decimal divisibility is explicit. Connecting arbitrary terminals would require collision-tested orthogonal stubs, consideration of multiple stub orders and initial or final bend costs in the objective.

## Geometry and implementation

11. **How does tunneling happen?** A plate can sit between unblocked grid nodes. In [the regression](tests/test_reference.py) the barrier spans 2.49–2.51 m, with 0.06 m padding on each side. No integer X lies in that interval. A continuous crossing must still hit it.

12. **How are valid edges precomputed?** For each expanded box, find the first grid coordinate at or above its lower limit and the first strictly above its upper limit. For edges in the moving dimension, include one further lower index. Store positive-axis edge masks and look up a reverse move at its lower endpoint.

13. **What clearance is guaranteed?** On an orthogonal segment, the product of its coordinate intervals is exactly the segment. Expanded boxes give an L∞ keep-out zone. For a corner offset of 0.09 m on two axes, Euclidean separation is about 0.127 m. A 0.10 m box margin rejects it conservatively.

14. **Why are wall checks different?** Convex room bounds can be inset by the required margin and checked at endpoints. Tangency to an inset wall is allowed. Obstacle tangency is blocked. A 10⁻¹² m room comparison guard avoids rejecting decimal 0.3 because 0.1 plus 0.2 rounded upward.

15. **How are pipes separated?** Reserve every accepted segment and its own radius. Expand its centreline intervals by the two radii plus clearance for the next search. [Validation](engine/validation.py) independently compares interval gaps using the compressed path, including every earlier pipe.

16. **What remains unsolved at bends?** A right-angle corner is an ideal point. Real elbows consume tangent lengths and have swept envelopes. Minimum straight length, parallel self-clearance, slope, supports and fabrication rules are outside this model. Adding bend radius may require extra state.

17. **What if every endpoint is clear but a wall spans the room?** The search explores the accessible component and returns NO_PATH. BLOCKED_ENDPOINT instead identifies an endpoint inside an expanded obstacle or reservation. Validation failure has its own status. Empty waypoints never reserve cells.

18. **How does routing order change feasibility?** In [the crossing experiment](benchmarks/run_benchmark.py), A runs through B's terminal. A first leaves B blocked. B first lets A detour. The shorter partial total is meaningless for comparing complete solutions. For a small system count, try several priorities and compare completion first.

## Verification and performance

19. **How independent is the reference?** [The Dijkstra oracle](tests/test_reference.py) explicitly enumerates all pairs of free cells and links pairs one unit apart. It tracks direction and uses no heuristic, occupancy or production path routine. Twelve combinations check costs and infeasibility. Separate thin-obstacle tests cover geometry outside this cell oracle.

20. **What does IFC validation establish?** [The exporter](engine/ifc.py) creates local placements with their Z axes along the segments. It runs schema and EXPRESS validation on a reopened file, then checks element names, containment, box bounds and mesh vertices. For a pipe, project each vertex relative to the intended start onto the normalized axis. Extrema must be zero and the intended length. Every perpendicular distance must equal the radius.

21. **What would you inspect for a mirrored IFC pipe?** Compare a negative-X test against the expected axial limits. Verify the placement translation is at the segment start and the orthonormal basis is right-handed. Then inspect project units. A count of IfcPipeSegment entities would miss the error.

22. **What dominates runtime?** The original profile attributed 8.043 of 8.580 solver seconds to repeated collision checks. Marking whole edge ranges made expansion cheaper. A separate three-run demo study measured 22.29 ms median solve and about 844 ms checked export. Excluding export is essential when quoting search speed.

23. **What is the worst case?** With N nodes, bounded degree and a binary heap give O(N log N) search time and O(N) space. M full-volume boxes can cost O(MN) to mark. For S compressed segments the independent checks can cost O(SM + S²). Sequential routing repeats these costs with growing M.

24. **What would you change at building scale?** First measure memory by phase. A dense grid wastes space in distant regions. Cropping or hierarchical search could help, but cropping may remove the only valid detour. A fallback to a larger region would be necessary before concluding infeasibility.

25. **What does the external model demonstrate?** The [Restage example](evidence/real.json) tests SI mesh import, regional selection and routing around twelve beam boxes. Its endpoints were selected for an experiment. Missing classes remain invisible to the search. No existing network was redesigned.

## Whiteboard exercise

Draw a one-metre grid with a thin barrier at x = 2.5. Show the difference between blocked cells and blocked edges. Then construct two arrivals with different directions, derive the heuristic inequality, and finish by describing a failed IFC check that must prevent download.
