# Baseline review · b9e7c900aa59892279d9f999dc565c90f35cc9af

Clean two-commit main. Python 3.12.16 on Apple M5, CPU. See before-tests.txt, before.png, environment.txt and router.probe. At this revision run PYTHONPATH=. python path/to/probe.py and compare.py, then python benchmarks/run_benchmark.py and python -m cProfile -s cumulative benchmarks/run_benchmark.py. The comparison discards a warm-up, then records three wall times and status, metres, bends, expanded states for each priority.

* Critical — Start x=0.61 became 0.50 and x=-1 became 0.25. A 0.25 wall offset passed with required 0.325. Identical endpoints produced a zero segment. Export trusts status, skips short geometry, calls a duct a pipe and writes a shared path.
* High — No input bounds, finite cost or degeneracy checks. Final validation repeats the collision helper. Thin test expanded width 0.35 exceeds step 0.25. Blocked endpoint is confused with unreachable. No reference costs, schema, mesh or inter-system assertions.
* Medium — Repeated NumPy segment checks consumed 8.043 of 8.580 profiled solver seconds across nine solves. Dense coordinates, unbounded grid, order dependence, misleading residual clash count, off-grid scaled benchmark inputs, no stage costs or real IFC input. No CI or dependency lock.
* Low — README is a dangling fence. No license. Unclear UI units for penalties, no displayed cost.
