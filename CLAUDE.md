# CLAUDE.md

## What this is

bipm_g2o (Abdelkarim, Goerges, Voos, "Barrier Method for Inequality Constrained Factor Graph Optimization With
Application to Model Predictive Control", RA-L 2025): a header-only C++17 extension of g2o that adds equality and
inequality constraint edges to factor graphs and solves them with a Barrier Interior Point Method (BIPM: log
barrier `-1/kappa log(-g(x))` with an increasing kappa schedule, Lagrange-multiplier vertices for equalities)
or, as the baseline, an Augmented Lagrangian (AL) method. The README mentions an adaptive cruise control (ACC)
MPC demonstration, but the repository only contains three small constrained toy problems.

## Layout

- `include/bipm_g2o/` - the library (headers only):
  - `sparse_optimizer_for_constraints.{h,hpp}` - `SparseOptimizer` subclass holding equality/inequality edges,
    termination criteria (`setEpsilonConvergence`, `setEpsilonConstraint`).
  - `sparse_optimizer_bipm.{h,hpp}` - `SparseOptimizerBIPM` (kappa initial/update factor/final, inner iterations,
    backtracking to keep inequalities strictly feasible). Requires a strictly feasible start.
  - `sparse_optimizer_al.{h,hpp}` - `SparseOptimizerAL` (rho initial/update/max).
  - `base_fixed_sized_edge_eq.h`, `base_fixed_sized_edge_ineq.h` - base classes for constraint edges
    (`computeEq()` / `computeIneq()` fill `_eq` / `_ineq`, `g(x) <= 0`).
  - `vertex_lagrange_multiplier.h`, `linear_solver_eigen_{lu,qr}.h`, `solver_eigen_{lu,qr}.hpp`
    (the KKT systems are indefinite, so LU/QR instead of Cholesky), `termination_creteria.h`.
- `example/example.cpp` - QP: `min (x-2)^2+(y-9)^2+(z-50)^2` s.t. `y+z=3, x+y=2.5, x<=1, y<=4, z<=5`
  -> `(1, 1.5, 1.5)`. Args: `iterations solverType a b c x0 y0 z0`.
- `example/example_2.cpp` - `min 0.5|x-1|^2` s.t. `x1^2+x2^2=1, 4x1^2+0.25x2^2<=1` -> `(0.4472, 0.8944)`.
  Args: `x0 y0 solverType iterations`; built-in start `(1,-2)` is infeasible for the barrier.
- `example/example_3.cpp` - nonlinear equality-only problem -> `(0, 0)`. Args: `x0 y0 solverType iterations`.
- `example/include/*_vertices_edges.h` - vertices, cost edges and constraint edges for each example.
- `CMakeLists.txt` - builds `example`, `example_2`, `example_3`; `-DUSE_BIPM=ON` selects BIPM, OFF (the default
  in CMake, despite the README) selects AL. Links `g2o::core g2o::stuff g2o::solver_cholmod`, `fmt`, OpenMP.
- `docker/Dockerfile`, `docker/startup.sh` - upstream (kept untouched).

## Build (native)

g2o must be installed with one patch: in `g2o/core/sparse_optimizer.h` make
`void update(const double* update);` virtual. Then:

```bash
cmake -S . -B build -DUSE_BIPM=ON && cmake --build build -j && ./build/example
```

## Docker

- Upstream `docker/Dockerfile` (Ubuntu 22.04 + unpinned g2o master) is broken: current g2o finds CHOLMOD only
  via `CHOLMODConfig.cmake`, which 22.04's SuiteSparse 5.10 lacks, so `g2o::solver_cholmod` is not built and this
  project fails at CMake generate. Its `startup.sh` also re-clones the repo and opens a shell.
- `docker/Dockerfile.demo` (replication): Ubuntu 24.04, g2o pinned to `502c4077` (master as of 2026-03-14) with the
  `virtual update` patch, the local checkout built twice (`build_bipm`, `build_al`). CPU only.
- `docker/run_demo.sh` (default CMD): runs the three examples with both solvers (Gauss-Newton, feasible starts),
  checks against reference optima (tol 1e-2), prints `[demo] RESULT: PASS|FAIL`; plus informational runs from the
  examples' own default/usage starts. Env `DEMO_TOL`, `DEMO_VERBOSE=1`.

```bash
docker build -t osrr/snt-arg__bipm_g2o:demo -f docker/Dockerfile.demo .
docker run --rm --name osrr_bipm -e NVIDIA_VISIBLE_DEVICES=void osrr/snt-arg__bipm_g2o:demo
```

## Known issues

- Every example exits with SIGSEGV after printing the result: vertices/edges are owned by `std::shared_ptr` and
  also deleted by g2o's `HyperGraph::clear()` in the optimizer destructor (double free).
- BIPM on `example_2` from `(-0.2, 0)` (the start in the example's usage line) stalls at `(-0.474, 0.633)`, which
  violates the equality; from the built-in `(1,-2)` (infeasible) it does not move. LM/Dogleg variants are less
  reliable than Gauss-Newton.
