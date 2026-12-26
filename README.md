# MoonTraj

A reproducible trajectory-quality evaluation toolkit under active development for the MoonBit December Hackathon. The initial implementation is a pure MoonBit library with a runnable synthetic example. It evaluates timestamped poses (TUM RGB-D format) without Python, NumPy or external numerical dependencies.

## Why?

Robotics and SLAM experiments need comparable evaluation protocols. Raw error alone can conceal missing estimates or duplicate timestamps. MoonTraj makes associations and coverage explicit, separates metres from degrees, and makes per-experiment output machine readable. It complements general camera-geometry libraries rather than implementing another camera model or SLAM system.

## Current capabilities

- Strict parser for `timestamp tx ty tz qx qy qz qw` text (seconds, metres, quaternion x/y/z/w); comments and whitespace allowed. Rejects misordered times, invalid/nonfinite data, and zero quaternions. Normalizes nonzero quaternions.
- Deterministic ordered one-to-one association, with a nonnegative absolute timestamp tolerance and an offset applied to the estimate. O(n+m) matching, never reuses a pose. Maximizes cardinality among ordered matches; does not minimize total timestamp differences. Inputs must be strictly ordered.
- Coverage of reference and estimate; mean, median, RMSE and maximum of absolute timestamp, translation and rotation errors.
- Quaternion sign-invariant small-angle-safe angular error.
- Explicit no-match and overflow errors.
- JSON for downstream scripts.

**Same frame and scale are required.** Initial absolute translation error intentionally has no alignment. Do not compare it against standard aligned ATE without aligning trajectories independently.

## Run

Install MoonBit from <https://www.moonbitlang.com/download/> (tested on compiler 1.0.0-rc3, Windows x64).

```sh
moon fmt --check
moon check --deny-warn --target wasm-gc
moon build --target wasm-gc
moon test --deny-warn --target wasm-gc
moon run cmd/demo --target wasm-gc
# The same commands also work with --target js (requires Node.js).
```

The cross-platform CI template pins compiler 1.0.0-rc3+59b6157b9. Locally all five tests, builds, and demo executions passed for both Wasm-GC and JS on Windows. The native backend type-checks, but the local system lacks a C compiler, so native builds will be validated later. Remote CI has not yet been run.

The example uses synthetic trajectories, not real experimental data. It emits a JSON summary; it is not yet a general file-reading CLI.

## Planned scope and acceptance roadmap

1. Initial milestone: parser, association, explicit coverage and absolute error library with analytic regression tests and reproducible demo.
2. Post-entry development: add native/Node-backed file-reading CLI with arguments for offset/tolerance, meaningful exit status and optional per-match CSV output; document Linux and Windows runs.
3. Implement SE(3) relative pose error for configurable fixed matched steps, using quaternion relative transforms and with careful conventions. Compare analytic and independently computed examples, including nonzero rotations and global frame invariance.
4. Add optional rigid (not scale-changing) alignment for conventional aligned ATE, only if degeneracy handling, independent reference comparisons, and numerical error tolerances are verified. Clearly label aligned and unaligned modes.
5. Additional negative tests, real-format public dataset or synthetic larger benchmarks, public reproducible test logs and CI. Prepare a concise user walkthrough with mathematical definitions.

The repository will retain real iterative development history; no completed features are implied by this roadmap.

## References

- Sturm et al., *A Benchmark for the Evaluation of RGB-D SLAM Systems*, IROS 2012: <https://cvg.cit.tum.de/_media/spezial/bib/sturm12iros.pdf>.
- TUM benchmark public data format and evaluation documentation: <https://cvg.cit.tum.de/data/datasets/rgbd-dataset>.
- MoonBit official documentation: <https://docs.moonbitlang.com/>.

Implementation is original, using standard public mathematics and synthetic examples only. No private research source or experimental data is included. AI-assisted development is disclosed; tests and reviewer feedback will be recorded, and maintainers/participants should understand and take responsibility for what they submit.

MIT license.
