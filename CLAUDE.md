# CLAUDE.md

## What this is
libmix4sam ("Mixtures for Smoothing and Mapping") extends GTSAM with Gaussian-mixture
noise models for robust least-squares optimisation, accompanying Pfeifer, Lange and
Protzel, "Advancing Mixture Models for Least Squares Optimization", RA-L 6(2), 2021.
It provides the mixture noise models MaxMix, SumMix and the paper's MaxSumMix
(`libmix4sam/robust/NoiseModelNew.{h,cpp}`) and registration factors for 2D point-set
registration and radar Doppler ego-motion (`libmix4sam/registration/`).

## Build
GTSAM 4.2a9 must be built with the preload file `gtsamConfig.cmake`
(`cmake -C gtsamConfig.cmake ...`: Release, no TBB, Eigen unsupported on, Python wrapper on).
Then build libmix4sam with CMake against either a GTSAM build dir
(`-DGTSAM_BUILD_DIR=...`, default), an install dir (`-DUSE_LOCAL_GTSAM_INSTALL=ON`), or a
system install (`-DUSE_LOCAL_GTSAM_BUILD=OFF -DUSE_LOCAL_GTSAM_INSTALL=OFF`).
Options: `LIBMIX4SAM_BUILD_PYTHON_WRAP`, `LIBMIX4SAM_BUILD_MATLAB_WRAP` (needs MATLAB),
`LIBMIX4SAM_BUILD_EXAMPLES`. `make python-install` installs the pybind11 wrapper.

## Run
- C++: `build/examples/testPsr2DFactor` (2D point-set registration, 4 points, GMM of the fixed set, MaxSumMix).
- Python: `python/examples/testPsr2DFactor.py` (same example, needs the `gtsam` and `libmix4sam` Python modules).
- MATLAB: `matlab/libmix4sam/tests/testPsr2DFactor.m` and the paper's experiment code in
  `matlab/+libmix4sam/+registration/` (`genPsr2DProblem`, `runPsr2DExperiment`, radar variants);
  these need MATLAB + the GTSAM MATLAB toolbox (mex) and the Parallel Computing Toolbox (`parfor`, `gcp`).

## Architecture
- `libmix4sam/robust/NoiseModelNew.*`: `MixComponent`, `Mixture`, `MixtureClustered`, noise models `noiseModelNew::{MaxMix, SumMix, MaxSumMix}` (derived from `gtsam::noiseModel::Base`).
- `libmix4sam/registration/PsrFactor.*`: `PsrFactor1` point-set registration prior factor (`Psr2DPriorFactor` = Pose2/Point2).
- `libmix4sam/registration/RadarDopplerFactor.*`: radar Doppler velocity factors.
- `libmix4sam.i`: interface for GTSAM's `wrap` (Python via pybind11, MATLAB via mex).
- `python/`: wrapper templates and example; `matlab/`: experiment scripts, statistics, plotting.

## Docker (replication)
- `Dockerfile`: Ubuntu 22.04, GTSAM 4.2a9 (built with `gtsamConfig.cmake`, MATLAB toolbox off, `-j3`) installed to `/usr/local`, then libmix4sam (Python wrapper + example, no MATLAB wrapper). Runs as non-root user `demo`.
- `docker/run_demo.sh` (default CMD): runs the C++ and Python examples and checks the estimate against the ground truth Pose2(0.25, -0.25, 0.18), then `docker/psr2d_montecarlo.py`, a simplified Python port of the paper's MATLAB 2D point-set registration Monte Carlo comparing MaxMix / SumMix / MaxSumMix (RMSE, convergence rate, iterations, mean NEES). Prints `[demo] RESULT: PASS|FAIL`.
- Env: `DEMO_MC_RUNS` (default 50), `DEMO_SEED` (123), `DEMO_OUTPUT_DIR` (default: temp dir).

```
docker build -t osrr/tuc-proaut__libmix4sam:demo .
docker run --rm osrr/tuc-proaut__libmix4sam:demo
```
