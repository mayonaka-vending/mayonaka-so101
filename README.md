# SO-101 motion and fault simulations

[![CI](https://github.com/mayonaka-vending/mayonaka-so101/actions/workflows/ci.yml/badge.svg)](https://github.com/mayonaka-vending/mayonaka-so101/actions/workflows/ci.yml)

Run a five-axis SO-101 arm and gripper in MuJoCo with a C/C++ controller, 58 reproducible motion and fault scenarios, and an offline verifier. The simulator handles all motor traffic. No training data, physical robot, camera or GPU is required.

[Mayonaka Vending Studio](https://mayonakavending.com) · [Follow on X](https://x.com/MayonakaVending) · [Contributing](CONTRIBUTING.md) · [Citation](CITATION.cff)

![Physical SO-101 picking up and placing a small washer](docs/media/demo.gif)

Real-arm footage (separate from the simulation scenarios below): picking up and placing a washer 6.5 mm wide and 0.9 mm thick.

## Quick start

Use a fresh clone on Linux x86-64 with Git, Python 3.11+, CA certificates and about 1 GiB free per run. From the repository root, install the build tools (C17, C++17, CMake 3.20+ and zlib). On Ubuntu 24.04 or Debian 13, run

```sh
sudo apt install build-essential cmake zlib1g-dev
```

Fetch the [17 pinned inputs](matrix/inputs.json) once (42.8 MB), then verify the cache and run all cases offline. No Python packages are installed.

```sh
python3 -B matrix/fetch.py
python3 -B matrix/fetch.py --check
python3 -B matrix/run.py --out build-results
cat build-results/summary.json
```

Expect `"passed": 58`, `"cases": 58` and `"full_matrix": true`. A pass means the stop reason, deterministic counts and event and result hashes match [expected.csv](matrix/expected.csv), the [feedback hashes](matrix/telemetry.json) match after excluding only host receive time (`rx_ns`), and simulated shutdown is confirmed.

| Physics steps | Controller ticks | Checks | Motor writes | Reads | Feedback records |
|---:|---:|---:|---:|---:|---:|
| 9,417,700 | 232,209 | 229,356 | 384,578 | 1,784,648 | 1,397,123 |

Use a new `--out` directory each time. Without it, results go to `build-matrix/run-*/results`. For a disconnected machine, copy `build-inputs/` and pass `--cache PATH` to both scripts. Only the initial fetch needs network access.

## Scenarios

| Family | Cases | What it tests |
|---|---:|---|
| `small` | 30 | Small-part pickup under different contact and joint-play settings |
| `washer` | 8 | Washer contact, grasp attempts and retention |
| `wave` | 13 | Joint motion, pose holds and motor feedback |
| `still` | 5 | Position error while holding a pose |
| `pick` | 1 | Reaching for a block, closing the gripper and checking the hold |
| `speed` | 1 | Individual and coordinated joint motion at increasing speeds |
| Faults and stops | 17 of the above | Disturbances and interruptions, including lost replies, low voltage and motor alarms |

The 58 reference runs include 44 normal finishes, 12 protective stops and two simulated user stops. Matching an expected stop or missed grasp counts as a regression pass. These cases do not measure real-world pickup success.

List the IDs or run one alarm case for a quick check.

```sh
python3 -B matrix/run.py --list
python3 -B matrix/run.py --case tele-wave-light-7-40-alarm --out ci-one
```

The [runner](matrix/run.py) builds the [controller](live_native/core/control) and [simulator](live_native/core/sim/world.cpp), compiles [26 model variants](matrix/model/variants.json) as needed and starts one process per case, in sequence. A mismatch returns a nonzero exit code. Inspect `cases.jsonl`, `build.log` and the individual case files in the output directory. CPU, compiler and math library differences can affect trajectories.

## Optional stock model check

To run the unmodified upstream arm for 100 physics steps, set `RESULTS` to `build-results` or the directory you passed to `--out`. For automatic output, use the exact `build-matrix/run-*/results` path printed by the runner. Set `INPUTS` to your cache directory.

```sh
RESULTS="$PWD/build-results"
INPUTS="$PWD/build-inputs"
cmake -S . -B build-model -DCMAKE_BUILD_TYPE=Release \
  -DSO101_MODEL_DIR="$INPUTS/robot" -DSO101_MUJOCO_DIR="$RESULTS/numeric/mujoco"
cmake --build build-model --target stock_model
ctest --test-dir build-model -R '^stock_model$' --output-on-failure
```

## Research tooling (optional)

The [saved scorer](research/benchmarks.py) summarizes earlier sorting trials separately from the matrix. The [evaluation protocol](research/EVALUATION.md) describes how to record and score new studies. Run these commands in a Git checkout.

```sh
./rd stock-5 bench saved
./rd stock-5 board
./rd stock-5 verify
```

Open `evidence/rd/stock-5/stock-matrix-v1/index.html` for the local board. The saved results show 3/3 correct assignments in the nominal profile and 0/3 in the calibrated profile. None of the six final landings was independently confirmed.

## License and credits

Original code, documentation, simulation fixtures and reference results are licensed under the [Apache License 2.0](LICENSE). The model adapts work by The Robot Studio and collaborators. See [NOTICE](NOTICE) and [third-party sources and terms](THIRD_PARTY.md).
