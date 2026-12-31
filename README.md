# SO-101 motion and fault simulations

Rebuild the stock SO-101 arm in MuJoCo and run **58 scenarios** through the C17/C++17 controller. The arm has five positioning joints and a separately driven gripper. All motor traffic goes to a simulated bus. This repository has no hardware or camera driver.

A passing case reproduces the reference behavior, including expected faults and stops. It says nothing about the success rate on a physical robot.

## Reproduce the matrix

Use a fresh Git checkout on **Linux x86-64**. The reference environment used a Ryzen 7 5700X, GCC and G++ 13.3, glibc 2.39, CMake 3.28.3, Python 3.12.3 and system zlib. Allow 1 GiB of free space per run. On Ubuntu 24.04 the build prerequisites are `build-essential cmake zlib1g-dev python3 ca-certificates git`. Python 3.11+ and CMake 3.20+ are required. No pip environment, GPU, display or robot is needed.

From the repository root, fetch the [17 pinned inputs](matrix/inputs.json) once. These total 42.8 MB. The fetcher checks each length and SHA-256 before use. It stores the files under `build-inputs/` without installing anything.

```sh
python3 -B matrix/fetch.py
```

The remaining commands work offline. Use a new output directory for each run.

```sh
python3 -B matrix/fetch.py --check
python3 -B matrix/run.py --out build-results
cat build-results/summary.json
```

The runner builds two executables, compiles each scene from source and starts a fresh simulator process per case. It runs one case at a time. The reference run took about seven minutes. Omit `--out` to create a unique directory under `build-matrix/`. To run on a disconnected machine, copy the checked input cache and pass `--cache PATH` to both scripts. The runner never fetches missing files.

Expected summary on the reference setup

| Measure | Expected |
|---|---:|
| Matching scenarios | 58 / 58 |
| Physics steps | 9,417,700 |
| Controller ticks | 232,209 |
| Checks | 229,356 |
| Motor writes | 384,578 |
| Reads | 1,784,648 |
| Feedback records | 1,397,123 |

For a quick check, list the case IDs or run a single injected motor alarm.

```sh
python3 -B matrix/run.py --list
python3 -B matrix/run.py --case tele-wave-light-7-40-alarm
```

A single case reports `full_matrix: false`. Any failed comparison returns a nonzero exit status. Inspect `cases.jsonl` for mismatched fields or errors, `build.log` for build problems and the corresponding case log and result folder for details. Numerical differences across compilers, math libraries and CPU instructions can change the trajectory. The runner uses one numeric thread, disables fast math and contraction, and selects the reference Haswell OpenBLAS kernels on AVX2/FMA hosts. Retain discrepancies for investigation.

## What the comparison checks

The matrix contains 30 `small`, 8 `washer`, 13 `wave`, 5 `still`, 1 `pick` and 1 `speed` case. There are 41 normal inputs and 17 injected disturbances or interruptions. The references include 44 normal finishes, 12 protective stops and 2 simulated user stops. These fixed regressions share starting conditions and models. They do not measure generalization to unseen surfaces.

1. [Case inputs](matrix/cases) specify starting state, task, seed, simulated readings and fault settings. The [mapping](matrix/model/cases.json) selects one of [26 variants](matrix/model/variants.json) of the editable [arm model](matrix/model/arm.xml). The [scene builder](matrix/scene.py) creates contacts, objects and backlash. The [compiler](matrix/compile.cpp) applies the light or strong dynamics and saves a temporary MuJoCo model.
2. The [driver](live_native/core/driver/main.cpp) runs the [controller](live_native/core/control), [planner](live_native/core/plan) and [manipulation logic](live_native/core/washer) against the [virtual world](live_native/core/sim/world.cpp). It receives the initial conditions and model. There are no reference trajectories to play back.
3. After the simulator exits, the [verifier](matrix/run.py) checks the exact stop reason, counters, SHA-256 of `events.bin` and `result.json` against [expected.csv](matrix/expected.csv). It requires confirmed simulated shutdown and a complete, untruncated feedback log. It hashes each decompressed servo row in order after removing only `rx_ns`, the host receive time, and compares against [reference hashes](matrix/telemetry.json). It retains failed cases.

## Other offline checks

```sh
python3 -B -m unittest discover -s matrix -v
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
/usr/bin/python3 -B -m unittest -v research.test_registry research.test_evaluation
./rd stock-5 bench saved
./rd stock-5 board
./rd stock-5 verify
```

Expect six matrix verifier tests, five native tests and fifteen research tests. One research test needs Bubblewrap and unprivileged user namespaces and skips if Bubblewrap is absent. The native loopback tests use [artificial bounds](live_native/core/control/test_profile.c). The simulations use a separate [virtual register profile](matrix/profile.c). Never install either on a device.

The [saved scorer](research/benchmarks.py) recounts earlier sorter outcomes. The nominal profile assigned 3/3 parts correctly. The calibrated profile assigned 0/3, including one missed grasp. All six final landings are unconfirmed. These separate summaries and the [study validation tests](research/EVALUATION.md) do not run the 58 simulations. The local study board uses `evidence/rd/stock-5/stock-matrix-v1/index.html`. Keep generated records private.

To test the unmodified upstream model for 100 physics steps, reuse the inputs and extracted MuJoCo files from the full run above.

```sh
cmake -S . -B build-model -DCMAKE_BUILD_TYPE=Release \
  -DSO101_MODEL_DIR="$PWD/build-inputs/robot" \
  -DSO101_MUJOCO_DIR="$PWD/build-results/numeric/mujoco"
cmake --build build-model --target stock_model
ctest --test-dir build-model -R '^stock_model$' --output-on-failure
```

## License and credits

The original software, documentation, simulation fixtures and reference results in this repository are licensed under the [Apache License, Version 2.0](LICENSE). The model adapts work by The Robot Studio and collaborators. See [NOTICE](NOTICE) and [third-party sources and terms](THIRD_PARTY.md). This is an independent simulation project.
