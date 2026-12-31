# Contributing

Use the [quick start](README.md#quick-start) to install the build tools and fetch the inputs. From a fresh checkout, build and test the native code, verifier and optional research tools.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure --no-tests=error
python3 -B -m unittest discover -s matrix -v
python3 -B -m unittest -v research.test_registry research.test_evaluation
```

The sandbox test needs Bubblewrap and user namespaces. On Ubuntu or Debian, run `sudo apt install bubblewrap` before testing. Local runs skip the sandbox test if Bubblewrap is missing. CI requires all Python and native tests to pass without skips.

Run a single alarm case first, then all 58 scenarios. Each command builds the simulator and needs a new output directory.

```sh
python3 -B matrix/run.py --case tele-wave-light-7-40-alarm --out ci-one
python3 -B matrix/run.py --out build-results
```

Keep the native and Python tests, the alarm case and the full matrix passing. Describe the change, include a regression test for a fix and report any differences in the [expected results](README.md#quick-start). Preserve the reference data when investigating a mismatch. Include your compiler, operating system and failing case IDs in bug reports. Keep build products, downloaded inputs and generated logs out of commits.
