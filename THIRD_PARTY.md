# Sources and third-party terms

## Material in this repository

The [Apache License 2.0](LICENSE) applies to the project's original code, documentation, simulation inputs and reference results. See [NOTICE](NOTICE) for platform credit.

[Rob Knight and collaborators, Standard Open SO-100 & SO-101 Arms](https://github.com/TheRobotStudio/SO-ARM100/blob/141aea7bcac2744d92998e30268c413202a56f96/CITATION.cff) provide the platform. [The Robot Studio's simulation model](https://github.com/TheRobotStudio/SO-ARM100/tree/141aea7bcac2744d92998e30268c413202a56f96/Simulation/SO101) is used at revision `141aea7bcac2744d92998e30268c413202a56f96` under its [Apache 2.0 license](https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/141aea7bcac2744d92998e30268c413202a56f96/LICENSE).

[arm.xml](matrix/model/arm.xml) adapts the stock XML with relative paths, contact settings, an inline collision hull derived from stock mesh vertices, simulated gripper sockets, work surface and servo settings. [scene.py](matrix/scene.py) and [compile.cpp](matrix/compile.cpp) add the task geometry and alter dynamics for each case. The separate upstream smoke test uses the original XML and meshes unchanged.

The simulation includes numerical arm and camera-fit coefficients, virtual motor register values, starting states, object dimensions, seeds and fault parameters needed to reproduce the reference controller. These values are for simulation only. The reference digests and counts come from previous offline runs. The separate sorter summaries contain reduced simulation outcomes. This repository excludes device identifiers, personal paths, source calibration files, raw logs, camera recordings, design archives and compiled scenes.

## Inputs supplied separately

The [input lock](matrix/inputs.json) lists exact versions, HTTPS locations, byte lengths and SHA-256 hashes. The fetcher retrieves the following dependencies directly from their publishers. They retain their own terms.

| Input | Source and use |
|---|---|
| SO-101 geometry | The Robot Studio revision above. Thirteen STL meshes support the simulation. The original XML supports the optional stock model check. |
| MuJoCo Core 4.2.0 | [PyPI distribution](https://pypi.org/project/mujoco-core/4.2.0/). Headers and native physics engine. See `mujoco_core-4.2.0.dist-info/licenses/` including `LICENSES_THIRD_PARTY.md`. |
| NumPy 2.5.5 | [PyPI distribution](https://pypi.org/project/numpy/2.5.5/) and [license](https://numpy.org/doc/stable/license.html). Headers, random library and bundled OpenBLAS with its runtime dependencies. See `numpy-2.5.5.dist-info/licenses/` for the component notices. |
| JSON for Modern C++ 3.11.3 | [Niels Lohmann and contributors](https://github.com/nlohmann/json/tree/v3.11.3), [MIT license](https://github.com/nlohmann/json/blob/v3.11.3/LICENSE.MIT). Single header for the native simulator. |

The runner extracts native components and the wheels' license directories under the output's `numeric/` directory. Python packages are never installed. The host supplies the C and C++ libraries and toolchain, [zlib](https://zlib.net/zlib_license.html), CMake, Python and Git. [Bubblewrap](https://github.com/containers/bubblewrap) is an optional test dependency.

The source repository does not distribute these external packages or the resulting executables. Check each component's terms before redistributing a cache, native build, container or runtime image.
