# SO-101 simulations

**Simulation only. Nothing here has been tested on a powered arm yet.**

This repo runs a simulated SO-101 robot arm (five joints plus a gripper) in MuJoCo, a physics simulator. A C/C++ controller moves the simulated arm through 58 motion and fault scenarios, such as picking up small parts and handling motor alarms. Each run is checked against saved reference results. You don't need a real robot, a camera or a GPU.

Made by [Mayonaka Vending Studio](https://mayonakavending.com) · [Follow on X: @MayonakaVending](https://x.com/MayonakaVending)

![Physical SO-101 picking up a small washer](docs/media/demo.gif)

*Video of my real arm picking up a 6.5 mm washer. The code in this repo is simulation only.*

## What you need

- Linux x86-64 (tested on Ubuntu 24.04 and Debian 13)
- Git, Python 3.11 or newer, and internet for the first download
- Build tools: `sudo apt install build-essential cmake zlib1g-dev`
- About 1 GiB of free disk space per run

## Run it

Copy and paste these one at a time:

```sh
git clone https://github.com/mayonaka-vending/mayonaka-so101.git
cd mayonaka-so101
python3 -B matrix/fetch.py
python3 -B matrix/run.py --out build-results
cat build-results/summary.json
```

The first run builds the simulator, so it takes a few minutes.

## What you should see

The last lines of the run should say:

```
58/58 event, result and feedback comparisons passed
```

And `summary.json` should include:

```
"passed": 58,
"cases": 58,
"full_matrix": true,
```

A pass means each simulated run ended the same way as the saved reference, including the runs that are meant to stop on a fault. It does not measure how well a real arm would do.

If something fails, look at `build-results/build.log` and `build-results/cases.jsonl`. Use a new `--out` folder name each time you run it.

Want a quicker check first? Run one scenario:

```sh
python3 -B matrix/run.py --case tele-wave-light-7-40-alarm --out ci-one
```

## Safety

Please don't connect a real SO-101 to this code. It has no hardware support: configuring with `-DSO101_ENABLE_HARDWARE=ON` stops with an error. Nothing here has been tested on a powered arm.

## Using an AI assistant?

Point it at this README and [CONTRIBUTING.md](CONTRIBUTING.md). Ask it to run the commands above and show you `summary.json`.

## More

- [CONTRIBUTING.md](CONTRIBUTING.md): unit tests and how to contribute
- [THIRD_PARTY.md](THIRD_PARTY.md): where the models and libraries come from
- License: [Apache 2.0](LICENSE)
