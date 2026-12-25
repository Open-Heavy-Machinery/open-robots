# Contributing to open-robots

Pull requests are welcome, from people and from AI agents.

## Set up

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

If you use ROS, run `unset PYTHONPATH` before `pip install` and in every terminal: it hides the packages of the virtual environment.

`requirements.txt` pins every package by version and SHA-256. To change a version, edit `tools/update_lock.py` and run it.

## Check

Run these before a pull request. CI runs them on Ubuntu 22.04 and 24.04.

| Command | Passes when |
|---|---|
| `python -m open_robots.model mecanum4 --check` | the model matches its profile |
| `python tests/test_kinematics.py` | the one formula matches each base's own |
| `python tests/test_rollers.py` | the base follows its kinematics within 5 %, cannot move sideways with its rollers fixed, and repeats bit for bit |
| `python drive.py --vy 0.3 --seconds 2` | a window shows the base sliding to its left, then closes |

The drives are C. Their checks do not need Python:

```bash
git submodule update --init
cmake -S . -B build -DOR_WERROR=ON -DOR_ODRIVE_CROSSCHECK=ON && cmake --build build
ctest --test-dir build --output-on-failure
tests/vcan_check.sh build vcan0      # needs can-utils and a vcan0
```

The base over CAN needs the build and the virtual environment:

```bash
tests/base_check.sh build            # in memory: graded, and the same twice
tests/base_check.sh build vcan0      # on the bus, the controller in another process
```

`OR_ODRIVE_CROSSCHECK` downloads the codec that ODrive publishes and compares ours with it, message by message.

## Add or change a robot

1. **Edit the profile, not the model.** `robots/<name>/profile.json` holds the numbers; `python -m open_robots.model <name>` writes the MuJoCo model and the C header from it.
2. **Say where each number comes from.** Give its source, or mark it `estimate`.
3. **Do not loosen a tolerance to make a run pass.** Find out why it fails, or say that it does.
4. **Claim nothing stronger than the code.** What does not exist yet is marked *(planned)*.

## Pull requests

Write in English and fill in the template: what changes, the checks with their results, what is left out. If an AI agent helped, say so with an `Assisted by:` trailer. A pull request is ready for review once CI is green on its last commit.
