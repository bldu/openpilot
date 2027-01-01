# openpilot tools

## System Requirements

openpilot supports Linux alongside the [supported embedded hardware](https://github.com/commaai/openpilot#using-openpilot-in-a-car).

Most of openpilot should work natively on macOS. On Windows, you can use WSL for a nearly native Linux experience.

## Native setup on Linux and macOS

Follow these instructions for a fully managed setup experience. If you'd like to manage the dependencies yourself, just read the setup scripts in this directory.

**1. Clone openpilot**
``` bash
git clone https://github.com/commaai/openpilot.git
```

**2. Run the setup script**
``` bash
cd openpilot
tools/op.sh setup
```

**3. Activate a Python shell**
Activate a shell with the Python dependencies installed:
``` bash
source .venv/bin/activate
```

**4. Build openpilot**
``` bash
scons -u
```

## Local simulation

After building this fork, run the commands below from the repository root with the virtual environment active.
The two tools run independently. Install the optional dependency for the tool you want to use.

### Driving scenarios with MetaDrive

[`sim.py`](../sim.py) starts openpilot and MetaDrive together. The default scenario starts behind a stopped vehicle that pulls away after engagement.

```bash
uv pip install 'metadrive-simulator @ git+https://github.com/commaai/metadrive.git@minimal'
python sim.py                              # Headless, follow scenario
python sim.py --ui --scenario stop-go      # Show the openpilot UI
python sim.py --scenario cut-in --duration 60
```

Run one scenario at a time. After `Simulation bridge ready`, press `1` in the terminal to engage, `3` to cancel, or `r` to reset.
Press Ctrl+C to stop. The duration includes startup time. Use `python sim.py --help` for all scenarios and options.

### Driver monitoring with a Mac webcam

[`dms_webcam.py`](../openpilot/tools/dms_webcam.py) uses OpenCV for webcam capture and preview.
It runs openpilot's image warp and driver monitoring model on Metal through tinygrad, then applies the driver monitoring policy in demo mode.

```bash
uv pip install opencv-python
python -m openpilot.tools.dms_webcam
```

Allow camera access when macOS prompts you. If the program exits during authorization, run it again.
The default camera index is 0. Append `--camera 1` to try another camera.

Center your face in the preview and watch the face, blink, sleep and phone probabilities, awareness and alert level.
With the preview focused, press `r` to reset the policy or `q` to quit.
The demo approximates the cabin camera view and simulates vehicle state, so alert timing and detection can differ from an in-car run.

## WSL on Windows

[Windows Subsystem for Linux (WSL)](https://docs.microsoft.com/en-us/windows/wsl/about) should provide a similar experience to native Linux. [WSL 2](https://docs.microsoft.com/en-us/windows/wsl/compare-versions) specifically has been reported by several users to be a seamless experience.

Follow [these instructions](https://docs.microsoft.com/en-us/windows/wsl/install) to set up WSL. We recommend installing the `Ubuntu-24.04` distribution. Once your WSL environment is set up, follow the Linux setup instructions to finish setting up your environment. See [these instructions](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps) for running GUI apps.

**NOTE**: If you are running WSL 2 and experiencing performance issues with the UI or simulator, you may need to explicitly enable hardware acceleration by setting `GALLIUM_DRIVER=d3d12` before commands. Add `export GALLIUM_DRIVER=d3d12` to your `~/.bashrc` file to make it automatic for future sessions.

## CTF
Learn about the openpilot ecosystem and tools by playing our [CTF](/tools/CTF.md).

## Directory Structure

```
├── car_porting/        # Tools for porting new cars
├── release/            # Scripts for building openpilot releases
└── scripts/            # Miscellaneous scripts
```

Development tools such as cabana, plotjuggler, and replay live in [openpilot/tools/](/openpilot/tools/):

```
├── cabana/             # View and plot CAN messages from drives or in realtime
├── camerastream/       # Cameras stream over the network
├── joystick/           # Control your car with a joystick
├── lib/                # Libraries to support the tools and reading openpilot logs
├── plotjuggler/        # A tool to plot openpilot logs
├── replay/             # Replay drives and mock openpilot services
└── sim/                # Run openpilot in a simulator
```
