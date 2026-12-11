# Symbolic Control of a Mobile Robot

## Overview

This project implements symbolic control of a mobile robot subject to bounded disturbances, using abstraction-based controller synthesis.

The objective is to visit either R1 or R2 exclusively, then reach R3 while avoiding R4 and remaining within the workspace.

## Features

- Robot dynamics and symbolic abstraction.
- Reachable-set overapproximation using control-specific growth bounds.
- Safety and reachability controller synthesis.
- Mission automaton and dynamic feedback controller.
- Customizable region boundaries through a browser-based interface.
- Nominal and disturbed simulations with trajectory visualization.

## Installation

Requirements: Python 3.10 or newer, NumPy and Matplotlib.

```bash
git clone https://github.com/malakelassali/Symbolic_control_robot.git
cd Symbolic_control_robot

python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[simulation]"
```

### Windows installation

```powershell
py -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e ".[simulation]"
```

### Notebook requirements

```bash
python -m pip install jupyter
python -m jupyter notebook notebooks/mission_control.ipynb
```

## Usage

### Graphical Interface

```bash
python scripts/robot_ui.py
```

The interface opens in the browser at `http://127.0.0.1:8765`.

Users can:

- Define the boundaries of R1, R2, R3 and R4.
- Set the robot's initial position and orientation.
- Configure the number of disturbed simulations.
- Compute the controller and visualize trajectories.
- Import and export region configurations and download simulation results.

### Command-Line Execution

Run the controller with the reference configuration:

```bash
python scripts/run_robot.py --show
```

Define custom regions:

```bash
python scripts/run_robot.py --interactive-zones --show
```

Load regions from a JSON configuration:

```bash
python scripts/run_robot.py --zones examples/robot_zones.json --show
```

## Project Structure

```text
Symbolic_control_robot/
├── src/symbolic_control/   # Model, abstraction and controllers
├── scripts/                # Interface, execution and visualization
├── examples/               # Examples and validation
├── notebooks/              # Interactive demonstrations
├── tests/                  # Automated tests
├── paper_experiment.py     # Full-grid reference experiment
├── pyproject.toml          # Package configuration
└── README.md
```

## Results

### Full-grid CSR reference experiment

The reported experiment used control-specific growth bounds.

| Metric | Result |
|---|---:|
| Interior cells | 300,000 |
| Symbolic commands | 15 |
| Winning initial cells | 211,248 |
| Synthesis iterations | 33 |
| Winning reference initial conditions | 3/3 |
| Selected action checks | 201 passed |

Reproduction commands:

```bash
python paper_experiment.py --check
python paper_experiment.py --entire
```

The entire-grid experiment is computationally and memory intensive.

### Optimized controller and closed-loop simulations

The operational controller uses implicit successor ranges instead of
materializing the full CSR transition graph. It accounts for possible
region memberships at boundary cells.

- Nominal recorded trajectory: 20 steps.
- 50 disturbed simulations per starting condition.
- Both mission branches (R1 and R2) demonstrated.
- All reported runs reached R3.
- R4 was avoided at the sampled states.

## Testing

```bash
python -m unittest discover -s tests -v
```

All 104 automated tests passed, covering the robot dynamics, abstraction, controller synthesis, custom regions, interface and integration.

## Limitations

Controller guarantees apply to the discrete symbolic abstraction. Floating-point enclosures are not independently numerically certified, and trajectory visualization does not establish continuous-time collision safety.

The CSR reference experiment uses single-label cells, which may not
capture every possible target-region visit at a boundary. The optimized
feedback controller accounts for these ambiguous observations.
