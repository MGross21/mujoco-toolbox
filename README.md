<h1 align="center">
<img src="https://raw.githubusercontent.com/MGross21/mujoco-toolbox/main/assets/images/mjtb_logo_transparent.png" width="400">
</h1><br>

<div align="center">
    <!-- Row 1: Package info -->
    <img src="https://img.shields.io/badge/python-3.11%20|%203.12%20|%203.13%20|%203.14%20|%203.15-6e8aff" alt="Python">
    <img src="https://img.shields.io/github/license/MGross21/mujoco-toolbox?color=6e8aff" alt="License">
    <a href="https://pypi.org/project/mujoco-toolbox/">
        <img alt="Downloads"
             src="https://img.shields.io/pepy/dt/mujoco-toolbox?color=6e8aff&label=downloads">
    </a>
</div>

<div align="center">
    <!-- Row 2: Build/CI status -->
    <img src="https://github.com/MGross21/mujoco-toolbox/actions/workflows/ci.yml/badge.svg" alt="Build">
    <a href="https://github.com/MGross21/mujoco-toolbox/actions/workflows/publish.yml">
        <img src="https://github.com/MGross21/mujoco-toolbox/actions/workflows/publish.yml/badge.svg" alt="PyPI">
    </a>
    <a href="https://mgross21.github.io/mujoco-toolbox/">
        <img src="https://github.com/MGross21/mujoco-toolbox/actions/workflows/docs.yml/badge.svg" alt="Docs">
    </a>
</div><br>

Simulate, record and control MuJoCo models in a few lines of Python.

> The API may change before 1.0. Check the [release notes](https://github.com/MGross21/mujoco-toolbox/releases) when upgrading.

## Install

```bash
pip install mujoco-toolbox
```

## Quick Start

```python
import mujoco_toolbox as mjtb

sim = mjtb.Simulation("robot.xml", controller=mjtb.sin(amplitude=0.5))
rec = sim.run(5, render=True)

rec.save("robot.mp4")
rec.data["qpos"]  # (captures, nq)
```

## Features

- Load and merge MJCF and URDF models
- Record any simulation data, with video or GIF export
- Use built-in controllers or your own function
- Mirror a real robot in a live viewer
- Run parameter sweeps in parallel

<img src="https://raw.githubusercontent.com/MGross21/mujoco-toolbox/main/assets/images/human_in_box.png" alt="Humanoid in Box" width="300">

See the [documentation](https://mgross21.github.io/mujoco-toolbox/) for guides and the API reference.
