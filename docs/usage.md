# Usage

Load a model, run it, and save the video:

```python
import mujoco_toolbox as mjtb

mjtb.Simulation("path/to/xml").run(render=True).save("run.mp4")
```

The examples below assume this import.

## Data Capture

`run()` returns a `Recording`: capture times, `MjData` fields at `capture_rate` captures per second, and any rendered frames. Each field is an array of shape `(captures, *field_shape)`.

```python
rec = mjtb.Simulation("path/to/xml").run(5, capture_rate=100, capture={"qpos", "xpos"})
rec.time  # (500,)
rec.data["qpos"]  # (500, nq)
rec.body("arm", "xpos")  # (500, 3)
rec.clip(1, 2)  # the same recording, between 1 s and 2 s
rec.save_data("run.npz")  # np.load("run.npz")["qpos"]
```

Omit `capture` to record `mjtb.DEFAULT_CAPTURE`, or pass `capture="all"` to record every numeric field. Each run returns a new `Recording`, so runs can be compared side by side.

If a run fails, for example because the simulation becomes unstable, the `SimulationError` keeps what was captured up to then:

```python
try:
    rec = mjtb.Simulation("path/to/xml").run()
except mjtb.SimulationError as e:
    rec = e.recording
```

Press Ctrl-C to stop a run early; `run()` then returns what it captured, with a warning.

## Rendering

```python
rec = mjtb.Simulation("path/to/xml").run(5, render=True, fps=30, resolution=(640, 480), camera="top")
rec.save("run.mp4")  # or .gif, .webm, ...
rec.clip(2, 3).show()  # inline in Jupyter, otherwise in your video player
rec.frame_at(2.5)  # one frame as an (height, width, 3) array
```

Frames render on background threads while the simulation keeps stepping.

On Linux, `run()` renders through EGL when that reaches a GPU or there is no display. On laptops with two GPUs, EGL can use the discrete one. Elsewhere it uses MuJoCo's default backend. Set `MUJOCO_GL` to `glfw`, `egl` or `osmesa` before starting Python to choose the backend yourself.

## Performance

Without a `controller` or `record_when`, the steps between captures and frames run inside MuJoCo, without returning to Python. For long runs with a small timestep, a lower `capture_rate` and fewer `capture` fields save time and memory.

## Controllers

### Built-In

`sin`, `cos`, `step` and `random` each build a controller from their settings:

```python
mjtb.Simulation("path/to/xml", controller=mjtb.sin(amplitude=0.5, frequency=2)).run()
```

Signals drive every actuator unless you pick some with `actuators=[0, 2]`. A model without actuators, such as a plain URDF, needs some added first:

```python
motor = '<actuator><motor joint="elbow"/></actuator>'
mjtb.Simulation("path/to/urdf", motor, controller=mjtb.sin()).run()
```

### Custom

Any function taking `(model, data)` works; it is called once per step.

```python
import mujoco


def hold(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    data.ctrl[:] = 0.1


mjtb.Simulation("path/to/xml", controller=hold).run()
```

## Digital Twins

`launch()` opens the viewer and returns a handle. `set()` writes live `MjData` fields, thread-safely.

```python
with mjtb.Simulation("path/to/xml").launch(show_menu=False) as viewer:
    while viewer.running:  # until the window is closed (or ESC/Q)
        viewer.set(qpos=read_robot_joints())
```

See the [`MjData` field reference](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjdata).

## Settling Before a Run

`settle()` simulates until the model comes to rest and starts every later run from that state.

```python
mjtb.Simulation("path/to/xml").settle().run(render=True).save()
```

## Conditional Recording

`record_when` records data and frames only on steps where it returns `True`.

```python
rec = mjtb.Simulation("path/to/xml").run(render=True, record_when=lambda d: d.qpos[2] < 0.1)
```

## Parameter Sweeps

`sweep()` runs one copy per row on MuJoCo's batch thread pool and returns one `Recording` per copy. Keys are `MjData` state fields or `MjModel` fields (`opt.<name>` for options, except `opt.timestep`).

```python
earth, moon = mjtb.Simulation("path/to/xml").sweep({"opt.gravity": [[0, 0, -9.81], [0, 0, -1.62]]}, duration=2)
moon.data["qpos"]
```

## MuJoCo Studio

```python
mjtb.Simulation("path/to/xml").studio(hot_reload=True)  # reloads when the file changes
mjtb.Simulation("path/to/xml").studio(web=True)  # browser viewer on port 8080
```

```{warning}
The browser viewer has no authentication and listens on every network interface.
```

## File Support

### MJCF

```python
mjtb.Simulation("path/to/xml").launch()
```

<img src="https://raw.githubusercontent.com/MGross21/mujoco-toolbox/main/assets/images/ur5_vention.png" alt="UR5/Vention" width="300">

### URDF

```python
mjtb.Simulation("path/to/urdf", meshdir="path/to/mesh/files").launch()  # supports *.stl or *.obj
```

<img src="https://raw.githubusercontent.com/MGross21/mujoco-toolbox/main/assets/images/ur5_render_no_gui.png" alt="UR5" width="300">

## Merging Models

Sources are merged in order into one model that shares a single namespace: MJCF and URDF files or strings, bare elements such as `<asset>`, and `mujoco.MjSpec` objects. Settings such as `<compiler>` and `<option>` come from the first source.

```python
sim = mjtb.Simulation("scene.xml", "robot.urdf", mjtb.WORLD_ASSETS, mjtb.glovebox(), meshdir="meshes/")
sim.spec  # the merged mujoco.MjSpec, for editing; mjtb.Simulation(sim.spec) compiles it
sim.xml  # the merged model as MJCF
```

```{warning}
Names must be unique across sources; a repeated name raises `ValueError`.
```

<img src="https://raw.githubusercontent.com/MGross21/mujoco-toolbox/main/assets/images/human_in_box.png" alt="Humanoid in Box" width="300">
