# SimSerpent

## Installation

Follow these instructions to install an editable local copy of SimSerpent.

First, clone this repository. If you are not already in a python [`venv`](https://docs.python.org/3/library/venv.html) make one and actiavte it by running the following in this repository's root:
```
python -m venv .venv
source .venv/bin/activate
```
Then install SimSerpent and all its dependencies by running
```
pip install -e .
```
That's it! To test your installation, you can run the `example_experiment.py` in the `example` directory.

## Documentation

Documentation generated with [`pdoc3`](https://pdoc3.github.io/pdoc/) is available on INSERT LINK TO GITHUB PAGES.

## Configuration parameters

The most central classes in SimSerpent take in parameters in dictionaries. The parameters in these dictionaries are listed below.

### `snake_description`

| Parameter         | Datatype                 | Description                                                                                                    |
| ----------------- | ------------------------ | -------------------------------------------------------------------------------------------------------------- |
| `n_links`         | `int`                    | Number of links composing the snake robot                                                                      |
| `link_mass_kg`    | `float`                  | Mass of each individual link in kilograms                                                                      |
| `link_length_m`   | `float`                  | Distance between consecutive joint centers in meters                                                           |
| `link_radius_m`   | `float`                  | Radius of capsule-shaped links in meters                                                                       |
| `initial_pose`    | `list[float]`            | Initial pose of snake robot, described by a configuration vector. Coordinates in meters and angles in radians. |
| `max_torque_nm`   | `float`                  | Maximum actuator torque per joint in newton-meters                                                             |
| `friction`        | `float` or `list[float]` | Contact friction coefficient                                                                                   |
| `joint_range_deg` | `float`                  | Maximum joint range in degrees                                                                                 |
| `joint_damping`   | `float`                  | Damping coefficient for joints                                                                                 |
| `joint_armature`  | `float`                  | Joint armature inertia                                                                                         |
| `solref`          | `list[float]`            | MuJoCo contact solver reference parameters                                                                     |
| `solimp`          | `list[float]`            | MuJoCo contact solver impedance parameters                                                                     |
| `color`           | `list[float]`            | RGBA color of the snake robot                                                                                  |

---

### `obstacles_description`

| Parameter   | Datatype     | Description                                                                            |
| ----------- | ------------ | -------------------------------------------------------------------------------------- |
| `default`   | `dict`       | Default parameter values applied to obstacles where no other value is provided         |
| `obstacles` | `list[dict]` | List of individual obstacles. Each obstacle is described by a dictionary of parameters |

The parameters referred to above are defined as follows:

| Parameter  | Datatype                 | Description                                                             |
| ---------- | ------------------------ | ----------------------------------------------------------------------- |
| `name`     | `str`                    | Unique name of the obstacle body (default value cannot be specified)    |
| `type`     | `str`                    | Obstacle geometry type                                                  |
| `position` | `list[float]`            | World position of the obstacle base (default value cannot be specified) |
| `mobility` | `str`                    | Obstacle mobility type (`"immobile"`, `"simulated"` or `"forced"`)      |
| `mass`     | `float`                  | Obstacle mass in kilograms                                              |
| `radius`   | `float`                  | Obstacle radius in meters                                               |
| `height`   | `float`                  | Obstacle height in meters                                               |
| `friction` | `float` or `list[float]` | Contact friction coefficients                                           |
| `solref`   | `list[float]`            | MuJoCo contact solver reference parameters                              |
| `solimp`   | `list[float]`            | MuJoCo contact solver impedance parameters                              |
| `color`    | `list[float]`            | RGBA color of the obstacle                                              |

---

### `path_description`

| Parameter  | Datatype     | Description                                            |
| ---------- | ------------ | ------------------------------------------------------ |
| `contacts` | `list[dict]` | Ordered list of dictionaries describing contact points |

Each contact point is described by the following parameters:

| Parameter | Datatype      | Description                                    |
| --------- | ------------- | ---------------------------------------------- |
| `point`   | `list[float]` | 2D world coordinates of the contact point      |
| `normal`  | `list[float]` | 2D contact normal pointing away from obstacle  |
| `side`    | `str`         | Contact side relative to path (`"l"` or `"r"`) |

---

### `simulator_config`

| Parameter         | Datatype                 | Description                                                                        |
| ----------------- | ------------------------ | ---------------------------------------------------------------------------------- |
| `integrator_type` | `str`                    | MuJoCo integrator type (e.g., `"RK4"`, `"Euler"`)                                  |
| `timestep`        | `float`                  | Simulation timestep in seconds                                                     |
| `floor_friction`  | `float` or `list[float]` | Floor contact friction coefficients                                                |
| `headless`        | `bool`                   | If `True`, the simulation will not be rendered and will finish as fast as possible |
| `curve_color`     | `list[float]`            | RGBA color of the displayed curve                                                  |
| `visual_options`  | `dict`                   | Visual options for simulation rendering                                            |

`visual_options` has the following parameters:

| Parameter             | Datatype | Description                                        |
| --------------------- | -------- | -------------------------------------------------- |
| `show_contact_points` | `bool`   | Whether to show contact points                     |
| `show_contact_force`  | `bool`   | Whether to show contact force                      |
| `show_actuators`      | `bool`   | Whether to show actuators                          |
| `show_joints`         | `bool`   | Whether to show joints                             |
| `show_center_of_mass` | `bool`   | Whether to show center of mass of simulated bodies |

## Development

Try to add new functionality in a way respecting the modular structure of the framework. Distinguish between private and public members with leading underscores, and always write docstrings and type hints when you can. Docstrings should follow the (very simple) [Google style](https://google.github.io/styleguide/pyguide.html#38-comments-and-docstrings).

Remember to update the list of dependencies and increment the version number in `pyproject.toml`. Also update the documentation in `docs` (It literally takes less than five minutes using [`pdoc3`](https://pdoc3.github.io/pdoc/)).