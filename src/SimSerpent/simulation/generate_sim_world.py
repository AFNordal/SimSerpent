from math import cos, sin, pi
import pathlib
from dm_control import mjcf


def generate_mjcf(
    snake_description: dict,
    obstacles_description: dict,
    simulator_config: dict,
    save_path: pathlib.Path = None,
) -> str:
    """
    Generate MJCF XML string for the snake simulation world.

    Args:
        snake_description (dict): Description of the snake robot.
        obstacles_description (dict): Description of obstacles in the world.
        simulator_config (dict): Configuration for the simulator.
        save_path (pathlib.Path, optional): Path to save the MJCF file.

    Returns:
        str: The MJCF XML string.
    """
    
    # Load relevant configuration parameters
    # Simulator configuration
    integrator_type = simulator_config.get("integrator_type", "RK4")
    timestep = simulator_config.get("timestep")
    floor_friction = simulator_config.get("floor_friction")
    if not hasattr(floor_friction, "__iter__"):
        floor_friction = [floor_friction]

    # Snake parameters
    joint_range_deg = snake_description.get("joint_range_deg")
    joint_range_deg = [-joint_range_deg, joint_range_deg]
    joint_damping = snake_description.get("joint_damping")
    joint_armature = snake_description.get("joint_armature")
    link_radius_m = snake_description.get("link_radius_m")
    link_length_m = snake_description.get("link_length_m")
    snake_friction = snake_description.get("friction")
    if not hasattr(snake_friction, "__iter__"):
        snake_friction = [snake_friction]
    link_mass_kg = snake_description.get("link_mass_kg")
    n_links = snake_description.get("n_links")
    max_torque_nm = snake_description.get("max_torque_nm")
    max_torque_nm = [-max_torque_nm, max_torque_nm]
    snake_solref = snake_description.get("solref", [0.02, 2.0])
    snake_solimp = snake_description.get("solimp", [0.9, 0.98, 0.001, 0.5, 2.0])
    snake_color = snake_description.get("color", [0, 0.2, 1, 1])
    tounge_elem_length = link_radius_m / 2.5
    tounge_radius = link_radius_m / 7
    tounge_split_angle = pi / 6

    # Obstacle parameters
    default_obstacle_parameters = obstacles_description.get("default", {})
    default_obstacle_friction = default_obstacle_parameters.get("friction")
    if not hasattr(default_obstacle_friction, "__iter__"):
        default_obstacle_friction = [default_obstacle_friction]
    default_obstacle_solref = default_obstacle_parameters.get("solref", [0.02, 2.0])
    default_obstacle_solimp = default_obstacle_parameters.get(
        "solimp", [0.9, 0.98, 0.001, 0.5, 2.0]
    )
    default_obstacle_mobility = default_obstacle_parameters.get("mobility")
    default_obstacle_mass = default_obstacle_parameters.get("mass")
    default_obstacle_radius = default_obstacle_parameters.get("radius")
    default_obstacle_height = default_obstacle_parameters.get("height")
    default_obstacle_type = default_obstacle_parameters.get("type")
    default_obstacle_color = default_obstacle_parameters.get("color", [0, 0, 1, 1])

    # Create root of MJCF file
    mujoco = mjcf.RootElement(model="simulator_model")
    option = mujoco.option
    option.integrator = integrator_type
    option.timestep = timestep
    option.gravity = [0, 0, -9.80665]
    option.flag.contact = "enable"

    # Create default snake components
    mujoco.default.add("default", dclass="snake")
    # Joint
    d_snake_joint = mujoco.default.default["snake"].joint
    d_snake_joint.type = "hinge"
    d_snake_joint.axis = [0, 0, 1]
    d_snake_joint.range = joint_range_deg
    d_snake_joint.limited = True
    d_snake_joint.damping = joint_damping
    d_snake_joint.armature = joint_armature
    # Geom
    d_snake_geom = mujoco.default.default["snake"].geom
    d_snake_geom.type = "capsule"
    d_snake_geom.size = [link_radius_m, link_length_m / 2.0]
    d_snake_geom.rgba = snake_color
    d_snake_geom.friction = snake_friction
    d_snake_geom.condim = 1 if snake_friction == 0 else 3
    d_snake_geom.mass = link_mass_kg
    d_snake_geom.pos = [link_length_m / 2.0, 0, 0]
    d_snake_geom.zaxis = [1, 0, 0]
    d_snake_geom.solref = snake_solref
    d_snake_geom.solimp = snake_solimp
    # Actuator
    d_snake_actuator = mujoco.default.default["snake"].motor
    d_snake_actuator.ctrlrange = max_torque_nm
    d_snake_actuator.ctrllimited = True
    d_snake_actuator.forcerange = max_torque_nm
    d_snake_actuator.forcelimited = True
    # Tounge geom
    mujoco.default.add("default", dclass="tounge")
    d_tounge_geom = mujoco.default.default["tounge"].geom
    d_tounge_geom.type = "capsule"
    d_tounge_geom.size = [tounge_radius, tounge_elem_length / 2]
    d_tounge_geom.rgba = [1, 0.3, 0.5, 1]
    d_tounge_geom.mass = 0
    d_tounge_geom.contype = 0
    d_tounge_geom.conaffinity = 0

    # Create default obstacle
    mujoco.default.add("default", dclass="obstacle")
    d_obstacle_geom = mujoco.default.default["obstacle"].geom
    d_obstacle_geom.zaxis = [0, 0, 1]
    d_obstacle_geom.pos = [0, 0, 0]

    worldbody = mujoco.worldbody
    _add_graphics_assets(mujoco.asset, mujoco.worldbody)

    _add_snake_bodies(
        worldbody=worldbody,
        n_links=n_links,
        link_radius_m=link_radius_m,
        link_length_m=link_length_m,
        tounge_elem_length=tounge_elem_length,
        tounge_split_angle=tounge_split_angle,
    )

    _add_snake_actuators(mujoco.actuator, n_links)

    floor_size = max(10, link_length_m * n_links)
    _add_floor(worldbody, floor_friction, floor_size)

    # Add obstacles
    for i, obstacle_description in enumerate(obstacles_description.get("obstacles")):
        match obstacle_description.get("type", default_obstacle_type):
            case "cylinder":
                name = obstacle_description.get("name", f"obstacle_{i}")
                position = obstacle_description.get("position")
                height = obstacle_description.get("height", default_obstacle_height)
                radius = obstacle_description.get("radius", default_obstacle_radius)
                body = worldbody.add("body", pos=position + [height / 2.0], name=name)
                body.add(
                    "geom",
                    dclass="obstacle",
                    name=f"{name}_geom",
                    type="cylinder",
                    size=[radius, height / 2.0],
                    rgba=obstacle_description.get("color", default_obstacle_color),
                    solref=obstacle_description.get("solref", default_obstacle_solref),
                    solimp=obstacle_description.get("solimp", default_obstacle_solimp),
                    friction=obstacle_description.get("friction", default_obstacle_friction),
                    mass=obstacle_description.get("mass", default_obstacle_mass),
                )
            # New obstacle geometries are implemented here
            case _:
                raise NotImplementedError(
                    f"Obstacle type '{obstacle_description.get('type')}' not implemented."
                )
        mobility = obstacle_description.get("mobility", default_obstacle_mobility)
        match mobility:
            case "immobile":
                pass
            case "simulated":
                body.add("freejoint", name=f"{name}_freejoint")
            case "forced":
                body.mocap = True
            case _:
                raise ValueError(f"'{mobility}' is not an allowed value for obstacle mobility.")

    # Generate MJCF
    model_xml = mujoco.to_xml_string()
    if save_path is not None:
        with open(save_path, "w") as fh:
            fh.write(model_xml)
        print(f"Saved MJCF model to '{save_path}'.")

    # Return MJCF as XML string
    return model_xml


def _add_floor(worldbody, friction: float, size: float):
    worldbody.add(
        "geom",
        conaffinity=1,
        condim=1 if friction == 0 else 3,
        material="MatPlane",
        name="floor",
        pos=[0, 0, 0],
        rgba=[0.8, 0.9, 0.8, 1],
        size=[size, size, 0.1],
        type="plane",
        zaxis=[0, 0, 1],
        friction=friction,
    )


def _add_snake_bodies(
    worldbody,
    n_links: int,
    link_radius_m: float,
    link_length_m: float,
    tounge_elem_length: float,
    tounge_split_angle: float,
) -> list:
    links = []
    prev = None
    for i in range(n_links):
        if i == 0:
            pos = [0,0,link_radius_m]
            body = worldbody.add(
                "body",
                name=f"snake_body_{i}",
                pos=pos,
            )
            body.add("freejoint", name="snake_freejoint")
        else:
            pos = [link_length_m, 0, 0]
            body = prev.add(
                "body",
                name=f"snake_body_{i}",
                pos=pos,
            )
            body.add("joint", dclass="snake", name=f"joint_{i-1}")

        body.add("geom", dclass="snake", name=f"snake_geom_{i}")

        if i == n_links - 1:
            body.add(
                "geom",
                dclass="tounge",
                name=f"tounge_geom_0",
                pos=[link_length_m + link_radius_m + tounge_elem_length / 2, 0, 0],
                zaxis=[1, 0, 0],
            )
            body.add(
                "geom",
                dclass="tounge",
                name=f"tounge_geom_1",
                pos=[
                    link_length_m
                    + link_radius_m
                    + tounge_elem_length
                    + tounge_elem_length / 2 * cos(tounge_split_angle),
                    tounge_elem_length / 2 * sin(tounge_split_angle),
                    0,
                ],
                zaxis=[cos(tounge_split_angle), sin(tounge_split_angle), 0],
            )
            body.add(
                "geom",
                dclass="tounge",
                name=f"tounge_geom_2",
                pos=[
                    link_length_m
                    + link_radius_m
                    + tounge_elem_length
                    + tounge_elem_length / 2 * cos(tounge_split_angle),
                    -tounge_elem_length / 2 * sin(tounge_split_angle),
                    0,
                ],
                zaxis=[cos(tounge_split_angle), -sin(tounge_split_angle), 0],
            )

        links.append(body)
        prev = body
    return links


def _add_snake_actuators(actuator_root, n_links: int):
    # Create torque motors under the actuator container
    for i in range(0, n_links-1):
        actuator_root.add(
            "motor",
            dclass="snake",
            name=f"torque_motor_{i}",
            joint=f"joint_{i}",
        )


def _add_graphics_assets(asset, worldbody):
    asset.add(
        "texture",
        name="sky",
        builtin="gradient",
        height=100,
        rgb1=[1, 1, 1],
        rgb2=[0, 0, 0],
        type="skybox",
        width=100,
    )
    asset.add(
        "texture",
        name="texplane",
        builtin="checker",
        height=100,
        rgb1=[0, 0, 0],
        rgb2=[0.8, 0.8, 0.8],
        type="2d",
        width=100,
    )
    asset.add(
        "material",
        name="MatPlane",
        reflectance=0.5,
        shininess=1,
        specular=1,
        texrepeat=[60, 60],
        texture="texplane",
    )
    worldbody.add(
        "light",
        name="light",
        cutoff=100,
        diffuse=[1, 1, 1],
        dir=[0, 0, -1.3],
        directional=True,
        exponent=1,
        pos=[0, 0, 1.3],
        specular=[0.1, 0.1, 0.1],
    )
