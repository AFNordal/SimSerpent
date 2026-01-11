from typing import Callable
import numpy as np
import mujoco as mj
from .generate_sim_world import generate_mjcf
from mujoco.glfw import glfw
from time import time
from ..control.path.curve import Curve


class Simulator:
    """Snake robot simulator using MuJoCo."""

    def __init__(
        self,
        simulator_config: dict,
        snake_description: dict,
        obstacles_description: dict,
    ):
        """
        Args:
            simulator_config (dict): Configuration for the simulator.
            snake_description (dict): Description of the snake robot.
            obstacles_description (dict): Description of obstacles.
        """
        self._headless = simulator_config.get("headless", False)

        self.dt = simulator_config.get("timestep")
        self._curve_color = simulator_config.get("curve_color", [1, 0, 1, 1])

        self.n_links = snake_description.get("n_links")

        mjcf_xml_str = generate_mjcf(snake_description, obstacles_description, simulator_config)
        self._mjmodel = mj.MjModel.from_xml_string(mjcf_xml_str)
        self._mjdata = mj.MjData(self._mjmodel)

        initial_snake_pose = snake_description.get("initial_pose")
        if initial_snake_pose is not None:
            freejoint_id = mj.mj_name2id(self._mjmodel, mj.mjtObj.mjOBJ_JOINT, "snake_freejoint")
            freejoint_index = self._mjmodel.jnt_qposadr[freejoint_id]
            self._mjdata.qpos[freejoint_index : freejoint_index + 2] = initial_snake_pose[:2]
            self._mjdata.qpos[freejoint_index + 3 : freejoint_index + 7] = [
                np.cos(initial_snake_pose[2] / 2),
                0,
                0,
                np.sin(initial_snake_pose[2] / 2),
            ]

            joint0_id = mj.mj_name2id(self._mjmodel, mj.mjtObj.mjOBJ_JOINT, "joint_0")
            joint0_index = self._mjmodel.jnt_qposadr[joint0_id]
            self._mjdata.qpos[joint0_index : joint0_index + self.n_links - 1] = initial_snake_pose[3:]

        if not self._headless:
            self._camera = mj.MjvCamera()
            if not glfw.init():
                raise RuntimeError("Could not initialize GLFW.")
            self._window = glfw.create_window(1200, 900, "Simplified Snake Simulation", None, None)
            if not self._window:
                glfw.terminate()
                raise RuntimeError("Could not create GLFW window.")
            glfw.make_context_current(self._window)
            glfw.swap_interval(1)

            mj.mjv_defaultCamera(self._camera)

        if not self._headless:
            self._sim_options = mj.MjvOption()
            mj.mjv_defaultOption(self._sim_options)
            try:
                self._sim_scene = mj.MjvScene(self._mjmodel, maxgeom=10000)
                self._sim_context = mj.MjrContext(self._mjmodel, mj.mjtFontScale.mjFONTSCALE_150.value)
            except Exception as e:
                glfw.terminate()
                raise e

        if not self._headless:
            visual_options = simulator_config.get("visual_options", {})
            self._set_visual_options(visual_options)
            self._input_handler = _InputHandler(
                self._mjmodel,
                self._mjdata,
                self._camera,
                self._sim_scene,
                self.request_close,
            )
            glfw.set_key_callback(self._window, self._input_handler.keyboard_callback)
            glfw.set_cursor_pos_callback(self._window, self._input_handler.mouse_move_callback)
            glfw.set_mouse_button_callback(self._window, self._input_handler.mouse_button_callback)
            glfw.set_scroll_callback(self._window, self._input_handler.scroll_callback)

            self._camera.azimuth = 90
            self._camera.elevation = -45
            self._camera.distance = 2.5
            self._camera.lookat = np.array([0.5, 0.1, 0.0])

        assert (
            self._mjmodel.opt.disableflags & mj.mjtDisableBit.mjDSBL_CONTACT
        ) == 0, "mjDSBL_CONTACT is set."

        mj.mj_forward(self._mjmodel, self._mjdata)
        self._prev_frame_time = -1
        self._prev_frame_simtime = -1

        self._display_curve = None

    def step(self, torques: np.ndarray = None, iterations: int = 1, framerate: float = 15.0) -> None:
        """
        Advance the simulation by one or more steps.

        Args:
            torques (np.ndarray, optional): Torques to apply to joints.
            iterations (int): Number of simulation steps to perform.
            framerate (float): Framerate for rendering (does nothing in headless mode).
        """
        if torques is None:
            torques = np.zeros(self._mjmodel.nu)
        assert torques.shape == (
            self._mjmodel.nu,
        ), f"Torque array shape {torques.shape} does not match number of actuators {self._mjmodel.nu}."
        self._mjdata.ctrl[:] = torques
        for _ in range(iterations):
            if not self._headless:
                glfw.poll_events()
            mj.mj_step(self._mjmodel, self._mjdata)
            if (not self._headless) and (self._mjdata.time - self._prev_frame_simtime >= 1.0 / framerate):
                while self._mjdata.time - self._prev_frame_simtime > time() - self._prev_frame_time:
                    pass
                self._render()

    def get_state(self):
        """
        Get the current simulation state.

        Returns:
            mj.MjData: The MuJoCo data object containing simulation state.
        """
        return self._mjdata

    def get_joint_angles(self) -> np.ndarray:
        """
        Get the current joint angles of the snake.

        Returns:
            np.ndarray: Array of joint angles.
        """
        joint0_id = mj.mj_name2id(self._mjmodel, mj.mjtObj.mjOBJ_JOINT, "joint_0")
        joint0_index = self._mjmodel.jnt_qposadr[joint0_id]
        return self._mjdata.qpos[joint0_index : joint0_index + self.n_links - 1]

    def set_display_curve(self, curve: Curve | np.ndarray | None, sample_interval=0.1, z=0):
        """
        Set a curve to display in the simulation rendering.

        Args:
            curve (Curve | np.ndarray | None): The curve to display.
            sample_interval (float): Sampling interval for Curve objects.
            z (float): Z-coordinate for the curve.
        """
        if self._headless:
            print("WARNING: No display curve will be set, as simulator is configured as headless.")
            return
        if curve is None:
            self._display_curve = None
        elif type(curve) == Curve:
            points_2d = curve.get_render_points(sample_interval)
            self._display_curve = list(p + [z] for p in points_2d)
        elif type(curve) == np.ndarray:
            self._display_curve = curve

    def move_obstacle(self, obstacle_name: str, pos: list[float, float]):
        """
        Move a forced obstacle to a new position.

        Args:
            obstacle_name (str): Name of the obstacle.
            pos (list[float, float]): New x, y position.
        """
        body_id = mj.mj_name2id(self._mjmodel, mj.mjtObj.mjOBJ_BODY, obstacle_name)
        mocap_id = self._mjmodel.body_mocapid[body_id]
        self._mjdata.mocap_pos[mocap_id] = pos + [self._mjdata.mocap_pos[mocap_id][2]]

    def should_close(self) -> bool:
        """
        Check if the simulation window should close.

        Returns:
            bool: True if the window should close.
        """
        if self._headless:
            return False
        return glfw.window_should_close(self._window)

    def request_close(self) -> None:
        """
        Request to close the simulation window.
        """
        if self._headless:
            return
        glfw.set_window_should_close(self._window, True)

    def _text_on_screen(self, viewport: mj.MjrRect, text: str, size: int):
        mj.mjr_overlay(
            size,
            mj.mjtGridPos.mjGRID_BOTTOMLEFT,
            viewport,
            text,
            "",
            self._sim_context,
        )

    def _show_curve(self):
        for i in range(len(self._display_curve) - 1):
            p1 = self._display_curve[i]
            p2 = self._display_curve[i + 1]

            mj.mjv_initGeom(
                self._sim_scene.geoms[self._sim_scene.ngeom],
                type=mj.mjtGeom.mjGEOM_CAPSULE,
                size=[0, 0, 0],
                pos=np.zeros(3),
                mat=np.eye(3).flatten(),
                rgba=self._curve_color,
            )

            mj.mjv_connector(
                self._sim_scene.geoms[self._sim_scene.ngeom],
                mj.mjtGeom.mjGEOM_CAPSULE,
                0.01,  # width
                p1,
                p2,
            )

            self._sim_scene.ngeom += 1

    def _render(self):
        framerate = 1.0 / (time() - self._prev_frame_time)
        self._prev_frame_time = time()
        self._prev_frame_simtime = self._mjdata.time

        viewport_width, viewport_height = glfw.get_framebuffer_size(self._window)
        viewport = mj.MjrRect(0, 0, viewport_width, viewport_height)
        mj.mjv_updateScene(
            self._mjmodel,
            self._mjdata,
            self._sim_options,
            None,
            self._camera,
            mj.mjtCatBit.mjCAT_ALL.value,
            self._sim_scene,
        )
        if self._display_curve is not None:
            self._show_curve()
        mj.mjr_render(viewport, self._sim_scene, self._sim_context)
        self._text_on_screen(
            viewport,
            f"time:   {self._mjdata.time:.3f}\nfps:    {framerate:.1f}",
            50,
        )
        glfw.swap_buffers(self._window)

    def _set_visual_options(self, vis_opts: dict):
        self._sim_options.flags[mj.mjtVisFlag.mjVIS_CONTACTPOINT] = vis_opts.get(
            "show_contact_points", False
        )
        self._sim_options.flags[mj.mjtVisFlag.mjVIS_CONTACTFORCE] = vis_opts.get(
            "show_contact_force", True
        )
        self._sim_options.flags[mj.mjtVisFlag.mjVIS_ACTUATOR] = vis_opts.get(
            "show_actuators", False
        )
        self._sim_options.flags[mj.mjtVisFlag.mjVIS_JOINT] = vis_opts.get("show_joints", False)
        self._sim_options.flags[mj.mjtVisFlag.mjVIS_COM] = vis_opts.get(
            "show_center_of_mass", False
        )

        self._mjmodel.vis.scale.contactwidth = 0.01
        self._mjmodel.vis.scale.contactheight = 0.03
        self._mjmodel.vis.scale.forcewidth = 0.05
        self._mjmodel.vis.map.force = 0.03


class _InputHandler:

    def __init__(
        self,
        model: mj.MjModel,
        data: mj.MjData,
        cam: mj.MjvCamera,
        scene: mj.MjvScene,
        close_fn: Callable[[], None],
    ):
        self.model = model
        self.data = data
        self.cam = cam
        self.scene = scene
        self.close_fn = close_fn

        self.button_left = False
        self.button_middle = False
        self.button_right = False
        self.lastx = 0
        self.lasty = 0

    def keyboard_callback(self, window, key, scancode, act, mods):
        if act == glfw.PRESS:
            match key:
                case glfw.KEY_Q:
                    self.close_fn()

    def mouse_button_callback(self, window, button, act, mods):
        self.button_left = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) == glfw.PRESS
        self.button_middle = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_MIDDLE) == glfw.PRESS
        self.button_right = glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_RIGHT) == glfw.PRESS
        glfw.get_cursor_pos(window)

    def mouse_move_callback(self, window, xpos, ypos):
        dx = xpos - self.lastx
        dy = ypos - self.lasty
        self.lastx = xpos
        self.lasty = ypos
        if not (self.button_left or self.button_middle or self.button_right):
            return
        width, height = glfw.get_window_size(window)
        PRESS_LEFT_SHIFT = glfw.get_key(window, glfw.KEY_LEFT_SHIFT) == glfw.PRESS
        PRESS_RIGHT_SHIFT = glfw.get_key(window, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS
        mod_shift = PRESS_LEFT_SHIFT or PRESS_RIGHT_SHIFT
        if self.button_right:
            action = mj.mjtMouse.mjMOUSE_MOVE_H if mod_shift else mj.mjtMouse.mjMOUSE_MOVE_V
        elif self.button_left:
            action = mj.mjtMouse.mjMOUSE_ROTATE_H if mod_shift else mj.mjtMouse.mjMOUSE_ROTATE_V
        else:
            action = mj.mjtMouse.mjMOUSE_ZOOM
        mj.mjv_moveCamera(self.model, action, dx / height, dy / height, self.scene, self.cam)

    def scroll_callback(self, window, xoffset, yoffset):
        action = mj.mjtMouse.mjMOUSE_ZOOM
        mj.mjv_moveCamera(self.model, action, 0.0, -0.05 * yoffset, self.scene, self.cam)
