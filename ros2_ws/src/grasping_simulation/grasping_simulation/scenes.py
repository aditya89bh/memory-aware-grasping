# Copyright 2026 Aditya Bhatia
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

"""
Compose simulation scenes: a gripper scene plus one shared grasp test object.

The object rests on a thin static pedestal so that its centre is at the
height of the gripper's finger pads, between the open fingers. Composed
scenes are written as MJCF files that include the gripper scene and attach
the object, so mujoco_ros2_control can load them like any other model.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import TYPE_CHECKING

from ament_index_python.packages import get_package_share_directory

if TYPE_CHECKING:
    from grasping_simulation.headless import HeadlessSimulation

PEDESTAL_RADIUS = 0.008  # m; well inside the fingers' closing envelope
# The removable support (evaluation scenes): the pedestal as a free body
# standing on the floor, which the evaluator can move away through
# mujoco_ros2_control's set_free_joint_state service, as the headless
# evaluation removes the static pedestal's collisions.
SUPPORT_BODY = 'support'
SUPPORT_JOINT = 'support_joint'
SUPPORT_MASS = 1.0  # kg: much heavier than any object, so that it stays put
# How the removable support behaves until the evaluator moves it:
#   free      a plain free body on the floor (scenario v1): it sinks about
#             0.15 mm into the floor at the start and tilts under an
#             off-centre object, which disturbs objects placed off-centre;
#   anchored  the same free body with its weight compensated
#             (gravcomp="1") and heavy joint damping, so that contact
#             forces barely move it (scenario v2). It is removed and
#             restored with the same service as the free support.
SUPPORTS = ('free', 'anchored')
# Joint damping of the anchored support, N s/m (translation) and N m s
# (rotation): a 2.5 N contact force moves it at 0.25 mm/s. Damping, unlike
# inertia, stores no energy: an armature of 1000 alone let the support
# accumulate momentum from finger contact and throw the object out of
# Franka grasps (03D v2 run, superseded), and 1e6 made the contact
# solution inaccurate. A small armature keeps the joint well conditioned.
ANCHORED_SUPPORT_DAMPING = 10000.0
ANCHORED_SUPPORT_ARMATURE = 10.0


@dataclass(frozen=True)
class GraspObject:
    """A shared test object: MJCF file and its geometry."""

    file: str  # relative to the package's mjcf/objects directory
    width: float  # m, across the closing direction (any horizontal direction)
    height: float  # m
    mass: float  # kg


@dataclass(frozen=True)
class GripperScene:
    """A gripper's ROS 2 scene and where its finger pads close."""

    scene: str  # relative to the package's mjcf directory
    grasp_height: float  # m, height of the finger-pad centres above the floor
    root_body: str  # MuJoCo body whose subtree is the gripper
    actuator: str  # the single position actuator, named after its joint
    # Open configuration (joint, position) set at start-up by the ros2_control
    # initial values; joints not listed start at the MuJoCo default.
    open_positions: tuple[tuple[str, float], ...] = ()
    # Scene with the force actuator closed by mujoco_ros2_control's PID
    # (actuation 'force_pid'), if the gripper has one.
    force_scene: str | None = None
    # Joints with ros2_control interfaces (in mujoco_actuators_states), whose
    # range the evaluator checks for non-physical states.
    interface_joints: tuple[str, ...] = ()


# Actuation variants: 'servo' (MuJoCo position servo, the default) and
# 'force_pid' (force actuator; docs/simulation/speed-control-design.md).
ACTUATIONS = ('servo', 'force_pid')


OBJECTS: dict[str, GraspObject] = {
    'cylinder_d30': GraspObject('cylinder_d30.xml', width=0.03, height=0.06, mass=0.05),
    'cylinder_d50': GraspObject('cylinder_d50.xml', width=0.05, height=0.06, mass=0.10),
    'cylinder_d70': GraspObject('cylinder_d70.xml', width=0.07, height=0.06, mass=0.15),
    'cube_40': GraspObject('cube_40.xml', width=0.04, height=0.04, mass=0.08),
}


def library_config() -> Path:
    """Return the installed object library declaration."""
    return (
        Path(get_package_share_directory('grasping_simulation')) / 'config' / 'object_library.yaml'
    )


def find_object(name: str, library: Path | None = None) -> GraspObject:
    """
    Return the test object ``name``: one of OBJECTS or of the object library.

    Library objects (grasping_simulation.object_library) are looked up in
    the declaration ``library`` (default: the installed one).
    """
    if name in OBJECTS:
        return OBJECTS[name]
    from grasping_simulation.object_library import load_library

    declared = load_library(library or library_config())
    try:
        spec = declared.get(name)
    except KeyError:
        raise ValueError(
            f'unknown object {name!r}; choose one of {sorted(OBJECTS)} '
            f'or an object of library {declared.version}'
        ) from None
    return GraspObject(f'{declared.directory}/{spec.name}.xml', spec.width, spec.height, spec.mass)


GRIPPERS: dict[str, GripperScene] = {
    'franka_hand': GripperScene(
        'franka_hand/ros2_control_scene.xml',
        grasp_height=0.147,
        root_body='hand',
        actuator='finger_joint1',
        open_positions=(('finger_joint1', 0.04), ('finger_joint2', 0.04)),
        force_scene='franka_hand/ros2_control_force_scene.xml',
        interface_joints=('finger_joint1', 'finger_joint2'),
    ),
    'robotiq_2f85': GripperScene(
        'robotiq_2f85/ros2_control_scene.xml',
        grasp_height=0.158,
        root_body='base_mount',
        actuator='left_driver_joint',
        force_scene='robotiq_2f85/ros2_control_force_scene.xml',
        interface_joints=('left_driver_joint',),
    ),
}


def mjcf_directory() -> Path:
    """Return the installed mjcf directory of this package."""
    return Path(get_package_share_directory('grasping_simulation')) / 'mjcf'


def gripper_scene_file(gripper: str, actuation: str = 'servo') -> str:
    """Return ``gripper``'s scene file (relative to mjcf/) for ``actuation``."""
    if gripper not in GRIPPERS:
        raise ValueError(f'unknown gripper {gripper!r}; choose one of {sorted(GRIPPERS)}')
    if actuation not in ACTUATIONS:
        raise ValueError(f'unknown actuation {actuation!r}; choose one of {list(ACTUATIONS)}')
    if actuation == 'servo':
        return GRIPPERS[gripper].scene
    force_scene = GRIPPERS[gripper].force_scene
    if force_scene is None:
        raise ValueError(f'{gripper} has no {actuation} model')
    return force_scene


def pedestal_height(gripper: str, object_name: str, library: Path | None = None) -> float:
    """Return the height (m) of the pedestal that puts the object at the grasp point."""
    return GRIPPERS[gripper].grasp_height - find_object(object_name, library).height / 2


def scene_xml(
    gripper: str,
    object_name: str,
    mjcf_dir: Path | None = None,
    actuation: str = 'servo',
    removable_support: bool = False,
    support: str = 'free',
    bench_sensors: bool = False,
    operator_view: bool = False,
    bench_occluder: str = '',
    closing_sensors: bool = False,
) -> str:
    """
    Return the MJCF text of ``gripper``'s scene with ``object_name`` added.

    With ``removable_support`` the pedestal is a free body (``SUPPORT_BODY``)
    standing on the floor instead of a static geom; its geom keeps the name
    ``pedestal``. ``support`` (one of ``SUPPORTS``) selects how that body
    behaves. ``bench_sensors`` adds the EXPERIMENTAL bench lasers
    (``retention_sensors``): world-fixed sites and rangefinder sensors,
    which change nothing else in the scene. ``operator_view`` adds the
    EXPERIMENTAL operator camera (``OPERATOR_CAMERA``, 05B C09), a
    world-fixed camera with a resolution, for the operator pilot.
    ``bench_occluder`` (a beam name, with ``bench_sensors``) adds the
    EXPERIMENTAL occluder of the targeted sensor validation (05C) across
    that beam. ``closing_sensors`` (with ``bench_sensors``) adds the
    EXPERIMENTAL closing-axis candidate beams (``closing_axis_sensors``,
    05D C06).
    """
    if bench_occluder and not bench_sensors:
        raise ValueError('bench_occluder needs bench_sensors')
    if closing_sensors and not bench_sensors:
        raise ValueError('closing_sensors needs bench_sensors')
    if support not in SUPPORTS:
        raise ValueError(f'unknown support {support!r}; choose one of {list(SUPPORTS)}')
    scene_file = gripper_scene_file(gripper, actuation)
    base = (mjcf_dir or mjcf_directory()).resolve()
    library = base.parent / 'config' / 'object_library.yaml' if mjcf_dir else None
    grasp_object = find_object(object_name, library)
    gripper_scene = GRIPPERS[gripper]
    height = pedestal_height(gripper, object_name, library)
    pedestal = f"""<geom name="pedestal" type="cylinder" size="{PEDESTAL_RADIUS} {height / 2}"
      pos="0 0 {height / 2}" rgba="0.5 0.5 0.5 1"/>"""
    if removable_support:
        joint = f'<freejoint name="{SUPPORT_JOINT}"/>'
        body_attributes = ''
        if support == 'anchored':
            joint = (
                f'<joint name="{SUPPORT_JOINT}" type="free" '
                f'armature="{ANCHORED_SUPPORT_ARMATURE}" '
                f'damping="{ANCHORED_SUPPORT_DAMPING}"/>'
            )
            body_attributes = ' gravcomp="1"'
        pedestal = f"""<body name="{SUPPORT_BODY}" pos="0 0 {height / 2}"{body_attributes}>
      {joint}
      <geom name="pedestal" type="cylinder" size="{PEDESTAL_RADIUS} {height / 2}"
        mass="{SUPPORT_MASS}" rgba="0.5 0.5 0.5 1"/>
    </body>"""
    sites, sensors = '', ''
    if bench_sensors:
        from grasping_simulation.retention_sensors import mjcf_elements

        sites, sensors = mjcf_elements(gripper)
        sites = f'\n    {sites}'
        if bench_occluder:
            from grasping_simulation.retention_sensors import occluder_element

            sites += f'\n    {occluder_element(gripper, bench_occluder)}'
        if closing_sensors:
            from grasping_simulation import closing_axis_sensors

            extra_sites, extra_sensors = closing_axis_sensors.mjcf_elements(gripper)
            sites += f'\n    {extra_sites}'
            sensors += f'\n    {extra_sensors}'
        sensors = f'\n  <sensor>\n    {sensors}\n  </sensor>'
    visual = ''
    if operator_view:
        sites += f'\n    {operator_camera(gripper)}'
        # Rendering only: the operator sees the scene, not the bench lasers' rays.
        visual = '\n  <visual>\n    <rgba rangefinder="0 0 0 0"/>\n  </visual>'
    return f"""<mujoco model="{gripper}_{object_name}">
  <include file="{base / scene_file}"/>
  <asset>
    <model name="grasp_object" file="{base / 'objects' / grasp_object.file}"/>
  </asset>{visual}
  <worldbody>
    {pedestal}
    <frame pos="0 0 {gripper_scene.grasp_height}">
      <attach model="grasp_object" body="object" prefix=""/>
    </frame>{sites}
  </worldbody>{sensors}
</mujoco>
"""


# EXPERIMENTAL operator camera (05B C09): what a person watching the bench
# would see, rendered by mujoco_ros2_control's CameraPlugin only with
# operator_view:=true. Oblique, from the side no finger covers (Franka +x,
# Robotiq -y), slightly above the grasp point.
OPERATOR_CAMERA = 'operator_view'
OPERATOR_CAMERA_RESOLUTION = (480, 360)
_OPERATOR_CAMERA_OFFSET = {
    'franka_hand': (0.22, -0.12, 0.07),
    'robotiq_2f85': (0.12, -0.22, 0.07),
}


def _cross(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(v: tuple[float, ...]) -> tuple[float, float, float]:
    norm = math.sqrt(sum(c * c for c in v))
    return (v[0] / norm, v[1] / norm, v[2] / norm)


def operator_camera(gripper: str) -> str:
    """Return the MJCF element of the operator camera, aimed at the grasp point."""
    height = GRIPPERS[gripper].grasp_height
    x, y, z = _OPERATOR_CAMERA_OFFSET[gripper]
    position = (x, y, height + z)
    forward = _unit((-x, -y, -z - 0.01))  # towards 10 mm below the grasp point
    right = _unit(_cross(forward, (0.0, 0.0, 1.0)))
    up = _cross(right, forward)
    values = ' '.join(f'{v:.6f}' for v in (*right, *up))
    width, image_height = OPERATOR_CAMERA_RESOLUTION
    return (
        f'<camera name="{OPERATOR_CAMERA}" pos="{" ".join(f"{v:.4f}" for v in position)}" '
        f'xyaxes="{values}" fovy="40" resolution="{width} {image_height}"/>'
    )


def write_scene(
    gripper: str,
    object_name: str,
    directory: Path,
    mjcf_dir: Path | None = None,
    actuation: str = 'servo',
    removable_support: bool = False,
    support: str = 'free',
    bench_sensors: bool = False,
    operator_view: bool = False,
    bench_occluder: str = '',
    closing_sensors: bool = False,
) -> Path:
    """Write the composed scene into ``directory`` and return its path."""
    directory.mkdir(parents=True, exist_ok=True)
    suffix = '_removable' if removable_support else ''
    if removable_support and support != 'free':
        suffix += f'_{support}'
    if bench_sensors:
        suffix += '_bench_sensors'
    if operator_view:
        suffix += '_operator_view'
    if bench_occluder:
        suffix += f'_occluded_{bench_occluder}'
    if closing_sensors:
        suffix += '_closing_sensors'
    path = directory / f'{gripper}_{object_name}_{actuation}{suffix}.xml'
    text = scene_xml(
        gripper,
        object_name,
        mjcf_dir,
        actuation,
        removable_support,
        support,
        bench_sensors,
        operator_view,
        bench_occluder,
        closing_sensors,
    )
    path.write_text(text, encoding='utf-8')
    return path


def headless_scene(
    gripper: str,
    object_name: str | None,
    directory: Path,
    mjcf_dir: Path | None = None,
    actuation: str = 'servo',
    removable_support: bool = False,
    support: str = 'free',
    instrumented: bool = False,
) -> HeadlessSimulation:
    """
    Load a gripper scene in the MuJoCo Python bindings, gripper open.

    With ``object_name``, the scene composed with that object (written into
    ``directory``); with None, the gripper's own ROS 2 scene. The gripper
    starts in the configuration the ROS 2 simulation starts in. A servo
    actuator holds that position; a force actuator starts at zero force.
    ``instrumented`` adds the experimental fingertip touch sensors
    (grasping_simulation.instrumented; off by default, never in ROS 2).
    """
    # Imported here: the launch file uses this module and must not need the
    # MuJoCo Python bindings (they are installed in the dev virtualenv only).
    from grasping_simulation.headless import HeadlessSimulation
    import mujoco

    if object_name is None:
        path = (mjcf_dir or mjcf_directory()) / gripper_scene_file(gripper, actuation)
    else:
        path = write_scene(
            gripper, object_name, directory, mjcf_dir, actuation, removable_support, support
        )
    if instrumented:
        from grasping_simulation.instrumented import add_touch_sensors

        spec = mujoco.MjSpec.from_file(str(path))
        add_touch_sensors(spec, gripper)
        sim = HeadlessSimulation.from_model(spec.compile(), str(path))
    else:
        sim = HeadlessSimulation(path)
    open_positions = dict(GRIPPERS[gripper].open_positions)
    for joint, position in open_positions.items():
        sim.data.joint(joint).qpos[0] = position
    actuator = GRIPPERS[gripper].actuator
    if actuation == 'servo':
        sim.data.actuator(actuator).ctrl[0] = open_positions.get(actuator, 0.0)
    mujoco.mj_forward(sim.model, sim.data)
    return sim


def joint_ranges(gripper: str, mjcf_dir: Path | None = None) -> dict[str, tuple[float, float]]:
    """Return the MuJoCo range of each of the gripper's ``interface_joints``."""
    import mujoco

    path = (mjcf_dir or mjcf_directory()) / gripper_scene_file(gripper, 'force_pid')
    model = mujoco.MjModel.from_xml_path(str(path))
    ranges = {}
    for name in GRIPPERS[gripper].interface_joints:
        joint = model.joint(name)
        if not model.jnt_limited[joint.id]:
            raise ValueError(f'{gripper} joint {name} has no range')
        ranges[name] = (float(joint.range[0]), float(joint.range[1]))
    return ranges
