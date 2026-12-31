"""SDFormat (SDF) XML generation helpers for Drake models.

DRY: All bodies, joints, and geometry share these formatting functions
so that SDF structure is defined in exactly one place.

Drake uses SDFormat 1.8 with Z-up convention.
"""

from __future__ import annotations

import copy
import logging
import math
import xml.etree.ElementTree as ET

# Register Drake's XML namespace so that elements with the ``drake:`` prefix
# serialize correctly.  The URI follows the convention used by Drake's own SDF
# extensions (see drake.mit.edu).
DRAKE_NS = "drake.mit.edu"
ET.register_namespace("drake", DRAKE_NS)
# Namespace for repo-specific custom elements (ignored by the SDF parser).
BIOMECH_NS = "biomech.d-sorganization.github.io"
ET.register_namespace("biomech", BIOMECH_NS)

logger = logging.getLogger(__name__)


def _drake_tag(local: str) -> str:
    """Return a fully-qualified tag name in the Drake namespace."""
    return f"{{{DRAKE_NS}}}{local}"


def biomech_tag(local: str) -> str:
    """Return a fully-qualified tag name in the biomech custom namespace."""
    return f"{{{BIOMECH_NS}}}{local}"


def _pose_frame(parent: str) -> str:
    """Return the ``relative_to`` frame name for a joint whose parent is *parent*."""
    return "__model__" if parent == "world" else parent


def vec3_str(x: float, y: float, z: float) -> str:
    """Format three floats as a space-separated string for SDF XML."""
    return f"{x:.6f} {y:.6f} {z:.6f}"


def pose_str(
    x: float, y: float, z: float, roll: float, pitch: float, yaw: float
) -> str:
    """Format six floats (x y z roll pitch yaw) for SDF <pose>."""
    return f"{x:.6f} {y:.6f} {z:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}"


def _write_inertial_block(
    link: ET.Element,
    *,
    mass: float,
    mass_center: tuple[float, float, float],
    inertia_xx: float,
    inertia_yy: float,
    inertia_zz: float,
    inertia_xy: float,
    inertia_xz: float,
    inertia_yz: float,
) -> None:
    """Append a complete ``<inertial>`` block to *link*.

    Writes mass, center-of-mass pose, and the symmetric 3x3 inertia tensor.
    All values are serialized with six decimal places.
    """
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "mass").text = f"{mass:.6f}"
    ET.SubElement(inertial, "pose").text = pose_str(*mass_center, 0, 0, 0)
    inertia = ET.SubElement(inertial, "inertia")
    ET.SubElement(inertia, "ixx").text = f"{inertia_xx:.6f}"
    ET.SubElement(inertia, "ixy").text = f"{inertia_xy:.6f}"
    ET.SubElement(inertia, "ixz").text = f"{inertia_xz:.6f}"
    ET.SubElement(inertia, "iyy").text = f"{inertia_yy:.6f}"
    ET.SubElement(inertia, "iyz").text = f"{inertia_yz:.6f}"
    ET.SubElement(inertia, "izz").text = f"{inertia_zz:.6f}"


def _append_geometry(
    link: ET.Element,
    *,
    tag: str,
    link_name: str,
    geometry: ET.Element,
) -> None:
    """Append a ``<visual>`` or ``<collision>`` child wrapping *geometry*.

    Keeps the naming convention ``<link>_<tag>`` used throughout the SDF
    output in one place (DRY).
    """
    element = ET.SubElement(link, tag, name=f"{link_name}_{tag}")
    # Deep-copy so a caller-owned geometry reused for another element
    # (e.g. visual + collision) keeps its pose and stays reusable (#462).
    owned = copy.deepcopy(geometry)
    pose = owned.find("pose")
    if pose is not None:
        owned.remove(pose)
        element.append(pose)
    element.append(owned)


def add_link(
    model: ET.Element,
    *,
    name: str,
    mass: float,
    mass_center: tuple[float, float, float],
    inertia_xx: float,
    inertia_yy: float,
    inertia_zz: float,
    inertia_xy: float = 0.0,
    inertia_xz: float = 0.0,
    inertia_yz: float = 0.0,
    visual_geometry: ET.Element | None = None,
    collision_geometry: ET.Element | None = None,
) -> ET.Element:
    """Append a <link> element to *model* and return it.

    Creates the link with full <inertial> block (mass, pose, inertia tensor).
    Optionally adds <visual> and <collision> elements if geometry is provided.
    """
    link = ET.SubElement(model, "link", name=name)
    _write_inertial_block(
        link,
        mass=mass,
        mass_center=mass_center,
        inertia_xx=inertia_xx,
        inertia_yy=inertia_yy,
        inertia_zz=inertia_zz,
        inertia_xy=inertia_xy,
        inertia_xz=inertia_xz,
        inertia_yz=inertia_yz,
    )
    if visual_geometry is not None:
        _append_geometry(link, tag="visual", link_name=name, geometry=visual_geometry)
    if collision_geometry is not None:
        _append_geometry(
            link, tag="collision", link_name=name, geometry=collision_geometry
        )
    return link


def make_cylinder_geometry(radius: float, length: float) -> ET.Element:
    """Create an SDF <geometry><cylinder> element.

    The cylinder long axis is aligned with the local Z-axis (SDF default).
    Use ``make_cylinder_geometry_y`` for Y-axis alignment (e.g. barbells).
    """
    geometry = ET.Element("geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cylinder, "radius").text = f"{radius:.6f}"
    ET.SubElement(cylinder, "length").text = f"{length:.6f}"
    return geometry


def make_cylinder_geometry_y(radius: float, length: float) -> ET.Element:
    """Create an SDF <geometry> wrapping a cylinder aligned with the Y-axis.

    SDF cylinders default to the local Z-axis as their long axis.  A
    ``<pose>`` of ``roll=π/2`` rotates the local Z-axis onto the world Y-axis,
    so this helper should be used whenever the cylinder extends along Y
    (e.g. the barbell shaft and sleeves which connect at ±Y offsets).

    The returned ``<geometry>`` element contains both the ``<cylinder>`` and
    a sibling ``<pose>`` so callers do not need to remember the rotation.
    """
    geometry = ET.Element("geometry")
    # roll=π/2 rotates local Z → world Y
    ET.SubElement(geometry, "pose").text = pose_str(0, 0, 0, math.pi / 2, 0, 0)
    cylinder = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cylinder, "radius").text = f"{radius:.6f}"
    ET.SubElement(cylinder, "length").text = f"{length:.6f}"
    return geometry


def make_box_geometry(x: float, y: float, z: float) -> ET.Element:
    """Create an SDF <geometry><box> element."""
    geometry = ET.Element("geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = vec3_str(x, y, z)
    return geometry


def make_sphere_geometry(radius: float) -> ET.Element:
    """Create an SDF <geometry><sphere> element."""
    geometry = ET.Element("geometry")
    sphere = ET.SubElement(geometry, "sphere")
    ET.SubElement(sphere, "radius").text = f"{radius:.6f}"
    return geometry


def add_virtual_link(
    model: ET.Element,
    *,
    name: str,
) -> ET.Element:
    """Append a zero-mass virtual link for compound joint chains.

    SDF requires a tree topology: compound (multi-DOF) joints are built by
    chaining revolute joints through intermediate "virtual" links that carry
    negligible mass and inertia.  This helper creates such a link with
    mass = 1e-6 kg and principal inertia moments of 1e-6 each.
    """
    return add_link(
        model,
        name=name,
        mass=1e-6,
        mass_center=(0, 0, 0),
        inertia_xx=1e-6,
        inertia_yy=1e-6,
        inertia_zz=1e-6,
    )


def add_revolute_joint(
    model: ET.Element,
    *,
    name: str,
    parent: str,
    child: str,
    axis_xyz: tuple[float, float, float] = (1, 0, 0),
    pose: tuple[float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0),
    lower_limit: float = -1.5708,
    upper_limit: float = 1.5708,
) -> ET.Element:
    """Append a <joint type='revolute'> to *model* and return it."""
    joint = ET.SubElement(model, "joint", name=name, type="revolute")
    ET.SubElement(joint, "parent").text = parent
    ET.SubElement(joint, "child").text = child
    # The pose is the joint frame in the PARENT link frame; see sdf_poses.
    ET.SubElement(joint, "pose", relative_to=_pose_frame(parent)).text = pose_str(*pose)

    axis = ET.SubElement(joint, "axis")
    ET.SubElement(axis, "xyz").text = vec3_str(*axis_xyz)
    limit = ET.SubElement(axis, "limit")
    ET.SubElement(limit, "lower").text = f"{lower_limit:.6f}"
    ET.SubElement(limit, "upper").text = f"{upper_limit:.6f}"

    return joint


def add_fixed_joint(
    model: ET.Element,
    *,
    name: str,
    parent: str,
    child: str,
    pose: tuple[float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0),
) -> ET.Element:
    """Append a <joint type='fixed'> (weld) to *model* and return it."""
    joint = ET.SubElement(model, "joint", name=name, type="fixed")
    ET.SubElement(joint, "parent").text = parent
    ET.SubElement(joint, "child").text = child
    # The pose is the joint frame in the PARENT link frame; see sdf_poses.
    ET.SubElement(joint, "pose", relative_to=_pose_frame(parent)).text = pose_str(*pose)
    return joint


def add_contact_geometry(
    link: ET.Element,
    *,
    name: str,
    geometry: ET.Element,
    pose: tuple[float, float, float, float, float, float] = (0, 0, 0, 0, 0, 0),
    mu_static: float = 0.8,
    mu_dynamic: float = 0.6,
    hydroelastic_modulus: float = 1e7,
    hunt_crossley_dissipation: float = 1.0,
) -> ET.Element:
    """Append a <collision> with Drake hydroelastic proximity properties to *link*.

    Creates a collision element with ``<drake:proximity_properties>`` containing
    compliant hydroelastic contact parameters, friction coefficients, and
    Hunt-Crossley dissipation.

    Args:
        link: The SDF link element to append the collision to.
        name: Name for the collision element.
        geometry: SDF ``<geometry>`` element (e.g. from ``make_box_geometry``).
        pose: 6-tuple (x, y, z, roll, pitch, yaw) for collision pose.
        mu_static: Static friction coefficient.
        mu_dynamic: Dynamic friction coefficient.
        hydroelastic_modulus: Hydroelastic modulus in Pa.
        hunt_crossley_dissipation: Hunt-Crossley dissipation coefficient.

    Returns:
        The created ``<collision>`` element.
    """
    collision = ET.SubElement(link, "collision", name=name)
    # Move any geometry-local pose to the collision element (its proper
    # SDF location) on a copy, preserving the caller's geometry (#462).
    # An explicit non-zero *pose* argument wins over the geometry pose.
    owned = copy.deepcopy(geometry)
    geometry_pose = owned.find("pose")
    if geometry_pose is not None:
        owned.remove(geometry_pose)
    effective_pose = pose
    if (
        geometry_pose is not None
        and geometry_pose.text is not None
        and all(v == 0.0 for v in pose)
    ):
        effective_pose = tuple(float(v) for v in geometry_pose.text.split())  # type: ignore[assignment]
    ET.SubElement(collision, "pose").text = pose_str(*effective_pose)
    collision.append(owned)
    _append_compliant_proximity_properties(
        collision,
        mu_static=mu_static,
        mu_dynamic=mu_dynamic,
        hydroelastic_modulus=hydroelastic_modulus,
        hunt_crossley_dissipation=hunt_crossley_dissipation,
    )
    return collision


def _append_compliant_proximity_properties(
    collision: ET.Element,
    *,
    mu_static: float,
    mu_dynamic: float,
    hydroelastic_modulus: float,
    hunt_crossley_dissipation: float,
) -> None:
    """Attach Drake ``<drake:proximity_properties>`` to *collision*.

    Writes a compliant-hydroelastic block with friction and Hunt-Crossley
    dissipation.  Exposed as a private helper so rigid-hydroelastic
    variants (see :func:`_add_ground_contact_collision`) can reuse the
    friction-writing logic without duplicating the XML shape.
    """
    prox = ET.SubElement(collision, _drake_tag("proximity_properties"))
    ET.SubElement(prox, _drake_tag("compliant_hydroelastic"))
    ET.SubElement(
        prox, _drake_tag("hydroelastic_modulus")
    ).text = f"{hydroelastic_modulus:.0f}"
    ET.SubElement(
        prox, _drake_tag("hunt_crossley_dissipation")
    ).text = f"{hunt_crossley_dissipation:.6f}"
    ET.SubElement(prox, _drake_tag("mu_static")).text = f"{mu_static:.6f}"
    ET.SubElement(prox, _drake_tag("mu_dynamic")).text = f"{mu_dynamic:.6f}"


def _add_ground_contact_collision(
    ground_link: ET.Element,
    mu_static: float,
    mu_dynamic: float,
) -> None:
    """Attach a rigid hydroelastic box collision to *ground_link*.

    The box (100 m x 100 m x 0.1 m) approximates an infinite half-space.
    """
    collision = ET.SubElement(ground_link, "collision", name="ground_plane_collision")
    ET.SubElement(collision, "pose").text = pose_str(0, 0, -0.05, 0, 0, 0)
    geom = ET.SubElement(collision, "geometry")
    box = ET.SubElement(geom, "box")
    ET.SubElement(box, "size").text = vec3_str(100, 100, 0.1)
    prox = ET.SubElement(collision, _drake_tag("proximity_properties"))
    ET.SubElement(prox, _drake_tag("rigid_hydroelastic"))
    ET.SubElement(prox, _drake_tag("mu_static")).text = f"{mu_static:.6f}"
    ET.SubElement(prox, _drake_tag("mu_dynamic")).text = f"{mu_dynamic:.6f}"


def add_ground_plane_contact(
    model: ET.Element,
    *,
    mu_static: float = 0.8,
    mu_dynamic: float = 0.6,
) -> ET.Element:
    """Add an infinite half-space ground plane with rigid hydroelastic contact.

    Creates a ``ground_plane`` link welded to world at Z=0. Uses
    ``<drake:rigid_hydroelastic/>`` (infinitely stiff ground).

    Args:
        model: SDF model element to append to.
        mu_static: Static friction coefficient.
        mu_dynamic: Dynamic friction coefficient.

    Returns:
        The created ground plane link element.
    """
    ground_link = add_link(
        model,
        name="ground_plane",
        mass=1e-6,
        mass_center=(0, 0, 0),
        inertia_xx=1e-6,
        inertia_yy=1e-6,
        inertia_zz=1e-6,
    )
    _add_ground_contact_collision(ground_link, mu_static, mu_dynamic)
    add_fixed_joint(
        model,
        name="ground_plane_weld",
        parent="world",
        child="ground_plane",
        pose=(0, 0, 0, 0, 0, 0),
    )
    logger.debug("Added ground plane with rigid hydroelastic contact")
    return ground_link


def add_collision_filter_group(
    model: ET.Element,
    *,
    name: str,
    members: list[str],
) -> ET.Element:
    """Add a Drake collision filter group to exclude self-collision.

    Creates a ``<drake:collision_filter_group>`` that ignores collisions
    between all members of the group.

    Args:
        model: SDF model element to append to.
        name: Name of the collision filter group.
        members: List of link names to include in the group.

    Returns:
        The created filter group element.
    """
    # Drake/sdformat require unique names across the model scope, and joints
    # such as ``elbow_l`` already use the natural group names.
    group_name = f"{name}_filter"
    group = ET.SubElement(model, _drake_tag("collision_filter_group"), name=group_name)
    for member in members:
        ET.SubElement(group, _drake_tag("member")).text = member
    ET.SubElement(group, _drake_tag("ignored_collision_filter_group")).text = group_name

    return group


def serialize_model(root: ET.Element) -> str:
    """Serialize an SDF model ElementTree to a formatted XML string."""
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode", xml_declaration=True)
