"""

Builds the hinged chain structure that encloses the particle assembly
using xml.etree.ElementTree.

"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from config.config import SimulationConfig


def link_length(config: SimulationConfig) -> float:
    particle_area = config.size * math.pi * pow(config.particle_radius + (config.particle_clearance / 2), 2)
    return (1 / config.links_per_side) * math.sqrt(particle_area / config.tau) + (2 * config.link_radius / config.links_per_side)


"""

Compute the offset along the x and y axis between the origin and the body position of the
first chain link.

NOTE: this function returns a signed distance, so generally do not negate its result.

"""
def chain_offset_from_origin(L: float, config: SimulationConfig) -> float:
    particles_per_side = math.ceil(math.sqrt(config.size))
    rest_separation = 2 * config.particle_radius + config.particle_clearance
    return ((particles_per_side - 1) * rest_separation - config.links_per_side * L) / 2


"""

Add a joint with xyz sliding and rotation about z to subtree_root

"""
def add_level_root_joints(subtree_root: ET.Element, capsule_id: int) -> None:
    # NOTE: this should put the pivot at the center of the root link as recommended in the bias report
    ET.SubElement(subtree_root, "joint", name=f"root_x_{capsule_id}", type="slide", axis="1 0 0", pos="0 0 0")
    ET.SubElement(subtree_root, "joint", name=f"root_y_{capsule_id}", type="slide", axis="0 1 0", pos="0 0 0")
    ET.SubElement(subtree_root, "joint", name=f"root_z_{capsule_id}", type="slide", axis="0 0 1", pos="0 0 0")
    ET.SubElement(subtree_root, "joint", name=f"root_yaw_{capsule_id}", type="hinge", axis="0 0 1", pos="0 0 0")


"""

Creates a horizontal tree where the center capsule is located at (cx, cy). capsule_id should be the current capsule number

Returns the current capsule id number and three strings: the names of the root body and the bodies of the capsules on the
left and right ends of the tree.

"""
def add_horizontal_tree(parent: ET.Element, config: SimulationConfig, cx: float, cy: float, capsule_id: int) -> tuple[int, str | None, str | None, str | None]:

    L = link_length(config)
    subtree_num_links = (config.links_per_side) // 2

    subtree_root = ET.SubElement(parent, "body", name=f"capsule{capsule_id}", pos=f"{cx} {cy} {config.link_radius}")
    add_level_root_joints(subtree_root, capsule_id)
    ET.SubElement(subtree_root, "geom", **{"class": "link"}, fromto=f"{-1*L/2} 0 0 {L/2} 0 0")
    capsule_id += 1

    root_name = subtree_root.get("name")

    # Build left subtree of subtree_root
    first_left_capsule = ET.SubElement(subtree_root, "body", name=f"capsule{capsule_id}", pos=f"{-1*L/2} 0 0")
    ET.SubElement(first_left_capsule, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
    ET.SubElement(first_left_capsule, "geom", **{"class": "link"}, fromto=f"0 0 0 {-1*L} 0 0")
    capsule_id += 1

    curr_parent = first_left_capsule

    for i in range(subtree_num_links - 1):
        child = ET.SubElement(curr_parent, "body", name=f"capsule{capsule_id}", pos=f"{-1*L} 0 0") 
        ET.SubElement(child, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
        ET.SubElement(child, "geom", **{"class": "link"}, fromto=f"0 0 0 {-1*L} 0 0")
        capsule_id += 1

        curr_parent = child

    subtree_l = curr_parent.get("name")

    # Now build the right subtree of subtree_root
    first_right_capsule = ET.SubElement(subtree_root, "body", name=f"capsule{capsule_id}", pos=f"{L/2} 0 0")
    ET.SubElement(first_right_capsule, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
    ET.SubElement(first_right_capsule, "geom", **{"class": "link"}, fromto=f"0 0 0 {L} 0 0")
    capsule_id += 1

    curr_parent = first_right_capsule

    for i in range(subtree_num_links - 1):
        child = ET.SubElement(curr_parent, "body", name=f"capsule{capsule_id}", pos=f"{L} 0 0") 
        ET.SubElement(child, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
        ET.SubElement(child, "geom", **{"class": "link"}, fromto=f"0 0 0 {L} 0 0")
        capsule_id += 1

        curr_parent = child

    subtree_r = curr_parent.get("name")
    
    return capsule_id, root_name, subtree_l, subtree_r



"""

Creates a vertical tree where the center capsule is located at (cx, cy). capsule_id should be the current capsule number


Returns the current capsule id number and three strings: the names of the root body and the bodies of the capsules on the
left and right ends of the tree.

"""
def add_vertical_tree(parent: ET.Element, config: SimulationConfig, cx: float, cy: float, capsule_id: int) -> tuple[int, str | None, str | None, str | None]:

    L = link_length(config)
    subtree_num_links = (config.links_per_side) // 2

    subtree_root = ET.SubElement(parent, "body", name=f"capsule{capsule_id}", pos=f"{cx} {cy} {config.link_radius}")
    add_level_root_joints(subtree_root, capsule_id)
    ET.SubElement(subtree_root, "geom", **{"class": "link"}, fromto=f"0 {-1*L/2} 0 0 {L/2} 0")
    capsule_id += 1

    root_name = subtree_root.get("name")

    # Build bottom subtree of subtree_root
    first_bottom_capsule = ET.SubElement(subtree_root, "body", name=f"capsule{capsule_id}", pos=f"0 {-1*L/2} 0")
    ET.SubElement(first_bottom_capsule, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
    ET.SubElement(first_bottom_capsule, "geom", **{"class": "link"}, fromto=f"0 0 0 0 {-1*L} 0")
    capsule_id += 1

    curr_parent = first_bottom_capsule

    for i in range(subtree_num_links - 1):
        child = ET.SubElement(curr_parent, "body", name=f"capsule{capsule_id}", pos=f"0 {-1*L} 0") 
        ET.SubElement(child, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
        ET.SubElement(child, "geom", **{"class": "link"}, fromto=f"0 0 0 0 {-1*L} 0")
        capsule_id += 1

        curr_parent = child

    subtree_b = curr_parent.get("name")

    # Now build the top subtree of subtree_root
    first_top_capsule = ET.SubElement(subtree_root, "body", name=f"capsule{capsule_id}", pos=f"0 {L/2} 0")
    ET.SubElement(first_top_capsule, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
    ET.SubElement(first_top_capsule, "geom", **{"class": "link"}, fromto=f"0 0 0 0 {L} 0")
    capsule_id += 1

    curr_parent = first_top_capsule

    for i in range(subtree_num_links - 1):
        child = ET.SubElement(curr_parent, "body", name=f"capsule{capsule_id}", pos=f"0 {L} 0") 
        ET.SubElement(child, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
        ET.SubElement(child, "geom", **{"class": "link"}, fromto=f"0 0 0 0 {L} 0")
        capsule_id += 1

        curr_parent = child

    subtree_t = curr_parent.get("name")
    
    return capsule_id, root_name, subtree_b, subtree_t

"""

Creates a membrane with 4 sides, where each side is rooted at the middle link, and
and each corner is connected together via equality constraints.

mujoco_root should be the topmost <mujoco> element, since <equality> must be a sibling of the 
<worldbody> tag.

"""
def add_chain_elements(parent: ET.Element, mujoco_root: ET.Element, config: SimulationConfig) -> None:
    
    # Only allow odd links per side counts
    if ((config.links_per_side & 1) == 0):
        raise ValueError(f"Number of links per side must be an odd number, got {config.links_per_side}")
    
    L = link_length(config)
    chain_offset = chain_offset_from_origin(L, config) # NOTE: this is a signed distance, so this value is already negative!

    # Distance spanned by one side of the chain
    chain_side_span = config.links_per_side * L
    subtree_num_links = (config.links_per_side) // 2

    capsule_id = 0

    # (cx, cy) for bottom tree
    cx = chain_offset + chain_side_span / 2
    cy = chain_offset

    capsule_id, bottom_root, bottom_l, bottom_r = add_horizontal_tree(parent, config, cx, cy, capsule_id) 

    # (cx, cy) for top tree
    cx = cx
    cy = chain_offset + chain_side_span

    capsule_id, top_root, top_l, top_r = add_horizontal_tree(parent, config, cx, cy, capsule_id)

    # (cx, cy) for left tree
    cx = chain_offset
    cy = chain_offset + chain_side_span / 2

    capsule_id, left_root, left_b, left_t = add_vertical_tree(parent, config, cx, cy, capsule_id)

    # (cx, cy) for right tree
    cx = chain_offset + chain_side_span
    cy = cy

    capsule_id, right_root, right_b, right_t = add_vertical_tree(parent, config, cx, cy, capsule_id)


    # Add equality-connect constraints to connect the four trees at each corner
    equality = ET.SubElement(mujoco_root, "equality")

    # Bottom left
    ET.SubElement(equality, "connect", name="bottom_left", body1=left_b, body2=bottom_l,
                  anchor=f"0 {-L} 0")

    # Bottom right
    ET.SubElement(equality, "connect", name="bottom_right", body1=bottom_r, body2=right_b,
              anchor=f"{L} 0 0")

    # Top left
    ET.SubElement(equality, "connect", name="top_left", body1=left_t, body2=top_l,
              anchor=f"0 {L} 0")

    # Top right
    ET.SubElement(equality, "connect", name="top_right", body1=right_t, body2=top_r,
              anchor=f"0 {L} 0")


    # Add the <exclude> entries under <contact>. Note <contact> needs to be a child of the root.
    contact = ET.SubElement(mujoco_root, "contact")

    # Bottom left
    ET.SubElement(contact, "exclude", name="exclude_bottom_left", body1=left_b, body2=bottom_l)

    # Bottom right
    ET.SubElement(contact, "exclude", name="exclude_bottom_right", body1=bottom_r, body2=right_b)

    # Top left
    ET.SubElement(contact, "exclude", name="exclude_top_left", body1=left_t, body2=top_l)

    # Top right
    ET.SubElement(contact, "exclude", name="exclude_top_right", body1=right_t, body2=top_r)

