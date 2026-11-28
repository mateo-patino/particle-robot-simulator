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


def chain_offset_from_origin(L: float, config: SimulationConfig) -> float:
    particles_per_side = math.ceil(math.sqrt(config.size))
    rest_separation = 2 * config.particle_radius + config.particle_clearance
    return ((particles_per_side - 1) * rest_separation - config.links_per_side * L) / 2


"""

Creates a horizontal tree where the center capsule is located at (cx, cy). capsule_id should be the current capsule number

"""
def add_horizontal_tree(parent: ET.Element, config: SimulationConfig, cx: float, cy: float, capsule_id: int) -> int:

    L = link_length(config)
    subtree_num_links = (config.links_per_side) // 2

    # TODO: engine assumes capsule name pattern. Check nothing broke there.
    subtree_root = ET.SubElement(parent, "body", name=f"capsule{capsule_id}", pos=f"{cx} {cy} {config.link_radius}")
    ET.SubElement(subtree_root, "freejoint")
    ET.SubElement(subtree_root, "geom", **{"class": "link"}, fromto=f"{-1*L/2} 0 0 {L/2} 0 0")
    capsule_id += 1

    # Build left subtree of subtree_root
    first_left_capsule = ET.SubElement(subtree_root, "body", name=f"capsule{capsule_id}", pos=f"{-1*L/2} 0 0")
    ET.SubElement(first_left_capsule, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
    ET.SubElement(first_left_capsule, "geom", **{"class": "link"}, fromto=f"0 0 0 {-1*L} 0 0")
    capsule_id += 1

    curr_parent = first_left_capsule

    for i in range(subtree_num_links - 1):
        child = ET.SubElement(curr_parent, "body", name=f"capsule{capsule_id}", pos=f"{-1*L} 0 0") 
        ET.SubElement(child, "joint", type="hinge", axis="0 0 1", pos="0 0 0")
        ET.SubElement(child, "geom", **{"class": "link"}, fromto=f"0 0 0 {-1*L} 0 0 0")
        capsule_id += 1

        curr_parent = child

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
    
    return capsule_id


"""

Creates a vertical tree where the center capsule is located at (cx, cy). capsule_id should be the current capsule number

"""
def add_vertical_tree(parent: ET.Element, config: SimulationConfig, cx: float, cy: float, capsule_id: int) -> int:

    L = link_length(config)
    subtree_num_links = (config.links_per_side) // 2

    subtree_root = ET.SubElement(parent, "body", name=f"capsule{capsule_id}", pos=f"{cx} {cy} {config.link_radius}")
    ET.SubElement(subtree_root, "freejoint")
    ET.SubElement(subtree_root, "geom", **{"class": "link"}, fromto=f"0 {-1*L/2} 0 0 {L/2} 0")
    capsule_id += 1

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
    
    return capsule_id

"""

Creates a membrane with 4 sides, where each side is rooted at the middle link, and
and each corner is connected together via a ???.

"""
def add_chain_elements(parent: ET.Element, config: SimulationConfig) -> None:
    
    # Only allow odd links per side counts
    if ((config.links_per_side & 1) == 0):
        raise ValueError(f"Number of links per side must be an odd number, got {config.links_per_side}")
    
    L = link_length(config)
    chain_offset = chain_offset_from_origin(L, config)

    # Distance spanned by one side of the chain
    chain_side_span = config.links_per_side * L - 2 * config.link_radius


    """ Compute the horizontal trees (top and bottom). The location of the root is (cx, cy)."""
    subtree_num_links = (config.links_per_side) // 2
    capsule_id = 0

    # (cx, cy) for bottom tree
    cx = (-1*chain_offset + chain_side_span) / 2
    cy = -1*chain_offset

    capsule_id = add_horizontal_tree(parent, config, cx, cy, capsule_id) 

    # (cx, cy) for top tree
    cx = cx
    cy = -1*chain_offset + chain_side_span

    capsule_id = add_horizontal_tree(parent, config, cx, cy, capsule_id)

    # (cx, cy) for left tree
    cx = -1*chain_offset
    cy = (-1*chain_offset + chain_side_span) / 2

    capsule_id = add_vertical_tree(parent, config, cx, cy, capsule_id)

    # (cx, cy) for right tree
    cx = -1*chain_offset + chain_side_span
    cy = (-1*chain_offset + chain_side_span) / 2

    capsule_id = add_vertical_tree(parent, config, cx, cy, capsule_id)


