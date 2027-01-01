"""
Giving the doors of a RoboCasa kitchen a handle of their own, which RoboCasa models as
part of the door's shape.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from numpy.typing import NDArray

from experiments.robocasa_atomic_tasks.geometry import BodyBounds
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.part_finding.locating import LocatedFacesFinder
from semantic_digital_twin.part_finding.splitting import PartSplitter
from semantic_digital_twin.pipeline.mesh_decomposition.base import MeshDecomposer
from semantic_digital_twin.pipeline.mesh_decomposition.vhacd import VHACDMeshDecomposer
from semantic_digital_twin.semantic_annotations.semantic_annotations import (
    Door,
    Handle,
)
from semantic_digital_twin.world_description.connections import FixedConnection
from semantic_digital_twin.world_description.geometry import (
    CoordinateBounds,
    Cylinder,
    Shape,
)
from semantic_digital_twin.world_description.inertial_properties import Inertial
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body

# %% splitting a door's handle off


@dataclass(kw_only=True)
class RoboCasaDoorHandleSplitter:
    """
    Splits the handle off a RoboCasa door into a body of its own, fixed to the door and
    annotated as the door's handle.

    The handle is the part of the door's look that lies around the cylinder RoboCasa
    lets the handle collide as.
    """

    margin: float = 0.01
    """
    How far outside the handle's collision cylinder a face of the door's look may reach
    and still belong to the handle, in meters.
    """

    decomposer: MeshDecomposer = field(
        default_factory=lambda: VHACDMeshDecomposer(max_convex_hulls=32)
    )
    """
    Gives the handle and the rest of the door new collision shapes from their looks.
    """

    def split_handle_off(self, *, door: Door) -> Handle | None:
        """
        :param door: A door of a RoboCasa kitchen.
        :return: The door's new handle; ``None`` if the door has a handle already or
            RoboCasa lets none of it collide as a cylinder.
        """
        if door.handle is not None:
            return None
        face_centers = self.handle_face_centers(door=door)
        if face_centers is None:
            return None
        return PartSplitter(
            part_type=Handle,
            finder=LocatedFacesFinder(face_centers=face_centers),
            decomposer=self.decomposer,
        ).split(whole=door)

    def handle_face_centers(self, *, door: Door) -> NDArray[np.float64] | None:
        """
        :param door: A door of a RoboCasa kitchen.
        :return: The centers of the faces of the door's look that belong to its handle,
            in the door's frame; ``None`` if RoboCasa lets no part of the door collide as
            a cylinder.
        """
        cylinders = [
            shape for shape in door.root.collision if isinstance(shape, Cylinder)
        ]
        if not cylinders:
            return None
        (cylinder,) = cylinders
        look = door.root.visual.combined_mesh
        cylinder_T_door = np.linalg.inv(cylinder.origin.to_np())
        vertices = (
            cylinder_T_door @ np.c_[look.vertices, np.ones(len(look.vertices))].T
        ).T[:, :3]
        around_the_cylinder = (
            np.hypot(vertices[:, 0], vertices[:, 1]) <= cylinder.width / 2 + self.margin
        ) & (np.abs(vertices[:, 2]) <= cylinder.height / 2 + self.margin)
        handle_faces = around_the_cylinder[look.faces].all(axis=1)
        return look.triangles_center[handle_faces]


# %% giving a part the shape at its front as a handle


@dataclass(kw_only=True)
class ProtrudingHandleDetacher:
    """
    Gives a door, drawer or rack that RoboCasa models in one piece a handle of its own:
    the largest of its narrow collision shapes at the front, moved into a body fixed to
    the part. The part looks as it did.
    """

    widest: float
    """
    How thick a shape may be at most to be a handle, in metres.
    """

    front_tolerance: float = 0.015
    """
    How far behind the front-most narrow shape another may begin to be at the front as
    well, in metres.
    """

    def detach_handle(self, *, part: Body) -> Handle | None:
        """
        :param part: A door, drawer or rack, whose front faces along its own negative
            y-axis, as RoboCasa models them.
        :return: The handle; ``None`` if no collision shape of the part is that narrow
            or the part is a bar the gripper closes around itself.
        """
        if self.is_bar(box=BodyBounds(world=part._world).of_body(part)):
            return None
        handle_shape = self.find_protruding_shape(part=part)
        if handle_shape is None:
            return None
        world = part._world
        body = Body(
            name=PrefixedName(name=f"{part.name.name}_handle", prefix=part.name.prefix),
            inertial=Inertial.negligible(),
        )
        shape = handle_shape.copy_without_reference_frame()
        shape.origin = HomogeneousTransformationMatrix3Dimensional(
            handle_shape.origin.to_np(), reference_frame=body
        )
        body.collision = ShapeCollection(shapes=[shape], reference_frame=body)
        rest = ShapeCollection(
            shapes=[
                other for other in part.collision.shapes if other is not handle_shape
            ],
            reference_frame=part,
        )
        handle = Handle(root=body)
        with world.modify_world():
            part.update_shapes(visual=part.visual, collision=rest)
            world.add_connection(connection=FixedConnection(parent=part, child=body))
            world.add_semantic_annotation(semantic_annotation=handle)
        return handle

    def is_bar(self, *, box: CoordinateBounds) -> bool:
        """
        :param box: The box bounding a shape.
        :return: Whether it is thin enough along two of its sides.
        """
        return bool(sorted(box.upper - box.lower)[1] <= self.widest)

    def find_protruding_shape(self, *, part: Body) -> Shape | None:
        """
        :param part: A door, drawer or rack.
        :return: The largest of its collision shapes at the front that is thin enough
            along two of its sides.
        """
        boxes = [
            box.to_array_bounds()
            for box in part.collision.bounding_box_collection_in_frame(
                reference_frame=part
            ).bounding_boxes
        ]
        narrow = [
            (shape, box)
            for shape, box in zip(part.collision.shapes, boxes, strict=True)
            if self.is_bar(box=box)
        ]
        if not narrow:
            return None
        front = min(box.lower[1] for _, box in narrow)
        shape, _ = max(
            (
                (shape, box)
                for shape, box in narrow
                if box.lower[1] <= front + self.front_tolerance
            ),
            key=lambda pair: float(np.linalg.norm(pair[1].upper - pair[1].lower)),
        )
        return shape
