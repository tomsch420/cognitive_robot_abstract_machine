"""
The scene of the physical pick-up experiment: a robot and an object standing where the
robot picks objects up.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh
from trimesh.proximity import closest_point

from experiments.physical_pick_up.robots import (
    ObjectPlacement,
    PickUpArea,
    PickUpRobot,
    PR2Setup,
    RobotSetup,
)
from experiments.physical_pick_up.stored_parts import StoredPartLocator
from experiments.physical_pick_up.objects import (
    ObjectChoice,
    ObjectDescription,
    ObjectGeometry,
    PickUpObject,
)
from semantic_digital_twin.datastructures.prefixed_name import PrefixedName
from semantic_digital_twin.part_finding.annotation_part_finder import (
    AnnotationPartFinder,
)
from semantic_digital_twin.semantic_annotations.mixins import (
    IsGraspable,
)
from semantic_digital_twin.semantic_annotations.part_whole.relationship import (
    HasParts,
)
from semantic_digital_twin.robots.robot_parts import AbstractRobot, Arm
from krrood_spatial_math.spatial_types import (
    HomogeneousTransformationMatrix3Dimensional,
    Point3Dimensional,
)
from semantic_digital_twin.world import World
from semantic_digital_twin.world_description.connections import Connection6DoF
from semantic_digital_twin.world_description.geometry import Box, Color, Mesh, Scale
from semantic_digital_twin.world_description.inertial_properties import (
    Inertial,
    InertiaTensor,
)
from semantic_digital_twin.world_description.shape_collection import ShapeCollection
from semantic_digital_twin.world_description.world_entity import Body


@dataclass
class PickUpScene:
    """
    A world holding a robot and an object that stands loose where the robot picks
    objects up.

    The object is a free body: nothing but contact holds it where it stands, and nothing
    but contact can lift it off.
    """

    object_description: ObjectDescription = field(
        default_factory=lambda: PickUpObject.BOWL.value
    )
    """
    The object to pick up.
    """

    robot_setup: RobotSetup = field(default_factory=PR2Setup)
    """
    The robot that picks the object up, and where the object stands for it.
    """

    floor_scale: Scale = field(default_factory=lambda: Scale(x=4.0, y=4.0, z=0.1))
    """
    Length, width and thickness of the floor.
    """

    drop_height: float = 0.002
    """
    How far above its surface the object starts, so that it is not spawned in contact.
    """

    part_finder: AnnotationPartFinder = field(default_factory=AnnotationPartFinder)
    """
    Finds the parts the object's annotation calls for, such as its handle or its rim,
    and splits each off into a body of its own.
    """

    world: World = field(init=False)
    """
    The world holding the robot and the object.
    """

    robot: AbstractRobot = field(init=False)
    """
    The robot, prepared for physical simulation.
    """

    pick_up_area: PickUpArea = field(init=False)
    """
    Where the object stands for the robot to pick it up.
    """

    graspable: IsGraspable = field(init=False)
    """
    The object, as what :attr:`object_description` says it is.
    """

    _footprint_middle: np.ndarray = field(init=False)
    """
    The middle of the object's footprint in its own frame, as x and y.
    """

    _lowest_point: float = field(init=False)
    """
    The height of the object's lowest point in its own frame.
    """

    def __post_init__(self):
        self.world = World()
        with self.world.modify_world():
            self.world.add_kinematic_structure_entity(
                kinematic_structure_entity=self._floor()
            )
        self.robot = self.robot_setup.spawn(self.world)
        self.pick_up_area = self.robot_setup.add_pick_up_area(self.world, self.robot)
        self.graspable = self._add_object()
        self.place_object(self.pick_up_area.middle())

    @property
    def arm(self) -> Arm:
        """
        :return: The arm that picks the object up.
        """
        return self.robot_setup.arm(self.robot)

    def place_object(self, placement: ObjectPlacement) -> None:
        """
        Put the object down where ``placement`` says.

        :param placement: Where the object is to stand.
        """
        middle = HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
            x=-self._footprint_middle[0], y=-self._footprint_middle[1]
        ).to_np()
        world_T_object = (
            HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                x=placement.x,
                y=placement.y,
                z=self.pick_up_area.height - self._lowest_point + self.drop_height,
                yaw=placement.yaw,
            ).to_np()
            @ middle
        )
        connection = self.graspable.root.parent_connection
        connection.origin = HomogeneousTransformationMatrix3Dimensional(
            world_T_object, reference_frame=self.world.root
        )

    def _floor(self) -> Body:
        """
        :return: The floor, a slab whose top is at height zero, so that an object
            dropped off its surface comes to rest on it.
        """
        body = Body(name=PrefixedName(name="floor"))
        slab = Box(
            origin=HomogeneousTransformationMatrix3Dimensional.from_xyz_rpy(
                z=-self.floor_scale.z / 2, reference_frame=body
            ),
            scale=self.floor_scale,
            color=Color(0.3, 0.3, 0.3, 1.0),
        )
        body.collision = ShapeCollection(shapes=[slab], reference_frame=body)
        body.visual = ShapeCollection(shapes=[slab], reference_frame=body)
        return body

    def _add_object(self) -> IsGraspable:
        """
        :return: The object, a free body, not yet placed.
        """
        description = self.object_description
        body = Body(name=PrefixedName(name=description.body_name))
        geometry = description.load_geometry()
        body.visual = ShapeCollection(
            shapes=[self._shape(geometry.visual, body)], reference_frame=body
        )
        body.inertial = self._object_inertial(geometry, body)
        self._footprint_middle = geometry.visual.bounds.mean(axis=0)[:2]
        graspable = description.semantic_annotation_type(root=body)
        with self.world.modify_world():
            connection = Connection6DoF.create_with_dofs(
                parent=self.world.root, child=body, world=self.world
            )
            self.world.add_connection(connection=connection)
            self.world.add_semantic_annotation(semantic_annotation=graspable)
        if isinstance(graspable, HasParts):
            self.part_finder.find_parts(whole=graspable)
        self._collide_as_nearest_convex_parts(graspable, geometry)
        self._lowest_point = min(
            float(split_body.collision.combined_mesh.bounds[0][2])
            for split_body in graspable.bodies
            if split_body.collision
        )
        return graspable

    def _collide_as_nearest_convex_parts(
        self, graspable: IsGraspable, geometry: ObjectGeometry
    ) -> None:
        """
        Let each of the object's bodies collide as the convex parts of the object that
        lie nearest to its piece of the shape, so that the object as a whole collides as
        its convex parts, whether or not parts were split off it.

        :param graspable: The object's annotation, its parts split off, its bodies
            without collision shapes.
        :param geometry: The object's geometry, its convex parts those of the whole.
        """
        bodies = graspable._distinct_bodies()
        centers = np.array([part.centroid for part in geometry.collision_parts])
        distances = np.array(
            [closest_point(body.visual.combined_mesh, centers)[1] for body in bodies]
        )
        nearest = distances.argmin(axis=0)
        for index, body in enumerate(bodies):
            body.collision = ShapeCollection(
                shapes=[
                    self._shape(part, body)
                    for part, body_index in zip(geometry.collision_parts, nearest)
                    if body_index == index
                ],
                reference_frame=body,
            )

    def _object_inertial(self, geometry: ObjectGeometry, body: Body) -> Inertial:
        """
        :param geometry: The object's geometry.
        :param body: The object's body, the frame of ``geometry``.
        :return: The inertial properties of an object of the described mass whose
            material is spread evenly over what it collides as: the convex hull of each
            of its convex parts.
        """
        mass = self.object_description.mass
        material = trimesh.util.concatenate(
            [part.convex_hull for part in geometry.collision_parts]
        )
        material.density = mass / material.volume
        return Inertial(
            mass=mass,
            center_of_mass=Point3Dimensional.from_iterable(
                data=material.center_mass, reference_frame=body
            ),
            inertia=InertiaTensor(data=material.moment_inertia),
        )

    @staticmethod
    def _shape(mesh: trimesh.Trimesh, body: Body) -> Mesh:
        """
        :param mesh: A mesh in the frame of ``body``.
        :param body: The body the shape belongs to.
        :return: The mesh as a shape of ``body``.
        """
        return Mesh.from_trimesh(
            mesh=mesh,
            origin=HomogeneousTransformationMatrix3Dimensional(reference_frame=body),
        )


# %% choosing a scene on the command line


@dataclass
class PickUpSceneChoice:
    """
    Lets a command line choose the scene: the object to pick up, as
    :class:`~experiments.physical_pick_up.objects.ObjectChoice` does, and the robot that
    picks it up.
    """

    parser: argparse.ArgumentParser
    """
    The command line's parser.
    """

    object_choice: ObjectChoice = field(init=False)
    """
    Chooses the object.
    """

    def __post_init__(self):
        self.object_choice = ObjectChoice(self.parser)

    def add_arguments(self) -> None:
        """
        Add the arguments choosing the scene to :attr:`parser`.
        """
        self.object_choice.add_arguments()
        self.parser.add_argument(
            "--stored-parts",
            type=Path,
            help="a directory of parts located before, answering the part queries of "
            "the object instead of the part finding server; an object without stored "
            "parts is taken to have none",
        )
        self.parser.add_argument(
            "--robot",
            choices=[robot.name.lower() for robot in PickUpRobot],
            default=PickUpRobot.PR2.name.lower(),
            help="the robot that picks the object up",
        )

    def scene(self, arguments: argparse.Namespace) -> PickUpScene:
        """
        :param arguments: The parsed command line.
        :return: The chosen scene.
        """
        part_finder = (
            AnnotationPartFinder()
            if arguments.stored_parts is None
            else AnnotationPartFinder(
                locator=StoredPartLocator(
                    directory=arguments.stored_parts, require_stored_answer=False
                )
            )
        )
        return PickUpScene(
            object_description=self.object_choice.description(arguments),
            robot_setup=PickUpRobot[arguments.robot.upper()].value,
            part_finder=part_finder,
        )
