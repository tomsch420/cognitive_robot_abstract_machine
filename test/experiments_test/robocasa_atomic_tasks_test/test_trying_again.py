"""
Tests of how picks from above and pushes choose what to try next and notice that nothing
is left to do.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import pytest

pytest.importorskip("robosuite", reason="robosuite is not installed")

from experiments.robocasa_atomic_tasks.exceptions import NoGraspFromStraightAbove
from experiments.robocasa_atomic_tasks.from_above import Destination, MoveFromAbove
from experiments.robocasa_atomic_tasks.push_down import PushDown
from semantic_digital_twin.world_description.geometry import CoordinateBounds

# %% an episode whose object fits the gripper only in some ways


@dataclass(kw_only=True)
class Named:
    """
    Mimics whatever has a name.
    """

    name: Named | str
    """
    The name.
    """


@dataclass(kw_only=True)
class Rooted:
    """
    Mimics an annotation of a body.
    """

    root: Named = field(default_factory=lambda: Named(name=Named(name="object")))
    """
    The body.
    """


@dataclass(kw_only=True)
class GraspsAtOneLean:
    """
    Mimics the search for grasps of an object that fits the gripper at one lean only.
    """

    lean: float
    """
    The lean of the hand at which the object fits, in radians.
    """

    squareness: float
    """
    How squarely the fingers meet the sides of the object there.
    """

    def from_straight_above_where_narrow(
        self, *, tilt: float, least_squareness: float, **_: object
    ) -> list[str]:
        """
        :param tilt: The lean of the hand.
        :param least_squareness: How squarely the fingers have to meet the object.
        :return: One grasp where the object fits, none elsewhere.
        """
        fits = tilt == self.lean and self.squareness >= least_squareness
        return ["grasp"] if fits else []


@dataclass(kw_only=True)
class Hand:
    """
    Mimics an end effector.
    """

    separation_when_open: float = 0.08
    """
    How far apart the open fingertips stand, in metres.
    """


@dataclass(kw_only=True)
class ArmOfAHand:
    """
    Mimics an arm.
    """

    end_effector: Hand = field(default_factory=Hand)
    """
    The hand.
    """


@dataclass(kw_only=True)
class EpisodeWithGrasps:
    """
    Mimics an episode as far as choosing a grasp needs one.
    """

    grasps: GraspsAtOneLean
    """
    The search for grasps.
    """

    arm: ArmOfAHand = field(default_factory=ArmOfAHand)
    """
    The arm.
    """


def move_of_an_object_that_fits_at(
    *, lean: float, squareness: float, tilts: tuple[float, ...]
) -> MoveFromAbove:
    """
    :param lean: The lean at which the object fits.
    :param squareness: How squarely the fingers meet it there.
    :param tilts: The leans the move tries.
    :return: The move.
    """
    return MoveFromAbove(
        episode=EpisodeWithGrasps(
            grasps=GraspsAtOneLean(lean=lean, squareness=squareness)
        ),
        graspable=Rooted(),
        find_destination=list,
        tilts=tilts,
    )


# %% choosing the lean


@pytest.mark.parametrize("attempt", [0, 1, 2])
def test_every_attempt_finds_the_only_lean_the_object_fits_at(attempt: int):
    lean = math.pi / 4
    move = move_of_an_object_that_fits_at(
        lean=lean, squareness=1.0, tilts=(0.0, lean, math.pi / 3)
    )

    assert move.tilt_and_grasps(attempt=attempt) == (lean, ["grasp"])


def test_a_less_square_grasp_is_taken_where_there_is_no_square_one():
    strict, lenient = 0.85, 0.6
    move = move_of_an_object_that_fits_at(lean=0.0, squareness=lenient, tilts=(0.0,))
    move.accepted_squareness = (strict, lenient)

    assert move.tilt_and_grasps(attempt=0) == (0.0, ["grasp"])


def test_an_object_that_fits_at_no_lean_is_reported():
    move = move_of_an_object_that_fits_at(
        lean=math.pi / 2, squareness=1.0, tilts=(0.0, math.pi / 4)
    )

    with pytest.raises(NoGraspFromStraightAbove):
        move.tilt_and_grasps(attempt=0)


# %% noticing that a part is down


@dataclass(kw_only=True)
class JointAtAPosition:
    """
    Mimics a joint.
    """

    position: float
    """
    Where the joint is.
    """


@dataclass(kw_only=True)
class JointsOfOne:
    """
    Mimics the joints of an episode that has only one.
    """

    joint: JointAtAPosition
    """
    The joint.
    """

    def connection(self, name: str) -> JointAtAPosition:
        """
        :param name: Any name.
        :return: The joint.
        """
        return self.joint


@dataclass(kw_only=True)
class EpisodeWithAJoint:
    """
    Mimics an episode as far as telling whether a part is down needs one.
    """

    joints: JointsOfOne
    """
    The joints.
    """


@pytest.mark.parametrize(
    "position, is_down",
    [(1.0, False), (0.2, False), (0.0, True), (-0.01, True)],
    ids=["untouched", "short of the goal", "at the goal", "past the goal"],
)
def test_a_part_is_down_once_its_joint_came_to_the_goal(position: float, is_down: bool):
    joint = JointAtAPosition(position=1.0)
    push = PushDown(
        episode=EpisodeWithAJoint(joints=JointsOfOne(joint=joint)),
        joint_name="lid",
        goal_position=0.0,
    )

    joint.position = position

    assert push.is_down == is_down


# %% telling whether an object is where it was dropped


@pytest.mark.parametrize(
    "height, is_inside", [(0.1, True), (0.5, False)], ids=["in the bowl", "on its lid"]
)
def test_an_object_dropped_in_has_to_lie_below_the_rim(height: float, is_inside: bool):
    rim = 0.2
    bowl = Destination(
        bodies=[],
        spots=[],
        bounds=CoordinateBounds(
            lower=np.array([-0.1, -0.1, 0.0]), upper=np.array([0.1, 0.1, rim])
        ),
        highest_middle=rim,
    )
    size = np.array([0.02, 0.02, 0.02])
    middle = np.array([0.0, 0.0, height])

    assert (
        bowl.lies_below(
            object_bounds=CoordinateBounds(lower=middle - size, upper=middle + size)
        )
        == is_inside
    )


@pytest.mark.parametrize(
    "height, is_inside",
    [(0.1, False), (0.5, True)],
    ids=["in the drawer below", "on the shelf"],
)
def test_an_object_has_to_lie_above_the_floor_of_its_shelf(
    height: float, is_inside: bool
):
    floor = 0.4
    shelf = Destination(
        bodies=[],
        spots=[],
        bounds=CoordinateBounds(
            lower=np.array([-0.1, -0.1, floor]), upper=np.array([0.1, 0.1, 0.8])
        ),
        lowest_middle=floor,
    )
    size = np.array([0.02, 0.02, 0.02])
    middle = np.array([0.0, 0.0, height])

    assert (
        shelf.lies_below(
            object_bounds=CoordinateBounds(lower=middle - size, upper=middle + size)
        )
        == is_inside
    )
