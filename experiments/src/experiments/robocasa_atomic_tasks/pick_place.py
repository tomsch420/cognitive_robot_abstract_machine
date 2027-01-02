"""
A PR2 performs RoboCasa's pick and place tasks (``kitchen_pick_place.py``): it picks the
object RoboCasa names up and puts it down inside a fixture, on a counter, or on or in
another object.

Where the object may go is read off RoboCasa's own description of the kitchen: the
inside of a fixture as RoboCasa bounds it, the regions of a counter's top RoboCasa
places objects in, and the top of a receptacle.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, replace

import numpy as np
from typing_extensions import TYPE_CHECKING, Sequence

from experiments.robocasa_atomic_tasks.counter_to_oven import (
    MoveFromTheCounterOntoTheOvenTray,
)
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.from_above import Destination, MoveFromAbove
from experiments.robocasa_atomic_tasks.robocasa_names import (
    FixtureRegionPrefix,
    RoboCasaObjectName,
    SinkJoint,
)
from experiments.robocasa_atomic_tasks.sink import SinkActions
from experiments.robocasa_atomic_tasks.sink_to_plate import MoveFromTheSinkOntoAPlate
from experiments.robocasa_atomic_tasks.tasks import PickAndPlaceTask
from semantic_digital_twin.adapters.robocasa_dataset.mujoco_compat import (
    robocasa_version_assertions_relaxed,
)

with robocasa_version_assertions_relaxed():
    from robocasa.models.scenes.scene_registry import LayoutType

if TYPE_CHECKING:
    from robocasa.models.fixtures import Fixture

# %% how an object is moved


@dataclass(kw_only=True)
class PickAndPlaceFromAbove(PickAndPlaceTask, ABC):
    """
    Take the object from straight above and set it down at a destination open to above,
    when the episode is simulated physically.
    """

    touch_tolerance: float = 0.01
    """
    See :attr:`~experiments.robocasa_atomic_tasks.tasks.RoboCasaAtomicTask.
    touch_tolerance`.
    """

    tilts: tuple[float, ...] = (0.0, math.pi / 4)
    """
    See :attr:`~experiments.robocasa_atomic_tasks.from_above.MoveFromAbove.tilts`.
    """

    lean_when_setting_down: float = 0.0
    """
    See :attr:`~experiments.robocasa_atomic_tasks.from_above.MoveFromAbove.
    lean_when_setting_down`.
    """

    distance_of_the_entry: float = 0.0
    """
    See :attr:`~experiments.robocasa_atomic_tasks.from_above.MoveFromAbove.
    distance_of_the_entry`.
    """

    @abstractmethod
    def destination(self, episode: RoboCasaEpisode) -> Destination:
        """
        :param episode: The episode the task is performed in.
        :return: Where the object goes, as everything stands now.
        """

    def prepare(self, episode: RoboCasaEpisode) -> None:
        """
        Make way for taking the object; nothing unless a task has something in the way.

        :param episode: The episode the task is performed in.
        """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`PickAndPlaceTask.solve` in moving the object by
        :class:`~experiments.robocasa_atomic_tasks.from_above.MoveFromAbove` when the
        episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        self.prepare(episode)
        MoveFromAbove(
            episode=episode,
            graspable=episode.graspable(self.picked_object),
            find_destination=lambda: self.destination(episode),
            tilts=self.tilts,
            lean_when_setting_down=self.lean_when_setting_down,
            distance_of_the_entry=self.distance_of_the_entry,
        ).perform()


@dataclass(kw_only=True)
class AtAnOpenDrawer(PickAndPlaceFromAbove, ABC):
    """
    Pull the drawer RoboCasa left half open all the way out before taking the object, so
    that the hand fits between the drawer's front and the counter above it.
    """

    drawer_share: float = 0.95
    """
    The share of its travel the drawer is pulled out to.
    """

    back_off_distance: float = 0.3
    """
    How far the base backs off after letting go of the drawer, in metres.
    """

    def prepare(self, episode: RoboCasaEpisode) -> None:
        episode.lift_the_hand()
        for joint_name in episode.environment.drawer.door_joint_names:
            episode.operate(
                joint_name=joint_name,
                world_position=episode.joints.world_position_at_share(
                    joint_name, self.drawer_share
                ),
                back_off_distance=self.back_off_distance,
            )


# %% where an object goes


@dataclass
class IntoFixture(PickAndPlaceTask, ABC):
    """
    Put the object down inside a fixture.
    """

    margin: float = 0.02
    """
    How far the object stays from the sides of the inside, in metres.
    """

    dropped_in: bool = False
    """
    Whether the object is let go of at the top of the inside, to drop to its floor,
    rather than set down on the floor.
    """

    @abstractmethod
    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        """
        :param episode: The episode the task is performed in.
        :return: The fixture the object is put into.
        """

    def regions(self, episode: RoboCasaEpisode) -> Sequence[str] | None:
        """
        :param episode: The episode the task is performed in.
        :return: Which of the fixture's inside regions the object may go to; all if
            ``None``.
        """
        return None

    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        return episode.placement.inside(
            fixture=self.fixture(episode),
            body=episode.object_body(self.picked_object),
            region_names=self.regions(episode),
            margin=self.margin,
            dropped_in=self.dropped_in,
        )


@dataclass(kw_only=True)
class IntoFixtureFromAbove(PickAndPlaceFromAbove, IntoFixture, ABC):
    """
    Let the object down into a fixture open to above.
    """

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        fixture = self.fixture(episode)
        bounds = episode.placement.bounds_of_the_inside(
            fixture=fixture, region_names=self.regions(episode)
        )
        middle = (bounds.lower + bounds.upper) / 2
        middle[2] = bounds.upper[2] if self.dropped_in else bounds.lower[2]
        return Destination(
            bodies=episode.fixtures.bodies_of(fixture),
            spots=self.spots(episode) or [middle],
            bounds=bounds,
            highest_middle=float(bounds.upper[2]) if self.dropped_in else math.inf,
            lowest_middle=-math.inf if self.dropped_in else float(bounds.lower[2]),
        )


@dataclass
class OntoCounter(PickAndPlaceTask):
    """
    Put the object down on the counter RoboCasa refers to, near the robot.
    """

    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        return episode.placement.on_counter(
            episode.environment.counter,
            episode.object_body(self.picked_object),
            near=episode.point_in_front_of_the_robot(),
        )


@dataclass(kw_only=True)
class OntoCounterFromAbove(PickAndPlaceFromAbove, OntoCounter):
    """
    Let the object down onto the counter RoboCasa refers to.
    """

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        return Destination.from_counter(
            episode=episode,
            counter=episode.environment.counter,
            moved=episode.object_body(self.picked_object),
        )


@dataclass
class OntoReceptacle(PickAndPlaceTask):
    """
    Put the object down on or in another of the task's objects.
    """

    receptacle: RoboCasaObjectName = RoboCasaObjectName.CONTAINER
    """
    The object the moved object goes on or in.
    """

    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        return episode.placement.on_receptacle(episode.object_body(self.receptacle))


@dataclass(kw_only=True)
class OntoReceptacleFromAbove(PickAndPlaceFromAbove, OntoReceptacle):
    """
    Let the object down on or in another of the task's objects, which is open to above.
    """

    dropped_in: bool = False
    """
    See :attr:`~experiments.robocasa_atomic_tasks.from_above.Destination.dropped_in`.
    """

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        receptacle = episode.object_body(self.receptacle)
        return Destination(
            bodies=[
                body
                for body in episode.world.get_kinematic_structure_entities_of_branch(
                    root=receptacle
                )
                if body in episode.world.bodies_with_collision
            ],
            spots=[episode.placement.above_the_origin_of(receptacle=receptacle)],
            bounds=episode.placement.bounds_around_the_origin_of(receptacle=receptacle),
            dropped_in=self.dropped_in,
        )


@dataclass(kw_only=True)
class UnderACeiling(PickAndPlaceFromAbove, ABC):
    """
    Lean the hand far back towards the robot, so that hand and arm fit under the ceiling
    of the cabinet, microwave or fridge the object is taken from or put into.
    """

    tilts: tuple[float, ...] = (math.pi / 3, math.pi / 4, 5 * math.pi / 12)
    """
    Differs from :attr:`PickAndPlaceFromAbove.tilts` in never pointing straight down.
    """


@dataclass(kw_only=True)
class ReachingIntoAnOpening(PickAndPlaceFromAbove, ABC):
    """
    Take the object with the hand as upright as possible, as out of a bowl, and lean the
    hand back only to reach in below the ceiling of a cabinet, microwave or oven.
    """

    tilts: tuple[float, ...] = (0.0, math.pi / 4, math.pi / 9, math.pi / 3)
    """
    Differs from :attr:`PickAndPlaceFromAbove.tilts` in beginning upright and then trying
    several leans, which suit objects standing below a cabinet.
    """

    lean_when_setting_down: float = math.pi / 3
    """
    Differs from :attr:`PickAndPlaceFromAbove.lean_when_setting_down` in leaning the
    hand far enough back for hand and arm to fit in.
    """


# %% RoboCasa's pick and place tasks


@dataclass(kw_only=True)
class PickPlaceCounterToCabinet(ReachingIntoAnOpening, IntoFixtureFromAbove):
    """
    Take the object from the counter and put it inside the open cabinet.
    """

    distance_of_the_entry: float = 0.35
    """
    Differs from :attr:`PickAndPlaceFromAbove.distance_of_the_entry` in going in from in
    front of the cabinet, whose floor and shelves leave no other way.
    """

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.cab


@dataclass(kw_only=True)
class PickPlaceCabinetToCounter(UnderACeiling, OntoCounterFromAbove):
    """
    Take the object out of the open cabinet and put it on the counter.
    """


@dataclass
class PickPlaceCounterToSink(IntoFixtureFromAbove):
    """
    Take the object from the counter and drop it into the sink from just above its rim.
    """

    dropped_in: bool = True

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.sink

    def spots(self, episode: RoboCasaEpisode) -> list[np.ndarray]:
        """
        Differs from :meth:`IntoFixture.spots` in leaving out the spots below the spout,
        unless there are no others.
        """
        spout = SinkActions(episode=episode).part_moved_by(joint=SinkJoint.SPOUT)
        return episode.placement.inside(
            fixture=self.fixture(episode),
            body=episode.object_body(self.picked_object),
            margin=self.margin,
            dropped_in=self.dropped_in,
            in_the_way=[spout],
        ) or super().spots(episode)

    def prepare(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`PickAndPlaceFromAbove.prepare` in lifting the hand out of
        the basin.
        """
        sink = SinkActions(episode=episode)
        if sink.hand_is_in_the_basin:
            episode.run([sink.lift_the_hand_out()]).raise_if_failed()


@dataclass
class PickPlaceSinkToCounter(OntoReceptacle):
    """
    Take the object out of the sink and put it on the plate on the counter.
    """

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`PickAndPlaceTask.solve` in swinging the sink's spout out of
        the way first, trying again to take the object out where it stays in the sink,
        and dropping it onto the plate, see :class:`~experiments.robocasa_atomic_tasks.s
        ink_to_plate.MoveFromTheSinkOntoAPlate`.
        """
        sink = episode.environment.sink
        spout_name = f"{sink.naming_prefix}{SinkJoint.SPOUT}"
        MoveFromTheSinkOntoAPlate(
            episode=episode,
            graspable=episode.graspable(self.picked_object),
            plate=episode.object_body(self.receptacle),
            basin=episode.world.get_body_by_name(name=sink.root_body),
            spout=episode.joints.part_moved_by(spout_name).root,
            spout_joint=episode.joints.connection(spout_name),
        ).perform()


@dataclass(kw_only=True)
class PickPlaceCounterToMicrowave(ReachingIntoAnOpening, OntoReceptacleFromAbove):
    """
    Take the object from the counter and put it on the plate in the open microwave.
    """


@dataclass(kw_only=True)
class PickPlaceMicrowaveToCounter(UnderACeiling, OntoReceptacleFromAbove):
    """
    Take the object from the plate in the open microwave and put it on the plate on the
    counter.
    """


@dataclass
class PickPlaceCounterToOven(OntoReceptacle):
    """
    Take the object from the counter and put it on the tray in the open oven; in layout
    2, since layout 1 has no oven.
    """

    layout: LayoutType = LayoutType.LAYOUT002
    receptacle: RoboCasaObjectName = RoboCasaObjectName.OVEN_TRAY

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Differs from :meth:`PickAndPlaceTask.solve` in moving the object from its plate
        onto the tray by :class:`~experiments.robocasa_atomic_tasks.counter_to_oven.Move
        FromTheCounterOntoTheOvenTray` when the episode is simulated physically.
        """
        if not episode.physically_simulated:
            super().solve(episode)
            return
        MoveFromTheCounterOntoTheOvenTray(
            episode=episode,
            graspable=episode.graspable(self.picked_object),
            plate=episode.object_body(RoboCasaObjectName.OBJECT_CONTAINER),
            tray=episode.object_body(self.receptacle),
            oven=episode.fixture_body(episode.environment.oven),
        ).perform()


@dataclass
class PickPlaceCounterToStove(OntoReceptacleFromAbove):
    """
    Take the food from the plate on the counter and put it in the pan on the stove.
    """


@dataclass
class PickPlaceStoveToCounter(OntoReceptacleFromAbove):
    """
    Take the food out of the pan on the stove and put it on the plate on the counter.
    """


@dataclass(kw_only=True)
class PickPlaceToasterToCounter(OntoReceptacleFromAbove):
    """
    Take the toasted item out of the toaster and put it on the plate.
    """

    tilts: tuple[float, ...] = (math.pi / 3, 5 * math.pi / 12, math.pi / 4)
    """
    Leans back all the time, since the appliance stands below a cabinet.
    """

    receptacle: RoboCasaObjectName = RoboCasaObjectName.PLATE


@dataclass(kw_only=True)
class PickPlaceCounterToToasterOven(ReachingIntoAnOpening, IntoFixtureFromAbove):
    """
    Take the object from the counter and put it on the rack or tray of the toaster oven
    RoboCasa slid out.
    """

    lean_when_setting_down: float = math.pi / 4
    """
    Differs from :attr:`ReachingIntoAnOpening.lean_when_setting_down` in leaning less,
    since the rack or tray stands out in front of the oven.
    """

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.toaster_oven

    def regions(self, episode: RoboCasaEpisode) -> Sequence[str] | None:
        return [episode.environment.chosen_toaster_receptacle]

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        """
        :return: The rack or tray alone, which stands out in front of the oven.
        """
        name = episode.environment.chosen_toaster_receptacle
        [slid_out] = [
            body
            for body in episode.fixtures.bodies_of(self.fixture(episode))
            if body.name.name.endswith(name)
        ]
        bounds = episode.bounds.of_body(slid_out)
        middle = (bounds.lower + bounds.upper) / 2
        return Destination(
            bodies=[slid_out],
            spots=[middle],
            bounds=bounds,
            lowest_middle=float(bounds.lower[2]),
        )


@dataclass(kw_only=True)
class PickPlaceToasterOvenToCounter(OntoReceptacleFromAbove):
    """
    Take the object from the toaster oven's tray and put it on the plate on the counter.
    """

    tilts: tuple[float, ...] = (math.pi / 4, math.pi / 3)
    """
    Leans back all the time, since the appliance stands below a cabinet.
    """


@dataclass(kw_only=True)
class PickPlaceCounterToStandMixer(IntoFixtureFromAbove):
    """
    Take the object from the counter and drop it into the stand mixer's bowl.
    """

    dropped_in: bool = True
    margin: float = 0.0

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.stand_mixer

    def regions(self, episode: RoboCasaEpisode) -> Sequence[str] | None:
        return [FixtureRegionPrefix.STAND_MIXER_BOWL]


@dataclass(kw_only=True)
class PickPlaceFridgeShelfToDrawer(UnderACeiling, IntoFixtureFromAbove):
    """
    Take the object from a shelf of the fridge and put it into the fridge's top drawer,
    which RoboCasa opened.
    """

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.fridge

    def regions(self, episode: RoboCasaEpisode) -> Sequence[str] | None:
        drawers = sorted(
            name
            for name in episode.environment.fridge.get_int_sites(relative=False)
            if name.startswith(FixtureRegionPrefix.FRIDGE_DRAWER)
        )
        return drawers[-1:]


@dataclass(kw_only=True)
class PickPlaceFridgeDrawerToShelf(ReachingIntoAnOpening, IntoFixtureFromAbove):
    """
    Take the object out of the fridge's open drawer and put it on a shelf of the fridge.
    """

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.fridge

    def regions(self, episode: RoboCasaEpisode) -> Sequence[str] | None:
        return [
            name
            for name in episode.environment.fridge.get_int_sites(relative=False)
            if name.startswith(FixtureRegionPrefix.FRIDGE_SHELF)
        ]


@dataclass(kw_only=True)
class PickPlaceCounterToDrawer(AtAnOpenDrawer, IntoFixtureFromAbove):
    """
    Take the object from the counter and drop it into the open drawer from just above
    it.
    """

    dropped_in: bool = True

    steps_sideways: tuple[float, ...] = (0.0, 0.05, -0.05)
    """
    How far beside the middle of the drawer the object is dropped in one attempt after
    another, in metres.
    """

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.drawer

    def destination(self, episode: RoboCasaEpisode) -> Destination:
        """
        Differs from :meth:`IntoFixtureFromAbove.destination` in dropping the object
        where the drawer stands out from under the counter, clear of it.
        """
        destination = super().destination(episode)
        counter = episode.fixtures.bodies_of(episode.environment.counter)
        forward = episode.stands.kitchen_direction
        sideways = np.cross([0.0, 0.0, 1.0], forward)
        boxes = [episode.bounds.of_body(body) for body in counter]
        edge = min(min(box.lower @ forward, box.upper @ forward) for box in boxes)
        inside = destination.bounds
        front = min(inside.lower @ forward, inside.upper @ forward)
        middle = (inside.lower + inside.upper) / 2
        middle += ((front + edge) / 2 - middle @ forward) * forward
        middle[2] = inside.upper[2]
        return replace(
            destination,
            spots=[middle + step * sideways for step in self.steps_sideways],
            avoided_bodies=counter,
        )


@dataclass(kw_only=True)
class PickPlaceDrawerToCounter(AtAnOpenDrawer, OntoCounterFromAbove):
    """
    Take the object out of the open drawer and put it on the counter.
    """


@dataclass(kw_only=True)
class PickPlaceCounterToBlender(IntoFixtureFromAbove):
    """
    Take the object from the counter and drop it into the blender's jar.
    """

    tilts: tuple[float, ...] = (math.pi / 4, math.pi / 3)
    """
    Leans back all the time, since the appliance stands below a cabinet.
    """

    margin: float = 0.0

    def fixture(self, episode: RoboCasaEpisode) -> Fixture:
        return episode.environment.blender


@dataclass
class CheesyBread(OntoReceptacleFromAbove):
    """
    Take the wedge of cheese and put it on the slice of bread on the cutting board.
    """

    picked_object: RoboCasaObjectName = RoboCasaObjectName.CHEESE
    receptacle: RoboCasaObjectName = RoboCasaObjectName.BREAD


@dataclass
class MakeIcedCoffee(OntoReceptacleFromAbove):
    """
    Take an ice cube from the bowl and drop it into the glass of coffee.
    """

    picked_object: RoboCasaObjectName = RoboCasaObjectName.ICE_CUBE
    receptacle: RoboCasaObjectName = RoboCasaObjectName.CUP
    dropped_in: bool = True
    """
    See :attr:`OntoReceptacleFromAbove.dropped_in`.
    """


@dataclass
class PackDessert(OntoReceptacleFromAbove):
    """
    Take the dessert and put it into the container holding the cooked food.
    """

    picked_object: RoboCasaObjectName = RoboCasaObjectName.DESSERT
    receptacle: RoboCasaObjectName = RoboCasaObjectName.COOKED_FOOD_CONTAINER
