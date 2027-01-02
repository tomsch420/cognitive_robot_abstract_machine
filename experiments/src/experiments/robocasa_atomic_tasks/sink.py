"""
The robot performs RoboCasa's sink tasks (``kitchen_sink.py``): it moves the faucet's
handle with one finger and turns the spout with the side of the gripper.
"""

from __future__ import annotations

import logging
from abc import ABC, abstractmethod
from dataclasses import dataclass

from coraplex.plans.executors import PlanOutcome
from cramph.node import StatechartNode
from experiments.robocasa_atomic_tasks.episode import RoboCasaEpisode
from experiments.robocasa_atomic_tasks.robocasa_names import (
    SinkJoint,
    SpoutSide,
    WaterTemperature,
)
from experiments.robocasa_atomic_tasks.sink_actions import (
    FaucetIsOn,
    LiftTheHandOutOfTheSinkAction,
    TurnOffTheFaucetWithAFingerAction,
    TurnOnTheFaucetWithAFingerAction,
    TurnTheSpoutWithTheGripperAction,
    TurnTheWaterColdWithAFingerAction,
    TurnTheWaterHotWithAFingerAction,
)
from experiments.robocasa_atomic_tasks.tasks import JointGoal, JointGoalTask
from krrood.entity_query_language.factories import evaluate_condition, variable
from semantic_digital_twin.reasoning.predicates import InsideOf
from semantic_digital_twin.world_description.connections import ActiveConnection1DOF
from semantic_digital_twin.world_description.world_entity import Body

logger = logging.getLogger(__name__)

# %% the actions at the sink of an episode


@dataclass(kw_only=True)
class SinkActions:
    """
    Creates the actions at the sink of an episode, with their parameters at their
    defaults, and performs them.
    """

    episode: RoboCasaEpisode
    """
    The episode whose kitchen holds the sink.
    """

    def joint_name(self, *, joint: SinkJoint) -> str:
        """
        :param joint: One of the sink's joints.
        :return: The name RoboCasa gives it.
        """
        return f"{self.episode.environment.sink.naming_prefix}{joint}"

    def connection(self, *, joint: SinkJoint) -> ActiveConnection1DOF:
        """
        :param joint: One of the sink's joints.
        :return: The connection the world models it as.
        """
        return self.episode.joints.connection(self.joint_name(joint=joint))

    def part_moved_by(self, *, joint: SinkJoint) -> Body:
        """
        :param joint: One of the sink's joints.
        :return: The body hanging from it, such as the faucet's handle.
        """
        return self.episode.joints.part_moved_by(self.joint_name(joint=joint)).root

    @property
    def basin(self) -> Body:
        """
        :return: The sink's basin.
        """
        return self.episode.world.get_body_by_name(
            name=self.episode.environment.sink.root_body
        )

    @property
    def hand_is_in_the_basin(self) -> bool:
        """
        :return: Whether a body of the gripper is inside the basin.
        """
        hand = variable(Body, self.episode.arm.end_effector.bodies_with_collision)
        return evaluate_condition(InsideOf(body=hand, other=self.basin))

    @property
    def water_runs(self) -> bool:
        """
        :return: Whether water runs from the faucet.
        """
        return FaucetIsOn(lift_joint=self.connection(joint=SinkJoint.HANDLE))()

    def lift_the_hand_out(self) -> LiftTheHandOutOfTheSinkAction:
        """
        :return: A new action lifting the hand out of the sink.
        """
        return LiftTheHandOutOfTheSinkAction(arm=self.episode.arm, basin=self.basin)

    def turn_on_the_faucet(self) -> TurnOnTheFaucetWithAFingerAction:
        """
        :return: A new action turning the faucet on.
        """
        return TurnOnTheFaucetWithAFingerAction(
            arm=self.episode.arm,
            handle=self.part_moved_by(joint=SinkJoint.HANDLE),
            lift_joint=self.connection(joint=SinkJoint.HANDLE),
            temperature_joint=self.connection(joint=SinkJoint.TEMPERATURE_HANDLE),
            basin=self.basin,
        )

    def turn_off_the_faucet(self) -> TurnOffTheFaucetWithAFingerAction:
        """
        :return: A new action turning the faucet off.
        """
        return TurnOffTheFaucetWithAFingerAction(
            arm=self.episode.arm,
            handle=self.part_moved_by(joint=SinkJoint.HANDLE),
            lift_joint=self.connection(joint=SinkJoint.HANDLE),
            basin=self.basin,
        )

    def turn_the_water_hot(self) -> TurnTheWaterHotWithAFingerAction:
        """
        :return: A new action turning the water hot.
        """
        return TurnTheWaterHotWithAFingerAction(
            arm=self.episode.arm,
            handle=self.part_moved_by(joint=SinkJoint.HANDLE),
            lift_joint=self.connection(joint=SinkJoint.HANDLE),
            temperature_joint=self.connection(joint=SinkJoint.TEMPERATURE_HANDLE),
            basin=self.basin,
        )

    def turn_the_water_cold(self) -> TurnTheWaterColdWithAFingerAction:
        """
        :return: A new action turning the water cold.
        """
        return TurnTheWaterColdWithAFingerAction(
            arm=self.episode.arm,
            handle=self.part_moved_by(joint=SinkJoint.HANDLE),
            lift_joint=self.connection(joint=SinkJoint.HANDLE),
            temperature_joint=self.connection(joint=SinkJoint.TEMPERATURE_HANDLE),
            basin=self.basin,
        )

    def turn_the_spout(
        self, *, goal_position: float
    ) -> TurnTheSpoutWithTheGripperAction:
        """
        :param goal_position: The position the spout is turned to, in radians.
        :return: A new action turning the spout there.
        """
        return TurnTheSpoutWithTheGripperAction(
            arm=self.episode.arm,
            spout=self.part_moved_by(joint=SinkJoint.SPOUT),
            spout_joint=self.connection(joint=SinkJoint.SPOUT),
            goal_position=goal_position,
            basin=self.basin,
        )

    def perform(self, *, action: StatechartNode) -> PlanOutcome:
        """
        Lift the hand out of the basin if it is in it, then perform `action`, each as a
        plan of its own.

        :param action: An action that starts with the hand out of the basin.
        :return: How the last plan run ended; `action` is not run if lifting the hand
            out failed.
        """
        if not self.hand_is_in_the_basin:
            return self.episode.run([action])
        return self.episode.run_steps_in_turn([self.lift_the_hand_out, lambda: action])


# %% tasks performed by one action at the sink


@dataclass
class SinkTask(JointGoalTask, ABC):
    """
    A sink task accomplished by one action at the sink, performed with the buffer zones
    scaled towards the part its joint moves, see
    :meth:`JointGoalTask.buffer_zones_scaled_towards_the_part_moved`.
    """

    touch_tolerance: float = 0.005
    """
    Differs from :attr:`~experiments.robocasa_atomic_tasks.tasks.RoboCasaAtomicTask.
    touch_tolerance` in letting the arm brush the spout it works beside.
    """

    maximum_number_of_attempts: int = 3
    """
    How often the action is performed before giving up.
    """

    sufficient_share: float = 0.9
    """
    Which share of its way to the goal the joint has to have gone for the task to be
    done although the hand could not withdraw as planned.
    """

    @abstractmethod
    def create_action(self, *, sink: SinkActions, goal: JointGoal) -> StatechartNode:
        """
        :param sink: The actions at the sink of the episode.
        :param goal: The joint the action moves and the position asked for.
        :return: A new action accomplishing the task.
        """

    def perform(self, *, sink: SinkActions, action: StatechartNode) -> PlanOutcome:
        """
        Perform an action that accomplishes the task, see :meth:`SinkActions.perform`.

        :param sink: The actions at the sink of the episode.
        :param action: The action, such as :meth:`create_action` makes it.
        :return: How the last plan run ended.
        """
        return sink.perform(action=action)

    def solve(self, episode: RoboCasaEpisode) -> None:
        """
        Perform the action, freeing the robot and performing it again as long as it
        fails before the joint is near its goal.
        """
        sink = SinkActions(episode=episode)
        [goal] = self.joint_goals(episode)
        joint = episode.joints.connection(goal.joint_name)
        way = abs(goal.world_position - joint.position)
        with self.buffer_zones_scaled_towards_the_part_moved(
            episode=episode, goal=goal
        ):
            for attempt in range(self.maximum_number_of_attempts):
                outcome = self.perform(
                    sink=sink, action=self.create_action(sink=sink, goal=goal)
                )
                if outcome.succeeded:
                    return
                logger.warning(
                    "Attempt %d at %s failed: %s",
                    attempt + 1,
                    goal.joint_name,
                    outcome.failure,
                )
                episode.get_clear()
                way_left = abs(goal.world_position - joint.position)
                if way_left <= (1.0 - self.sufficient_share) * way:
                    return
        outcome.raise_if_failed()


# %% the faucet's handle


@dataclass
class TurnOnSinkFaucet(SinkTask):
    """
    Lift the faucet's handle with one finger until the water runs.
    """

    handle_position: float = 0.47
    """
    Where the handle is lifted to, in radians: RoboCasa counts the water running above
    0.4 rad, and the handle stops at 0.5 rad.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        name = f"{episode.environment.sink.naming_prefix}{SinkJoint.HANDLE}"
        return [
            JointGoal(
                name, episode.joints.world_position_of(name, self.handle_position)
            )
        ]

    def create_action(self, *, sink: SinkActions, goal: JointGoal) -> StatechartNode:
        return sink.turn_on_the_faucet()


@dataclass
class TurnOffSinkFaucet(TurnOnSinkFaucet):
    """
    Push the faucet's handle down with one finger until the water stops.
    """

    handle_position: float = 0.0

    def create_action(self, *, sink: SinkActions, goal: JointGoal) -> StatechartNode:
        return sink.turn_off_the_faucet()


@dataclass
class AdjustWaterTemperature(SinkTask):
    """
    Swing the running faucet's handle towards hot or cold, as RoboCasa asks, as far as
    it goes, moving it with one finger of the open gripper and the base.
    """

    hot_share: float = 0.8
    """
    How far along the temperature range the handle is aimed for hot water; RoboCasa
    counts the water hot from 0.6 and cold up to 0.4.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        environment = episode.environment
        name = f"{environment.sink.naming_prefix}{SinkJoint.TEMPERATURE_HANDLE}"
        share = (
            self.hot_share
            if environment.target_temp_state == WaterTemperature.HOT
            else 1.0 - self.hot_share
        )
        return [JointGoal(name, episode.joints.world_position_along_range(name, share))]

    def create_action(self, *, sink: SinkActions, goal: JointGoal) -> StatechartNode:
        if sink.episode.environment.target_temp_state == WaterTemperature.HOT:
            return sink.turn_the_water_hot()
        return sink.turn_the_water_cold()

    def perform(self, *, sink: SinkActions, action: StatechartNode) -> PlanOutcome:
        """
        Differs from :meth:`SinkTask.perform` in turning the faucet on again afterwards
        when swinging the handle tilted it down far enough to stop the water.
        """
        outcome = super().perform(sink=sink, action=action)
        if not outcome.succeeded or sink.water_runs:
            return outcome
        return sink.perform(action=sink.turn_on_the_faucet())


# %% the spout


@dataclass
class TurnSinkSpout(SinkTask):
    """
    Swing the spout to the side RoboCasa asks for by pressing the side of the gripper
    against it.
    """

    spout_position: float = 0.8
    """
    How far the spout is swung, in radians: RoboCasa counts it turned to a side from pi
    / 6 on, and it stops at 1.05 rad either way.
    """

    def joint_goals(self, episode: RoboCasaEpisode) -> list[JointGoal]:
        environment = episode.environment
        name = f"{environment.sink.naming_prefix}{SinkJoint.SPOUT}"
        sign = 1.0 if environment.behavior == SpoutSide.RIGHT else -1.0
        return [
            JointGoal(
                name, episode.joints.world_position_of(name, sign * self.spout_position)
            )
        ]

    def create_action(self, *, sink: SinkActions, goal: JointGoal) -> StatechartNode:
        return sink.turn_the_spout(goal_position=goal.world_position)
