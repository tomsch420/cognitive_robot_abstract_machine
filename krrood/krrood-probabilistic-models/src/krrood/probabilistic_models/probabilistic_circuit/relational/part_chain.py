"""
Chains over the parts of an ordered relation: the state of every part, a component of
the root of its class template, depends on the state of the part before it.
"""

from __future__ import annotations

import itertools
from dataclasses import dataclass

import numpy as np
from scipy.special import logsumexp

from krrood.probabilistic_models.probabilistic_circuit.relational.exceptions import (
    PartClassNotChainedError,
)

# %% states of parts


@dataclass(kw_only=True)
class PartState:
    """
    The state a part of an ordered relation is in.
    """

    part_class: type
    """
    The concrete class of the part.
    """

    state: int
    """
    The index of the component of the root of the template of the class that describes
    the part best.
    """


@dataclass(kw_only=True)
class StartingStates:
    """
    How likely the first part of a relation, of one class, is in each of its states.
    """

    part_class: type
    """
    The concrete class of the first part.
    """

    log_probabilities: np.ndarray
    """
    The log-probability of every state of the class.
    """


@dataclass(kw_only=True)
class ClassTransition:
    """
    How likely a part of one class is in each of its states, given the state of the part
    of another class before it.
    """

    previous_class: type
    """
    The concrete class of the part before.
    """

    next_class: type
    """
    The concrete class of the part after it.
    """

    log_probabilities: np.ndarray
    """
    The log-probability of every state of the next class (columns) given every state of
    the previous class (rows).
    """


# %% the chain of a relation


@dataclass(kw_only=True)
class PartChain:
    """
    The states of the parts of an ordered relation as a Markov chain: the first part's
    state is drawn from its starting states, every later part's state from the
    transition from the part before it.
    """

    starting_states: list[StartingStates]
    """
    The starting states of every class a first part can be of.
    """

    transitions: list[ClassTransition]
    """
    The transition between every two classes of consecutive parts.
    """

    @classmethod
    def from_state_sequences(
        cls,
        *,
        sequences: list[list[PartState]],
        number_of_states: dict[type, int],
        pseudo_count: float = 1.0,
    ) -> PartChain:
        """
        :param sequences: The states of the parts of every training instance, in the
            order of the relation.
        :param number_of_states: The number of states of every part class.
        :param pseudo_count: The count spread evenly over the states that start a chain,
            and over the states that follow every state, so states never seen
            together keep a small probability.
        :return: The chain with the smoothed frequencies of the sequences.
        """
        starting_counts = {
            part_class: np.full(count, pseudo_count / count)
            for part_class, count in number_of_states.items()
        }
        transition_counts = {
            (previous_class, next_class): np.full(
                (number_of_states[previous_class], number_of_states[next_class]),
                pseudo_count / number_of_states[next_class],
            )
            for previous_class, next_class in itertools.product(
                number_of_states, repeat=2
            )
        }
        for sequence in sequences:
            if not sequence:
                continue
            starting_counts[sequence[0].part_class][sequence[0].state] += 1
            for previous, following in itertools.pairwise(sequence):
                transition_counts[previous.part_class, following.part_class][
                    previous.state, following.state
                ] += 1
        return cls(
            starting_states=[
                StartingStates(
                    part_class=part_class,
                    log_probabilities=np.log(counts / counts.sum()),
                )
                for part_class, counts in starting_counts.items()
            ],
            transitions=[
                ClassTransition(
                    previous_class=previous_class,
                    next_class=next_class,
                    log_probabilities=np.log(counts)
                    - logsumexp(np.log(counts), axis=1, keepdims=True),
                )
                for (previous_class, next_class), counts in transition_counts.items()
            ],
        )

    def starting_states_of(self, *, part_class: type) -> StartingStates:
        """
        :param part_class: The concrete class of a first part.
        :return: Its starting states.
        :raises PartClassNotChainedError: If no part of the class was fitted.
        """
        for starting_states in self.starting_states:
            if starting_states.part_class is part_class:
                return starting_states
        raise PartClassNotChainedError(part_class=part_class)

    def transition_between(
        self, *, previous_class: type, next_class: type
    ) -> ClassTransition:
        """
        :param previous_class: The concrete class of a part.
        :param next_class: The concrete class of the part after it.
        :return: The transition between them.
        :raises PartClassNotChainedError: If no part of either class was fitted.
        """
        for transition in self.transitions:
            if (
                transition.previous_class is previous_class
                and transition.next_class is next_class
            ):
                return transition
        raise PartClassNotChainedError(part_class=next_class)
