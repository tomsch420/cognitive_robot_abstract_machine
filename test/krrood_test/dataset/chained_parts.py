"""
Shelves whose boards follow from the board below them: their colours alternate, which
no model that draws the boards independently of each other, given the shelf, can draw.
"""

from __future__ import annotations

import enum
from dataclasses import dataclass

import numpy as np

# %% boards of a shelf, from the bottom up


class BoardColour(enum.Enum):
    """
    The finish of a board.
    """

    LIGHT = enum.auto()
    """
    A light, thin board.
    """

    DARK = enum.auto()
    """
    A dark, thick board.
    """


@dataclass(kw_only=True, eq=False)
class Board:
    """
    A board of a shelf.
    """

    colour: BoardColour
    """
    The finish of the board, the other one than that of the board below it.
    """

    thickness: float
    """
    The thickness of the board, in centimetres, which its finish decides.
    """


@dataclass(kw_only=True, eq=False)
class Shelf:
    """
    A shelf of boards stacked from the bottom up.
    """

    width: float
    """
    The width of the shelf, in centimetres.
    """

    boards: list[Board]
    """
    The boards, from the bottom up.
    """


# %% making shelves


@dataclass(kw_only=True)
class ShelfMaker:
    """
    Makes shelves of two to four boards whose finishes alternate from the bottom up,
    starting with either finish.
    """

    light_thickness: float = 1.8
    """
    The thickness of a light board, in centimetres.
    """

    dark_thickness: float = 3.0
    """
    The thickness of a dark board, in centimetres.
    """

    def shelves(self, *, count: int, seed: int) -> list[Shelf]:
        """
        :param count: The number of shelves.
        :param seed: The seed of the random choices.
        :return: The shelves.
        """
        generator = np.random.default_rng(seed)
        return [
            self.shelf(
                width=float(generator.uniform(60.0, 100.0)),
                number_of_boards=int(generator.integers(2, 5)),
                first_colour=BoardColour.LIGHT
                if generator.random() < 0.5
                else BoardColour.DARK,
                generator=generator,
            )
            for _ in range(count)
        ]

    def shelf(
        self,
        *,
        width: float,
        number_of_boards: int,
        first_colour: BoardColour,
        generator: np.random.Generator,
    ) -> Shelf:
        """
        :param width: The width of the shelf, in centimetres.
        :param number_of_boards: The number of boards.
        :param first_colour: The finish of the bottom board.
        :param generator: The source of the small variations of the thicknesses.
        :return: The shelf, its finishes alternating from the bottom up.
        """
        other_colour = {
            BoardColour.LIGHT: BoardColour.DARK,
            BoardColour.DARK: BoardColour.LIGHT,
        }
        colours = [first_colour]
        for _ in range(number_of_boards - 1):
            colours.append(other_colour[colours[-1]])
        thickness = {
            BoardColour.LIGHT: self.light_thickness,
            BoardColour.DARK: self.dark_thickness,
        }
        return Shelf(
            width=width,
            boards=[
                Board(
                    colour=colour,
                    thickness=thickness[colour] + float(generator.normal(0.0, 0.05)),
                )
                for colour in colours
            ],
        )
