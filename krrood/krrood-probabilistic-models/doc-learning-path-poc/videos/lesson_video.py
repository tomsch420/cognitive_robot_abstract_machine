"""
What every video of the learning path shares: the chart of the cup sightings, formulas,
and a lesson's scenes (title, the chapters that explain it, what comes next) made into
one video.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from datetime import timedelta
from pathlib import Path

import numpy as np
from manim import (
    DOWN,
    LEFT,
    UP,
    Axes,
    Create,
    Dot,
    FadeIn,
    GrowFromEdge,
    LaggedStart,
    Rectangle,
    VGroup,
    VMobject,
)

from krrollywood.animation import AnimatedScene
from krrollywood.manim_drawing import (
    ManimAnimationStep,
    ManimFormula,
    ManimHeadline,
    ManimRenderer,
    ManimScenePainting,
)
from krrollywood.manim_paintings import ManimTitleCard
from krrollywood.narration import NarratedLine, NarratedScene, Storyboard
from krrollywood.overlays import ProgressBar
from krrollywood.production import VideoProduction
from krrollywood.speech import KokoroTextToSpeech
from krrollywood.theme import PredefinedVideoTheme, VideoTheme
from krrollywood.timeline import TimelineStyle, Transition
from krrood_image.color import Color
from krrood.probabilistic_models.probabilistic_model import ProbabilisticModel

BOOK_FOLDER = Path(__file__).resolve().parents[1]
"""
The folder of the book, whose ``running_example`` the videos draw.
"""

sys.path.insert(0, str(BOOK_FOLDER))

NARROW_COLOR = Color.from_hexadecimal(hexadecimal_color="#B42318")
"""
The colour of a narrow candidate curve, in the videos and on the pages.
"""

BROAD_COLOR = Color.from_hexadecimal(hexadecimal_color="#1D4ED8")
"""
The colour of a broad candidate curve, in the videos and on the pages.
"""

# %% densities as points


@dataclass(frozen=True, kw_only=True)
class DensityCurve:
    """
    A distribution's density along the counter and a little beyond, as points a video
    can draw.
    """

    positions: tuple[float, ...]
    """
    Where the density is read, in metres.
    """

    densities: tuple[float, ...]
    """
    The density at each of those positions, in probability per metre.
    """

    @classmethod
    def from_model(
        cls, *, model: ProbabilisticModel, start: float = -0.3, end: float = 2.3
    ) -> DensityCurve:
        """
        :return: The density of *model* read at 261 evenly spaced positions from *start*
            to *end*.
        """
        grid = np.linspace(start, end, 261).reshape(-1, 1)
        return cls(
            positions=tuple(grid[:, 0].tolist()),
            densities=tuple(model.likelihood(events=grid).tolist()),
        )

    def density_at(self, *, position: float) -> float:
        """
        :return: The density at *position*, read between the nearest points.
        """
        return float(np.interp(position, self.positions, self.densities))


# %% the chart of the sightings


@dataclass(kw_only=True)
class SightingsChart:
    """
    The counter as an axis in metres, a density axis, the cup sightings as dots and
    their histogram scaled as a density, drawn in a video's theme.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    theme: VideoTheme
    """
    The colours and fonts to draw in.
    """

    highest_density: float = 3.0
    """
    The top of the density axis, in probability per metre.
    """

    axes: Axes = field(init=False)
    """
    Position across, in metres, and density up.
    """

    counter_labels: VGroup = field(init=False)
    """
    The position axis's name and its marks in metres.
    """

    density_labels: VGroup = field(init=False)
    """
    The density axis's name and its marks.
    """

    dots: VGroup = field(init=False)
    """
    One dot per sighting, on the counter.
    """

    bars: VGroup = field(init=False)
    """
    The histogram of the sightings, scaled as a density.
    """

    def __post_init__(self) -> None:
        """
        Draw the axes, their labels, the sightings and their histogram.
        """
        text = self.theme.text.to_hexadecimal()
        muted = self.theme.muted.to_hexadecimal()
        self.axes = Axes(
            x_range=[-0.3, 2.3, 0.5],
            y_range=[0, self.highest_density, 1],
            x_length=11,
            y_length=4.4,
            tips=False,
            axis_config={"color": text, "include_numbers": False},
        ).shift(UP * 0.45 + LEFT * 0.2)

        def mark(*, words: str) -> VMobject:
            """
            :return: A small label in the theme's muted colour.
            """
            return ManimHeadline(
                words=words, size=20, color=self.theme.muted, theme=self.theme
            ).built()

        self.counter_labels = VGroup(
            mark(words="position x (m)").next_to(self.axes.x_axis, DOWN, buff=0.5),
            *(
                mark(words=f"{metres:g}").next_to(
                    self.axes.c2p(metres, 0), DOWN, buff=0.15
                )
                for metres in (0, 0.5, 1, 1.5, 2)
            ),
        )
        self.density_labels = VGroup(
            mark(words="density p(x) (1/m)")
            .rotate(np.pi / 2)
            .next_to(self.axes.y_axis, LEFT, buff=0.45),
            *(
                mark(words=f"{density:g}").next_to(
                    self.axes.c2p(-0.3, density), LEFT, buff=0.12
                )
                for density in range(1, int(self.highest_density) + 1)
            ),
        )
        self.dots = VGroup(
            *(
                Dot(
                    self.axes.c2p(position, 0.05),
                    radius=0.035,
                    color=muted,
                    fill_opacity=0.7,
                )
                for position in self.positions
            )
        )
        counts, edges = np.histogram(
            self.positions, bins=40, range=(0, 2), density=True
        )
        self.bars = VGroup(
            *(
                Rectangle(
                    width=self.axes.x_axis.unit_size * (right - left) * 0.92,
                    height=max(self.axes.y_axis.unit_size * height, 0.001),
                    stroke_width=0,
                    fill_color=muted,
                    fill_opacity=0.4,
                ).move_to(self.axes.c2p((left + right) / 2, 0), aligned_edge=DOWN)
                for left, right, height in zip(edges[:-1], edges[1:], counts)
            )
        )

    def counter_drawn(self) -> ManimAnimationStep:
        """
        :return: The step that draws the position axis and its labels.
        """
        return ManimAnimationStep(
            length=timedelta(seconds=0.8),
            drawn=(Create(self.axes.x_axis), FadeIn(self.counter_labels)),
        )

    def density_axis_drawn(self) -> ManimAnimationStep:
        """
        :return: The step that draws the density axis and its labels.
        """
        return ManimAnimationStep(
            length=timedelta(seconds=0.8),
            drawn=(Create(self.axes.y_axis), FadeIn(self.density_labels)),
        )

    def shown_at_once(self, *, parts: VGroup) -> ManimAnimationStep:
        """
        :return: A short step that brings back *parts* drawn in an earlier chapter.
        """
        return ManimAnimationStep(length=timedelta(seconds=0.4), drawn=(FadeIn(parts),))

    def sightings_dropped(self, *, length: timedelta) -> ManimAnimationStep:
        """
        :return: The step that drops the sightings onto the counter one after another.
        """
        return ManimAnimationStep(
            length=length,
            drawn=(
                LaggedStart(
                    *(FadeIn(dot, shift=DOWN * 0.3) for dot in self.dots),
                    lag_ratio=0.02,
                ),
            ),
        )

    def histogram_grown(self, *, length: timedelta) -> ManimAnimationStep:
        """
        :return: The step that grows the histogram of the sightings.
        """
        return ManimAnimationStep(
            length=length,
            drawn=(
                LaggedStart(
                    *(GrowFromEdge(bar, DOWN) for bar in self.bars), lag_ratio=0.03
                ),
            ),
        )

    def density_curve(self, *, density: DensityCurve, color: str) -> VMobject:
        """
        :return: The curve of *density*, drawn in *color*.
        """
        return self.axes.plot_line_graph(
            x_values=list(density.positions),
            y_values=list(density.densities),
            line_color=color,
            stroke_width=6,
            add_vertex_dots=False,
        )

    def area_under(
        self, *, density: DensityCurve, start: float, end: float, color: str
    ) -> VMobject:
        """
        :return: The area under *density* from *start* to *end*, filled in *color*.
        """
        return self.axes.get_area(
            self.axes.plot(
                lambda position: density.density_at(position=position),
                x_range=[density.positions[0], density.positions[-1], 0.01],
            ),
            x_range=(start, end),
            color=color,
            opacity=0.45,
        )


def formula(*, latex: str, theme: VideoTheme, size: float = 34.0) -> VMobject:
    """
    :return: *latex* typeset in the theme's text colour.
    """
    return ManimFormula(latex=latex, size=size, theme=theme).built()


# %% a lesson made into a video


@dataclass(kw_only=True)
class Chapter:
    """
    One explained step of a lesson: what it draws and what is said over it.
    """

    painting: ManimScenePainting
    """
    What the chapter draws, one beat per line.
    """

    lines: tuple[NarratedLine, ...]
    """
    What is said over it.
    """


@dataclass(kw_only=True)
class LessonVideo:
    """
    A lesson's video: its title card, the chapters that explain it, and a card naming
    the next lesson.
    """

    heading: str
    """
    The lesson's title.
    """

    question: str
    """
    The question the lesson answers, under its title.
    """

    opening: tuple[NarratedLine, ...]
    """
    What is said over the title card.
    """

    chapters: tuple[Chapter, ...]
    """
    The explanation, in order.
    """

    next_heading: str
    """
    The title of the lesson that follows.
    """

    next_question: str
    """
    The question the following lesson answers.
    """

    file_name: str
    """
    The name of the video file in the book's ``_static/videos``.
    """

    theme: VideoTheme = PredefinedVideoTheme.NEUTRAL
    """
    The colours and fonts every scene draws in.
    """

    pause: timedelta = timedelta(seconds=0.7)
    """
    The silence after every line, so each step can be followed.
    """

    def written(self) -> Path:
        """
        Render the video and write it into the book's ``_static/videos``.

        :return: Where it was written.
        """
        voice = KokoroTextToSpeech()
        title = Chapter(
            painting=ManimTitleCard(heading=self.heading, standfirst=self.question),
            lines=self.opening,
        )
        closing = Chapter(
            painting=ManimTitleCard(
                heading=f"Next: {self.next_heading.lower()}",
                standfirst=self.next_question,
            ),
            lines=(
                NarratedLine(written=f"Next on the path: {self.next_heading.lower()}."),
            ),
        )
        path = BOOK_FOLDER / "_static" / "videos" / self.file_name
        VideoProduction(
            storyboard=Storyboard(
                scenes=[
                    NarratedScene(
                        role_taker=AnimatedScene(
                            renderer=ManimRenderer(
                                painting=chapter.painting, theme=self.theme
                            ),
                            lines=chapter.lines,
                            voice=voice,
                            pause=self.pause,
                        ),
                        lines=chapter.lines,
                        # an animated scene's last line runs into a dissolve; krrollywood-pm-scenes fixes it
                        transition=Transition.CUT,
                    )
                    for chapter in (title, *self.chapters, closing)
                ],
                pause=self.pause,
            ),
            voice=voice,
            timeline_style=TimelineStyle(overlays=[ProgressBar(theme=self.theme)]),
        ).written_to(path=path)
        return path
