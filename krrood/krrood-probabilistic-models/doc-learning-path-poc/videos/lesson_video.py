"""
What every video of the learning path shares: the chart of the cup sightings, and a
lesson's three scenes (title, explanation, what comes next) made into one video.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from datetime import timedelta
from pathlib import Path

import numpy as np
from manim import (
    DOWN,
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
from krrood.probabilistic_models.probabilistic_model import ProbabilisticModel

BOOK_FOLDER = Path(__file__).resolve().parents[1]
"""
The folder of the book, whose ``running_example`` the videos draw.
"""

sys.path.insert(0, str(BOOK_FOLDER))

# %% the chart of the sightings


@dataclass(kw_only=True)
class SightingsChart:
    """
    The counter as an axis in metres, the cup sightings as dots on it and their
    histogram, drawn in a video's theme.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    theme: VideoTheme
    """
    The colours and fonts to draw in.
    """

    axes: Axes = field(init=False)
    """
    The counter, in metres across and density up.
    """

    labels: VGroup = field(init=False)
    """
    The counter's name and its marks in metres.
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
        Draw the counter, its labels, the sightings and their histogram.
        """
        text = self.theme.text.to_hexadecimal()
        muted = self.theme.muted.to_hexadecimal()
        self.axes = Axes(
            x_range=[0, 2, 0.5],
            y_range=[0, 2.8, 0.5],
            x_length=11,
            y_length=4.6,
            tips=False,
            axis_config={"color": text, "include_numbers": False},
            y_axis_config={"stroke_opacity": 0},
        ).shift(UP * 0.55)
        label = ManimHeadline(
            words="position on the counter (m)",
            size=24,
            color=self.theme.muted,
            theme=self.theme,
        ).built()
        label.next_to(self.axes.x_axis, DOWN, buff=0.5)
        self.labels = VGroup(
            label,
            *(
                ManimHeadline(
                    words=f"{metres:g} m",
                    size=20,
                    color=self.theme.muted,
                    theme=self.theme,
                )
                .built()
                .next_to(self.axes.c2p(metres, 0), DOWN, buff=0.15)
                for metres in (0, 0.5, 1, 1.5, 2)
            ),
        )
        self.dots = VGroup(
            *(
                Dot(
                    self.axes.c2p(position, 0.06),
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
                    fill_opacity=0.45,
                ).move_to(self.axes.c2p((left + right) / 2, 0), aligned_edge=DOWN)
                for left, right, height in zip(edges[:-1], edges[1:], counts)
            )
        )

    def axis_drawn(self) -> ManimAnimationStep:
        """
        :return: The step that draws the counter and its labels.
        """
        return ManimAnimationStep(
            length=timedelta(seconds=0.8),
            drawn=(Create(self.axes.x_axis), FadeIn(self.labels)),
        )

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
        :return: The curve of *density*, drawn over the counter in *color*.
        """
        return self.axes.plot_line_graph(
            x_values=list(density.positions),
            y_values=list(density.densities),
            line_color=color,
            stroke_width=6,
            add_vertex_dots=False,
        )


@dataclass(frozen=True, kw_only=True)
class DensityCurve:
    """
    A distribution's density along the counter, as points a video can draw.
    """

    positions: tuple[float, ...]
    """
    Where along the counter the density is read, in metres.
    """

    densities: tuple[float, ...]
    """
    The density at each of those positions.
    """

    @classmethod
    def from_model(
        cls, *, model: ProbabilisticModel, points: int = 121
    ) -> DensityCurve:
        """
        :return: The density of *model* read at *points* evenly spaced positions.
        """
        grid = np.linspace(0, 2, points).reshape(-1, 1)
        return cls(
            positions=tuple(grid[:, 0].tolist()),
            densities=tuple(model.likelihood(events=grid).tolist()),
        )

    def density_at(self, *, position: float) -> float:
        """
        :return: The density at *position*, read between the nearest points.
        """
        return float(np.interp(position, self.positions, self.densities))


# %% a lesson made into a video


@dataclass(kw_only=True)
class LessonVideo:
    """
    A lesson's video: its title card, the explanation, and a card naming the next
    lesson, each with the lines said over it.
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

    explanation: ManimScenePainting
    """
    What the explanation draws, one beat per line of *explaining*.
    """

    explaining: tuple[NarratedLine, ...]
    """
    What is said over the explanation.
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

    pause: timedelta = timedelta(seconds=0.5)
    """
    The silence after every line.
    """

    def written(self) -> Path:
        """
        Render the video and write it into the book's ``_static/videos``.

        :return: Where it was written.
        """
        voice = KokoroTextToSpeech()
        closing = (
            NarratedLine(written=f"Next on the path: {self.next_heading.lower()}."),
        )

        def scene_of(
            *, painting: ManimScenePainting, lines: tuple[NarratedLine, ...]
        ) -> NarratedScene:
            """
            :return: The animated scene drawing *painting* while *lines* are said.
            """
            return NarratedScene(
                role_taker=AnimatedScene(
                    renderer=ManimRenderer(painting=painting, theme=self.theme),
                    lines=lines,
                    voice=voice,
                    pause=self.pause,
                ),
                lines=lines,
                # an animated scene's last line runs into a dissolve; krrollywood-pm-scenes fixes it
                transition=Transition.CUT,
            )

        path = BOOK_FOLDER / "_static" / "videos" / self.file_name
        VideoProduction(
            storyboard=Storyboard(
                scenes=[
                    scene_of(
                        painting=ManimTitleCard(
                            heading=self.heading, standfirst=self.question
                        ),
                        lines=self.opening,
                    ),
                    scene_of(painting=self.explanation, lines=self.explaining),
                    scene_of(
                        painting=ManimTitleCard(
                            heading=f"Next: {self.next_heading.lower()}",
                            standfirst=self.next_question,
                        ),
                        lines=closing,
                    ),
                ],
                pause=self.pause,
            ),
            voice=voice,
            timeline_style=TimelineStyle(overlays=[ProgressBar(theme=self.theme)]),
        ).written_to(path=path)
        return path
