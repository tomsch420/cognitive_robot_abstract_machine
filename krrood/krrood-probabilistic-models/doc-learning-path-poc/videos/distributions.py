"""
The video of the page *Probability distributions*: the cup sightings, their histogram, a
bell curve over them, and a probability as the area under it.

Run it from the book's folder; it writes ``_static/videos/distributions.mp4``.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass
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
    Write,
)

from krrollywood.animation import AnimatedScene
from krrollywood.manim_drawing import (
    ManimAnimationStep,
    ManimChip,
    ManimHeadline,
    ManimRenderer,
    ManimScenePainter,
    ManimScenePainting,
)
from krrollywood.manim_paintings import ManimTitleCard
from krrollywood.narration import NarratedLine, NarratedScene, Storyboard
from krrollywood.overlays import ProgressBar
from krrollywood.production import VideoProduction
from krrollywood.speech import KokoroTextToSpeech
from krrollywood.theme import PredefinedVideoTheme, VideoTheme
from krrollywood.timeline import TimelineStyle, Transition
from krrood.probabilistic_models.distributions.gaussian import GaussianDistribution
from krrood.random_events.interval import closed
from krrood.random_events.product_algebra import SimpleEvent

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from running_example import CupSightings  # noqa: E402

# %% the painting


@dataclass(kw_only=True)
class DensityOverSightings(ManimScenePainting):
    """
    The counter with the cup sightings on it, their histogram, a density curve over them
    and the probability of one stretch as the area under the curve: one step per beat.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    curve: tuple[tuple[float, float], ...]
    """
    The density curve, as points of position and density.
    """

    stretch: tuple[float, float]
    """
    The stretch of the counter whose probability is shown.
    """

    probability: float
    """
    The probability of that stretch under the curve.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        text = theme.text.to_hexadecimal()
        accent = theme.accent.to_hexadecimal()
        muted = theme.muted.to_hexadecimal()
        axes = Axes(
            x_range=[0, 2, 0.5],
            y_range=[0, 2.4, 0.5],
            x_length=11,
            y_length=4.6,
            tips=False,
            axis_config={"color": text, "include_numbers": False},
            y_axis_config={"stroke_opacity": 0},
        ).shift(UP * 0.55)
        label = ManimHeadline(
            words="position on the counter (m)", size=24, color=theme.muted, theme=theme
        ).built()
        label.next_to(axes.x_axis, DOWN, buff=0.5)
        ticks = VGroup(
            *(
                ManimHeadline(
                    words=f"{metres:g} m", size=20, color=theme.muted, theme=theme
                )
                .built()
                .next_to(axes.c2p(metres, 0), DOWN, buff=0.15)
                for metres in (0, 0.5, 1, 1.5, 2)
            )
        )
        dots = VGroup(
            *(
                Dot(
                    axes.c2p(position, 0.06),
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
        bars = VGroup(
            *(
                Rectangle(
                    width=axes.x_axis.unit_size * (right - left) * 0.92,
                    height=max(axes.y_axis.unit_size * height, 0.001),
                    stroke_width=0,
                    fill_color=muted,
                    fill_opacity=0.45,
                ).move_to(axes.c2p((left + right) / 2, 0), aligned_edge=DOWN)
                for left, right, height in zip(edges[:-1], edges[1:], counts)
            )
        )
        curve = axes.plot_line_graph(
            x_values=[x for x, _ in self.curve],
            y_values=[y for _, y in self.curve],
            line_color=accent,
            stroke_width=6,
            add_vertex_dots=False,
        )
        start, end = self.stretch
        area = axes.get_area(
            axes.plot(lambda x: float(np.interp(x, *zip(*self.curve))), color=accent),
            x_range=(start, end),
            color=accent,
            opacity=0.45,
        )
        chip = ManimChip(
            words=f"P({start:g} m ≤ position ≤ {end:g} m) ≈ {self.probability:.2f}",
            color=theme.accent,
            size=26,
            theme=theme,
        ).built()
        chip.next_to(axes, UP, buff=0.1)
        return [
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.8),
                    drawn=(Create(axes.x_axis), FadeIn(label), FadeIn(ticks)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=3.0),
                    drawn=(
                        LaggedStart(
                            *(FadeIn(dot, shift=DOWN * 0.3) for dot in dots),
                            lag_ratio=0.02,
                        ),
                    ),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=2.0),
                    drawn=(
                        LaggedStart(
                            *(GrowFromEdge(bar, DOWN) for bar in bars), lag_ratio=0.03
                        ),
                    ),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=2.0), drawn=(Create(curve),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.2), drawn=(FadeIn(area),)
                ),
                ManimAnimationStep(length=timedelta(seconds=0.8), drawn=(Write(chip),)),
            ),
            (ManimAnimationStep(),),
        ]


# %% the storyboard


def main() -> None:
    """
    Render the video into the book's ``_static/videos``.
    """
    sightings = CupSightings()
    positions = sightings.positions()
    bell_curve = GaussianDistribution(
        variable=sightings.position, location=1.0, scale=0.5
    )
    grid = np.linspace(0, 2, 121).reshape(-1, 1)
    densities = bell_curve.likelihood(events=grid)
    stretch = (1.0, 1.5)
    between = SimpleEvent.from_data(
        {sightings.position: closed(*stretch)}
    ).as_composite_set()
    painting = DensityOverSightings(
        positions=tuple(float(value) for value in positions[:, 0]),
        curve=tuple(zip(grid[:, 0].tolist(), densities.tolist())),
        stretch=stretch,
        probability=float(bell_curve.probability(event=between)),
    )

    theme = PredefinedVideoTheme.NEUTRAL
    voice = KokoroTextToSpeech()
    pause = timedelta(seconds=0.5)
    opening_lines = (
        NarratedLine(
            written="Where will the robot find the cup next? We can't say for sure, but we can say how plausible every place is."
        ),
    )
    picture_lines = (
        NarratedLine(
            written="A robot looked for a cup on a two-metre counter two hundred times, and noted where it found it."
        ),
        NarratedLine(
            written="Stacked up, the sightings show where cups tend to be: near the sink, and near the coffee machine."
        ),
        NarratedLine(
            written="A probability distribution is a curve over every position. Where it is high, the cup is likely. This one is a simple bell curve."
        ),
        NarratedLine(
            written="The probability that the cup lies in a stretch of the counter is the area under the curve there.",
        ),
        NarratedLine(
            written="This bell curve misses the two bumps. How well does it explain the sightings? That is the next video."
        ),
    )
    closing_lines = (NarratedLine(written="Next on the path: likelihood."),)

    def scene_of(
        *, painting_shown: ManimScenePainting, lines: tuple[NarratedLine, ...]
    ) -> NarratedScene:
        """
        :return: The animated scene drawing *painting_shown* while *lines* are said.
        """
        return NarratedScene(
            role_taker=AnimatedScene(
                renderer=ManimRenderer(painting=painting_shown, theme=theme),
                lines=lines,
                voice=voice,
                pause=pause,
            ),
            lines=lines,
            # an animated scene's last line runs into a dissolve; krrollywood-pm-scenes fixes it
            transition=Transition.CUT,
        )

    VideoProduction(
        storyboard=Storyboard(
            scenes=[
                scene_of(
                    painting_shown=ManimTitleCard(
                        heading="Probability distributions",
                        standfirst="How plausible is every place the cup could be?",
                    ),
                    lines=opening_lines,
                ),
                scene_of(painting_shown=painting, lines=picture_lines),
                scene_of(
                    painting_shown=ManimTitleCard(
                        heading="Next: likelihood",
                        standfirst="How well does a distribution explain the data?",
                    ),
                    lines=closing_lines,
                ),
            ],
            pause=pause,
        ),
        voice=voice,
        timeline_style=TimelineStyle(overlays=[ProgressBar(theme=theme)]),
    ).written_to(
        path=Path(__file__).resolve().parents[1]
        / "_static"
        / "videos"
        / "distributions.mp4"
    )


if __name__ == "__main__":
    main()
