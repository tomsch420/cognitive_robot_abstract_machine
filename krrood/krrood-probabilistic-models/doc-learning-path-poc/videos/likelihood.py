"""
The video of the page *Likelihood*: two candidate curves over the cup sightings, the
height each gives every sighting, and their average log-likelihoods.

Run it from the book's folder; it writes ``_static/videos/likelihood.mp4``.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

from manim import (
    DOWN,
    LEFT,
    RIGHT,
    UP,
    Create,
    FadeIn,
    FadeOut,
    Indicate,
    LaggedStart,
    Line,
    VGroup,
)

from krrollywood.manim_drawing import (
    ManimAnimationStep,
    ManimChip,
    ManimHeadline,
    ManimScenePainter,
    ManimScenePainting,
)
from krrollywood.narration import NarratedLine
from krrollywood.theme import VideoTheme
from krrood_image.color import Color
from krrood.probabilistic_models.distributions.gaussian import GaussianDistribution
from lesson_video import DensityCurve, LessonVideo, SightingsChart
from running_example import CupSightings

NARROW_COLOR = Color.from_hexadecimal(hexadecimal_color="#B42318")
"""
The colour of the narrow candidate, in the video and on the page.
"""

BROAD_COLOR = Color.from_hexadecimal(hexadecimal_color="#1D4ED8")
"""
The colour of the broad candidate, in the video and on the page.
"""

# %% the painting


@dataclass(frozen=True, kw_only=True)
class ScoredCandidate:
    """
    A candidate distribution as the video shows it: its curve and its score.
    """

    name: str
    """
    What the narration calls it.
    """

    curve: DensityCurve
    """
    Its density along the counter.
    """

    average_log_likelihood: float
    """
    Its average log-likelihood of the sightings.
    """


@dataclass(kw_only=True)
class HeightsUnderCandidates(ManimScenePainting):
    """
    The sightings with a narrow and a broad candidate curve over them: the height each
    curve gives every sighting, where the narrow one gives almost none, and both scores.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    narrow: ScoredCandidate
    """
    The candidate that fits the sink alone.
    """

    broad: ScoredCandidate
    """
    The candidate spread over the whole counter.
    """

    almost_impossible: float = 0.05
    """
    The density below which the video marks a sighting as almost impossible.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        narrow_color = NARROW_COLOR.to_hexadecimal()
        broad_color = BROAD_COLOR.to_hexadecimal()
        narrow_curve = chart.density_curve(
            density=self.narrow.curve, color=narrow_color
        )
        broad_curve = chart.density_curve(density=self.broad.curve, color=broad_color)
        narrow_heights = self.heights(
            chart=chart, candidate=self.narrow, color=narrow_color
        )
        broad_heights = self.heights(
            chart=chart, candidate=self.broad, color=broad_color
        )
        unexplained = VGroup(
            *(
                dot.copy().set_color(narrow_color).scale(1.6)
                for dot, position in zip(chart.dots, self.positions)
                if self.narrow.curve.density_at(position=position)
                < self.almost_impossible
            )
        )
        warning = ManimChip(
            words="height almost 0", color=NARROW_COLOR, size=24, theme=theme
        ).built()
        warning.next_to(chart.axes.c2p(1.55, 1.75), UP, buff=0.1)
        scores = VGroup(
            ManimHeadline(
                words="average log-likelihood", size=24, color=theme.muted, theme=theme
            ).built(),
            ManimChip(
                words=f"{self.narrow.name}: {self.narrow.average_log_likelihood:.2f}",
                color=NARROW_COLOR,
                size=26,
                theme=theme,
            ).built(),
            ManimChip(
                words=f"{self.broad.name}: {self.broad.average_log_likelihood:.2f}",
                color=BROAD_COLOR,
                size=26,
                theme=theme,
            ).built(),
        ).arrange(RIGHT, buff=0.35)
        scores.next_to(chart.axes, UP, buff=0.05)
        return [
            (
                chart.axis_drawn(),
                chart.sightings_dropped(length=timedelta(seconds=1.6)),
                chart.histogram_grown(length=timedelta(seconds=1.2)),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(narrow_curve),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(narrow_heights),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(FadeIn(unexplained), FadeIn(warning, shift=DOWN * 0.2)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(
                        LaggedStart(
                            *(
                                Indicate(dot, color=narrow_color, scale_factor=2.0)
                                for dot in unexplained
                            ),
                            lag_ratio=0.01,
                        ),
                    ),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.8),
                    drawn=(FadeOut(narrow_heights), FadeOut(warning)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(broad_curve),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(broad_heights),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(FadeIn(scores, shift=LEFT * 0.2),),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(Indicate(scores[2], color=broad_color, scale_factor=1.1),),
                ),
            ),
        ]

    def heights(
        self, *, chart: SightingsChart, candidate: ScoredCandidate, color: str
    ) -> VGroup:
        """
        :return: A line from every fourth sighting up to *candidate*'s curve.
        """
        return VGroup(
            *(
                Line(
                    chart.axes.c2p(position, 0),
                    chart.axes.c2p(
                        position, candidate.curve.density_at(position=position)
                    ),
                    stroke_color=color,
                    stroke_width=2,
                    stroke_opacity=0.8,
                )
                for position in self.positions[::4]
            )
        )


# %% the lesson


def main() -> None:
    """
    Render the video into the book's ``_static/videos``.
    """
    sightings = CupSightings()
    positions = sightings.positions()

    def scored(*, name: str, location: float, scale: float) -> ScoredCandidate:
        """
        :return: The bell curve at *location* with spread *scale*, with its score.
        """
        candidate = GaussianDistribution(
            variable=sightings.position, location=location, scale=scale
        )
        return ScoredCandidate(
            name=name,
            curve=DensityCurve.from_model(model=candidate),
            average_log_likelihood=float(
                candidate.log_likelihood(events=positions).mean()
            ),
        )

    LessonVideo(
        heading="Likelihood",
        question="How well does a distribution explain the data?",
        opening=(
            NarratedLine(
                written="Two curves, the same sightings. Which curve explains them better? The likelihood answers that with one number."
            ),
        ),
        explanation=HeightsUnderCandidates(
            positions=tuple(float(value) for value in positions[:, 0]),
            narrow=scored(name="narrow", location=0.55, scale=0.15),
            broad=scored(name="broad", location=1.0, scale=0.5),
        ),
        explaining=(
            NarratedLine(
                written="Here again are the two hundred places the robot found the cup."
            ),
            NarratedLine(
                written="Read the height of a curve at every sighting. This narrow curve stands tall at the sink."
            ),
            NarratedLine(
                written="But at the coffee machine it is almost zero. It calls those sightings nearly impossible."
            ),
            NarratedLine(
                written="The broad curve is never very tall, but it never drops to zero where the cups were."
            ),
            NarratedLine(
                written="Average the logarithms of the heights: that is the average log-likelihood. Higher is better, and the broad curve wins."
            ),
        ),
        next_heading="Maximum likelihood",
        next_question="Which curve of a kind explains the data best?",
        file_name="likelihood.mp4",
    ).written()


if __name__ == "__main__":
    main()
