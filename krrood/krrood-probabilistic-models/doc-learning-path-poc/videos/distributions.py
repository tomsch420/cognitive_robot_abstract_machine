"""
The video of the page *Probability distributions*: the cup sightings, their histogram, a
bell curve over them, and a probability as the area under it.

Run it from the book's folder; it writes ``_static/videos/distributions.mp4``.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

from manim import UP, Create, FadeIn, Write

from krrollywood.manim_drawing import (
    ManimAnimationStep,
    ManimChip,
    ManimScenePainter,
    ManimScenePainting,
)
from krrollywood.narration import NarratedLine
from krrollywood.theme import VideoTheme
from krrood.probabilistic_models.distributions.gaussian import GaussianDistribution
from krrood.random_events.interval import closed
from krrood.random_events.product_algebra import SimpleEvent
from lesson_video import DensityCurve, LessonVideo, SightingsChart
from running_example import CupSightings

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

    curve: DensityCurve
    """
    The density drawn over the sightings.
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
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        curve = chart.density_curve(density=self.curve, color=accent)
        start, end = self.stretch
        area = chart.axes.get_area(
            chart.axes.plot(
                lambda position: self.curve.density_at(position=position), color=accent
            ),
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
        chip.next_to(chart.axes, UP, buff=0.1)
        return [
            (
                chart.axis_drawn(),
                chart.sightings_dropped(length=timedelta(seconds=3.0)),
            ),
            (chart.histogram_grown(length=timedelta(seconds=2.0)),),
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


# %% the lesson


def main() -> None:
    """
    Render the video into the book's ``_static/videos``.
    """
    sightings = CupSightings()
    bell_curve = GaussianDistribution(
        variable=sightings.position, location=1.0, scale=0.5
    )
    stretch = (1.0, 1.5)
    between = SimpleEvent.from_data(
        {sightings.position: closed(*stretch)}
    ).as_composite_set()
    LessonVideo(
        heading="Probability distributions",
        question="How plausible is every place the cup could be?",
        opening=(
            NarratedLine(
                written="Where will the robot find the cup next? We can't say for sure, but we can say how plausible every place is."
            ),
        ),
        explanation=DensityOverSightings(
            positions=tuple(float(value) for value in sightings.positions()[:, 0]),
            curve=DensityCurve.from_model(model=bell_curve),
            stretch=stretch,
            probability=float(bell_curve.probability(event=between)),
        ),
        explaining=(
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
                written="The probability that the cup lies in a stretch of the counter is the area under the curve there."
            ),
            NarratedLine(
                written="This bell curve misses the two bumps. How well does it explain the sightings? That is the next video."
            ),
        ),
        next_heading="Likelihood",
        next_question="How well does a distribution explain the data?",
        file_name="distributions.mp4",
    ).written()


if __name__ == "__main__":
    main()
