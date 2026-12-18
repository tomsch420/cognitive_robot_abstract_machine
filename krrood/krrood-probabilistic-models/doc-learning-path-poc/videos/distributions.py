"""
The video of the page *Probability distributions*, in five chapters: the random
variable, events and the rules of probability, why a continuous variable needs a
density, the Gaussian density, and what the bell curve gets wrong.

Run it from the book's folder; it writes ``_static/videos/distributions.mp4``.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

import numpy as np
from manim import (
    DOWN,
    RIGHT,
    UP,
    Create,
    DashedLine,
    Dot,
    FadeIn,
    FadeOut,
    Indicate,
    LaggedStart,
    Line,
    ValueTracker,
    VGroup,
    Write,
    always_redraw,
)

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
from krrood.random_events.variable import Continuous
from lesson_video import (
    NARROW_COLOR,
    Chapter,
    DensityCurve,
    LessonVideo,
    SightingsChart,
    formula,
)
from running_example import CupSightings

# %% the random variable


@dataclass(kw_only=True)
class RandomVariableChapter(ManimScenePainting):
    """
    The unknown position as a random variable, and the sightings as its values.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        name = formula(
            latex=r"X = \text{the cup's position on the counter, in metres}",
            theme=theme,
        ).to_edge(UP, buff=0.9)
        unknown = Dot(chart.axes.c2p(1.0, 0.05), radius=0.12, color=accent)
        question = formula(latex="X = ?", theme=theme, size=30)
        question.add_updater(lambda label: label.next_to(unknown, UP, buff=0.2))
        first_values = VGroup(
            *(
                formula(latex=f"x_{number}", theme=theme, size=24).next_to(
                    chart.dots[number - 1], UP, buff=0.15 + 0.35 * (number % 2)
                )
                for number in range(1, 6)
            )
        )
        return [
            (
                chart.counter_drawn(),
                ManimAnimationStep(
                    length=timedelta(seconds=0.8),
                    drawn=(FadeIn(name), FadeIn(unknown), FadeIn(question)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.2),
                    drawn=(lambda: unknown.animate.move_to(chart.axes.c2p(0.4, 0.05)),),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.2),
                    drawn=(lambda: unknown.animate.move_to(chart.axes.c2p(1.6, 0.05)),),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.5),
                    drawn=(FadeOut(unknown), FadeOut(question)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=2.0),
                    drawn=(
                        LaggedStart(
                            *(
                                FadeIn(VGroup(dot, label), shift=DOWN * 0.2)
                                for dot, label in zip(chart.dots[:5], first_values)
                            ),
                            lag_ratio=0.5,
                        ),
                    ),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=2.0),
                    drawn=(
                        FadeOut(first_values),
                        LaggedStart(
                            *(FadeIn(dot, shift=DOWN * 0.3) for dot in chart.dots[5:]),
                            lag_ratio=0.02,
                        ),
                    ),
                ),
            ),
        ]


# %% events and the rules of probability


@dataclass(kw_only=True)
class EventsChapter(ManimScenePainting):
    """
    An event as a stretch of the counter, its probability, and the three rules every
    probability distribution keeps.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        stretch = Line(
            chart.axes.c2p(1.0, 0),
            chart.axes.c2p(1.5, 0),
            stroke_width=12,
            color=accent,
        )
        event = formula(latex=r"A = [1,\ 1.5]", theme=theme, size=30).next_to(
            stretch, UP, buff=0.5
        )
        probability = formula(latex=r"P(X \in A)", theme=theme, size=40).to_edge(
            UP, buff=0.9
        )
        rules = (
            VGroup(
                formula(latex=r"P(X \in A) \ge 0", theme=theme),
                formula(latex=r"P(X \in \mathbb{R}) = 1", theme=theme),
                formula(
                    latex=r"P(X \in A \cup B) = P(X \in A) + P(X \in B)"
                    r"\quad \text{if } A \cap B = \emptyset",
                    theme=theme,
                ),
            )
            .arrange(DOWN, buff=0.3)
            .to_edge(UP, buff=0.7)
        )
        return [
            (
                chart.shown_at_once(
                    parts=VGroup(chart.axes.x_axis, chart.counter_labels, chart.dots)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(Create(stretch), FadeIn(event)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0), drawn=(Write(probability),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.5),
                    drawn=(FadeOut(probability), FadeOut(event)),
                ),
                *(
                    ManimAnimationStep(
                        length=timedelta(seconds=1.2), drawn=(Write(rule),)
                    )
                    for rule in rules
                ),
            ),
        ]


# %% from counts to a density


@dataclass(kw_only=True)
class DensityChapter(ManimScenePainting):
    """
    Why a single position has probability zero, the histogram as probability per metre,
    a density whose area is probability, and a density higher than one.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    broad: DensityCurve
    """
    A broad bell curve, whose area over a stretch is shown.
    """

    narrow: DensityCurve
    """
    A narrow bell curve, which rises above 1.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        narrow_color = NARROW_COLOR.to_hexadecimal()
        point = Line(
            chart.axes.c2p(1.2, 0),
            chart.axes.c2p(1.2, 0.5),
            stroke_width=3,
            color=accent,
        )
        zero = formula(latex=r"P(X = 1.2) = 0", theme=theme, size=36).to_edge(
            UP, buff=0.9
        )
        per_metre = formula(
            latex=r"\text{bar height} = \frac{\text{fraction of sightings in the bar}}"
            r"{\text{bar width}}",
            theme=theme,
            size=32,
        ).to_edge(UP, buff=0.6)
        broad_curve = chart.density_curve(density=self.broad, color=accent)
        area = chart.area_under(density=self.broad, start=1.0, end=1.5, color=accent)
        integral = formula(
            latex=r"P(X \in [a, b]) = \int_a^b p(x)\, dx", theme=theme, size=36
        ).to_edge(UP, buff=0.6)
        narrow_curve = chart.density_curve(density=self.narrow, color=narrow_color)
        peak = max(self.narrow.densities)
        above_one = formula(
            latex=rf"p(x) \text{{ reaches }} {peak:.2f} > 1, \quad"
            r"\int_{-\infty}^{\infty} p(x)\, dx = 1",
            theme=theme,
            size=32,
        ).to_edge(UP, buff=0.6)
        return [
            (
                chart.shown_at_once(
                    parts=VGroup(chart.axes.x_axis, chart.counter_labels, chart.dots)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0), drawn=(Create(point), Write(zero))
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.5),
                    drawn=(FadeOut(point), FadeOut(zero)),
                ),
                chart.density_axis_drawn(),
                chart.histogram_grown(length=timedelta(seconds=2.0)),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0), drawn=(FadeIn(per_metre),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.4), drawn=(FadeOut(per_metre),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(broad_curve),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.2),
                    drawn=(FadeIn(area), Write(integral)),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.5),
                    drawn=(FadeOut(area), FadeOut(integral), FadeOut(broad_curve)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Create(narrow_curve),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0), drawn=(Write(above_one),)
                ),
            ),
        ]


# %% the Gaussian


@dataclass(kw_only=True)
class GaussianChapter(ManimScenePainting):
    """
    The Gaussian density's formula, how its centre and spread change it, and the
    probability of a stretch under the chosen one.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    location: float
    """
    The centre of the bell curve the chapter settles on, in metres.
    """

    scale: float
    """
    The spread of the bell curve the chapter settles on, in metres.
    """

    probability: float
    """
    That bell curve's probability of the stretch from 1 m to 1.5 m.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        variable = Continuous(name="position")
        location = ValueTracker(0.55)
        scale = ValueTracker(0.15)

        def current() -> DensityCurve:
            """
            :return: The density of the bell curve the trackers describe now.
            """
            return DensityCurve.from_model(
                model=GaussianDistribution(
                    variable=variable,
                    location=location.get_value(),
                    scale=scale.get_value(),
                )
            )

        curve = always_redraw(
            lambda: chart.density_curve(density=current(), color=accent)
        )
        density = formula(
            latex=r"p(x \mid \mu, \sigma) = \frac{1}{\sigma\sqrt{2\pi}}"
            r"\exp\!\left(-\frac{(x-\mu)^2}{2\sigma^2}\right)",
            theme=theme,
            size=34,
        ).to_edge(UP, buff=0.5)
        parameters = always_redraw(
            lambda: formula(
                latex=rf"\mu = {location.get_value():.2f},\ "
                rf"\sigma = {scale.get_value():.2f}",
                theme=theme,
                size=30,
            ).next_to(density, DOWN, buff=0.25)
        )
        chosen = DensityCurve.from_model(
            model=GaussianDistribution(
                variable=variable, location=self.location, scale=self.scale
            )
        )
        area = chart.area_under(density=chosen, start=1.0, end=1.5, color=accent)
        answer = ManimChip(
            words=f"P(1 ≤ X ≤ 1.5) ≈ {self.probability:.2f}",
            color=theme.accent,
            size=28,
            theme=theme,
        ).built()
        answer.next_to(chart.axes.c2p(1.25, 0.8), UP + RIGHT, buff=0.2)
        return [
            (
                chart.shown_at_once(
                    parts=VGroup(
                        chart.axes,
                        chart.counter_labels,
                        chart.density_labels,
                        chart.dots,
                        chart.bars,
                    )
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Write(density),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(Create(curve), FadeIn(parameters)),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(lambda: location.animate.set_value(1.5),),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(lambda: scale.animate.set_value(0.6),),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        lambda: location.animate.set_value(self.location),
                        lambda: scale.animate.set_value(self.scale),
                    ),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.2),
                    drawn=(FadeIn(area), FadeIn(answer)),
                ),
            ),
        ]


# %% what the bell curve gets wrong


@dataclass(kw_only=True)
class MisfitChapter(ManimScenePainting):
    """
    The bell curve's probability off the counter, and its one bump against the
    sightings' two.
    """

    positions: tuple[float, ...]
    """
    Where the cup was seen, in metres.
    """

    curve: DensityCurve
    """
    The bell curve.
    """

    off_counter: float
    """
    The bell curve's probability of a position off the counter.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        accent = theme.accent.to_hexadecimal()
        alert = theme.alert.to_hexadecimal()
        curve = chart.density_curve(density=self.curve, color=accent)
        tails = VGroup(
            chart.area_under(density=self.curve, start=-0.3, end=0.0, color=alert),
            chart.area_under(density=self.curve, start=2.0, end=2.3, color=alert),
        )
        off = ManimChip(
            words=f"P(X outside [0, 2]) ≈ {self.off_counter:.4f}",
            color=theme.alert,
            size=28,
            theme=theme,
        ).built()
        off.to_edge(UP, buff=0.8)
        ends = VGroup(
            *(
                DashedLine(
                    chart.axes.c2p(metres, 0),
                    chart.axes.c2p(metres, 2.6),
                    color=alert,
                    stroke_width=3,
                )
                for metres in (0.0, 2.0)
            )
        )
        bumps = VGroup(
            ManimChip(
                words="sightings: two bumps", color=theme.muted, size=24, theme=theme
            )
            .built()
            .next_to(chart.axes.c2p(0.55, 2.2), UP, buff=0.1),
            ManimChip(
                words="bell curve: one bump", color=theme.accent, size=24, theme=theme
            )
            .built()
            .next_to(chart.axes.c2p(1.0, 0.85), UP, buff=0.15),
        )
        return [
            (
                chart.shown_at_once(
                    parts=VGroup(
                        chart.axes,
                        chart.counter_labels,
                        chart.density_labels,
                        chart.dots,
                        chart.bars,
                        curve,
                    )
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.2), drawn=(Create(ends), FadeIn(tails))
                ),
                ManimAnimationStep(length=timedelta(seconds=1.0), drawn=(FadeIn(off),)),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(Indicate(tails, color=alert, scale_factor=1.0),),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.4), drawn=(FadeOut(off),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        LaggedStart(*(FadeIn(bump) for bump in bumps), lag_ratio=0.6),
                    ),
                ),
            ),
        ]


# %% the lesson


def main() -> None:
    """
    Render the video into the book's ``_static/videos``.
    """
    sightings = CupSightings()
    positions = tuple(float(value) for value in sightings.positions()[:, 0])
    bell_curve = GaussianDistribution(
        variable=sightings.position, location=1.0, scale=0.5
    )
    narrow = GaussianDistribution(
        variable=sightings.position, location=0.55, scale=0.15
    )
    stretch = SimpleEvent.from_data(
        {sightings.position: closed(1.0, 1.5)}
    ).as_composite_set()
    counter = SimpleEvent.from_data(
        {sightings.position: closed(0.0, 2.0)}
    ).as_composite_set()
    probability = float(bell_curve.probability(event=stretch))
    off_counter = 1.0 - float(bell_curve.probability(event=counter))
    peak = float(narrow.likelihood(events=np.array([[0.55]]))[0])
    LessonVideo(
        heading="Probability distributions",
        question="How probable is each place the cup could be?",
        opening=(
            NarratedLine(
                written="Where will the robot find the cup next? We can't know for sure. But we can say how probable each part of the counter is. That is what a probability distribution does."
            ),
        ),
        chapters=(
            Chapter(
                painting=RandomVariableChapter(positions=positions),
                lines=(
                    NarratedLine(
                        written="Before the robot looks, the cup's position is unknown. We give this unknown quantity a name: the random variable X, measured in metres along the counter."
                    ),
                    NarratedLine(
                        written="Each search reveals one value of X. We call them x one, x two, and so on. The robot searched two hundred times, so we have two hundred values."
                    ),
                ),
            ),
            Chapter(
                painting=EventsChapter(positions=positions),
                lines=(
                    NarratedLine(
                        written="An event is a set of values, for example: the cup lies between one and one and a half metres. We call this set A, and write its probability as P of X in A."
                    ),
                    NarratedLine(
                        written="A probability distribution gives every event a probability, following three rules. No probability is negative. X certainly takes some value, so that event has probability one. And for events that do not overlap, probabilities add up."
                    ),
                ),
            ),
            Chapter(
                painting=DensityChapter(
                    positions=positions,
                    broad=DensityCurve.from_model(model=bell_curve),
                    narrow=DensityCurve.from_model(model=narrow),
                ),
                lines=(
                    NarratedLine(
                        written="A position can be any number, so there are infinitely many. Any single exact position, like one point two metres, has probability zero. So we can't list probabilities one value at a time."
                    ),
                    NarratedLine(
                        written="Instead, count the sightings in short stretches, and divide each fraction by the stretch's width. That gives probability per metre, and the bars' areas add up to one."
                    ),
                    NarratedLine(
                        written="A probability density, p of x, is the smooth version of these bars. The probability that X lies between a and b is the area under p of x from a to b."
                    ),
                    NarratedLine(
                        written=f"A density is not a probability. This narrow one reaches {peak:.2f}, more than one. That's allowed: only its areas are probabilities, and its total area is exactly one.",
                        spoken=f"A density is not a probability. This narrow one reaches {peak:.1f}, more than one. That's allowed: only its areas are probabilities, and its total area is exactly one.",
                    ),
                ),
            ),
            Chapter(
                painting=GaussianChapter(
                    positions=positions,
                    location=1.0,
                    scale=0.5,
                    probability=probability,
                ),
                lines=(
                    NarratedLine(
                        written="A simple and common density is the Gaussian, or bell curve. It has two parameters: a centre, mu, and a spread, sigma."
                    ),
                    NarratedLine(
                        written="Changing mu moves the bell. A larger sigma makes it wider and lower, because its total area must stay one."
                    ),
                    NarratedLine(
                        written=f"With mu at one metre and sigma at half a metre, the probability that the cup lies between one and one and a half metres is the shaded area: about {probability:.2f}.",
                        spoken=f"With mu at one metre and sigma at half a metre, the probability that the cup lies between one and one and a half metres is the shaded area: about zero point {round(probability * 100):d}.",
                    ),
                ),
            ),
            Chapter(
                painting=MisfitChapter(
                    positions=positions,
                    curve=DensityCurve.from_model(model=bell_curve),
                    off_counter=off_counter,
                ),
                lines=(
                    NarratedLine(
                        written=f"But this bell curve puts {off_counter:.1%} of its probability off the counter, where no cup can ever be.",
                        spoken=f"But this bell curve puts {off_counter * 100:.1f} percent of its probability off the counter, where no cup can ever be.",
                    ),
                    NarratedLine(
                        written="And it has one bump, where the sightings have two. To find a better model, we first need to measure how well a model explains the data."
                    ),
                ),
            ),
        ),
        next_heading="Likelihood",
        next_question="How well does a model explain the data?",
        file_name="distributions.mp4",
    ).written()


if __name__ == "__main__":
    main()
