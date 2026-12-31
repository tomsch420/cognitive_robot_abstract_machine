"""
The video of the page *Likelihood*, in four chapters: a family of densities and its
parameters, the joint density of i.i.d. sightings, the likelihood as heights read off
two candidate curves, and the log-likelihood that compares them.

Run it from the book's folder; it writes ``_static/videos/likelihood.mp4``.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import timedelta

import numpy as np
from manim import (
    DOWN,
    UP,
    Create,
    FadeIn,
    FadeOut,
    Indicate,
    LaggedStart,
    Line,
    Transform,
    VGroup,
    Write,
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
from lesson_video import (
    BROAD_COLOR,
    NARROW_COLOR,
    Chapter,
    DensityCurve,
    LessonVideo,
    SightingsChart,
    formula,
)
from running_example import CupSightings

# %% the candidates


@dataclass(frozen=True, kw_only=True)
class ScoredCandidate:
    """
    A candidate bell curve as the video shows it: its parameters, its curve and how well
    it explains the sightings.
    """

    location: float
    """
    Its centre, in metres.
    """

    scale: float
    """
    Its spread, in metres.
    """

    curve: DensityCurve
    """
    Its density along the counter.
    """

    product: float
    """
    The product of its densities at all the sightings, as a computer stores it.
    """

    log_likelihood: float
    """
    The sum of its log-densities at all the sightings.
    """

    def product_text(self) -> str:
        """
        :return: The product's true size as a power of ten, and what is stored.
        """
        exponent = self.log_likelihood / np.log(10)
        return f"L ≈ 10^({exponent:.1f}), stored as {self.product:.2g}"

    average_log_likelihood: float
    """
    Its log-likelihood of the sightings, divided by their number.
    """
    near_sink: float
    """
    Its average log-density at the sightings before 1 m.
    """
    near_coffee_machine: float
    """
    Its average log-density at the sightings from 1 m on.
    """

    def parameters_latex(self) -> str:
        """
        :return: Its parameters as LaTeX, for a label.
        """
        return rf"\theta = ({self.location:g},\ {self.scale:g})"


# %% a family of densities


@dataclass(kw_only=True)
class FamilyChapter(ManimScenePainting):
    """
    Bell curves with different parameters over the same sightings.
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

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        family = formula(
            latex=r"p(x \mid \theta), \qquad \theta = (\mu, \sigma)",
            theme=theme,
            size=40,
        ).to_edge(UP, buff=0.7)
        curves = VGroup(
            *(
                chart.density_curve(
                    density=candidate.curve, color=color.to_hexadecimal()
                )
                for candidate, color in (
                    (self.narrow, NARROW_COLOR),
                    (self.broad, BROAD_COLOR),
                )
            )
        )
        labels = VGroup(
            formula(
                latex=self.narrow.parameters_latex(),
                theme=theme,
                size=28,
            ).next_to(chart.axes.c2p(0.55, 2.66), UP, buff=0.1),
            formula(
                latex=self.broad.parameters_latex(),
                theme=theme,
                size=28,
            ).next_to(chart.axes.c2p(1.0, 0.8), UP, buff=0.35),
        )
        question = formula(
            latex=r"\text{Which } \theta \text{ explains } x_1, \dots, x_{200}"
            r"\text{ better?}",
            theme=theme,
            size=36,
        ).to_edge(UP, buff=0.7)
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
                    length=timedelta(seconds=1.2), drawn=(Write(family),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=2.0),
                    drawn=(
                        LaggedStart(
                            *(Create(curve) for curve in curves), lag_ratio=0.5
                        ),
                        FadeIn(labels),
                    ),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(FadeOut(family), FadeIn(question)),
                ),
            ),
        ]


# %% the joint density of i.i.d. sightings


@dataclass(kw_only=True)
class IndependenceChapter(ManimScenePainting):
    """
    The i.i.d.

    assumption and the product it gives the joint density.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        joint = formula(
            latex=r"p(x_1, \dots, x_n \mid \theta)", theme=theme, size=44
        ).shift(UP * 1.6)
        assumption = VGroup(
            formula(
                latex=r"\text{independent: one search tells nothing about the next}",
                theme=theme,
                size=30,
            ),
            formula(
                latex=r"\text{identically distributed: every search follows }"
                r"p(x \mid \theta)",
                theme=theme,
                size=30,
            ),
        ).arrange(DOWN, buff=0.25)
        product = formula(
            latex=r"p(x_1, \dots, x_n \mid \theta) = \prod_{i=1}^{n} p(x_i \mid \theta)",
            theme=theme,
            size=44,
        ).shift(UP * 1.6)
        caveat = ManimChip(
            words="if the cup tends to stay where it was left, this is wrong",
            color=theme.alert,
            size=26,
            theme=theme,
        ).built()
        caveat.shift(DOWN * 1.2)
        return [
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.2), drawn=(Write(joint),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        LaggedStart(
                            *(FadeIn(line) for line in assumption), lag_ratio=0.6
                        ),
                    ),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.2),
                    drawn=(Transform(joint, product),),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.6), drawn=(FadeOut(assumption),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0), drawn=(FadeIn(caveat),)
                ),
            ),
        ]


# %% the likelihood as heights


@dataclass(kw_only=True)
class HeightsChapter(ManimScenePainting):
    """
    The likelihood's definition, and the heights the two candidates give the sightings.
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

    almost_zero: float = 0.05
    """
    The density below which a sighting is marked as getting almost none.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:
        chart = SightingsChart(positions=self.positions, theme=theme)
        narrow_color = NARROW_COLOR.to_hexadecimal()
        broad_color = BROAD_COLOR.to_hexadecimal()
        definition = formula(
            latex=r"L(\theta) = \prod_{i=1}^{n} p(x_i \mid \theta)"
            r"\qquad \text{data fixed, } \theta \text{ varies}",
            theme=theme,
            size=36,
        ).to_edge(UP, buff=0.6)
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
        starved = VGroup(
            *(
                dot.copy().set_color(narrow_color).scale(1.6)
                for dot, position in zip(chart.dots, self.positions)
                if self.narrow.curve.density_at(position=position) < self.almost_zero
            )
        )
        warning = ManimChip(
            words="density almost 0 here", color=NARROW_COLOR, size=24, theme=theme
        ).built()
        warning.next_to(chart.axes.c2p(1.55, 1.75), UP, buff=0.1)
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
                    length=timedelta(seconds=1.5), drawn=(Write(definition),)
                ),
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
                    drawn=(FadeIn(starved), FadeIn(warning, shift=DOWN * 0.2)),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.0),
                    drawn=(
                        LaggedStart(
                            *(
                                Indicate(dot, color=narrow_color, scale_factor=2.0)
                                for dot in starved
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


# %% the log-likelihood


@dataclass(kw_only=True)
class LogLikelihoodChapter(ManimScenePainting):
    """
    The products a computer gets, the log-likelihood that replaces them, both
    candidates' scores, and where the narrow one loses.
    """

    narrow: ScoredCandidate
    """
    The candidate that fits the sink alone.
    """

    broad: ScoredCandidate
    """
    The candidate spread over the whole counter.
    """

    def beats(
        self, *, painter: ManimScenePainter, theme: VideoTheme
    ) -> list[tuple[ManimAnimationStep, ...]]:

        def row(
            *, candidate: ScoredCandidate, color_name: str, value: str
        ) -> ManimChip:
            """
            :return: A chip with *value* for *candidate*, in its colour.
            """
            color = NARROW_COLOR if candidate is self.narrow else BROAD_COLOR
            return ManimChip(
                words=f"{color_name}: {value}", color=color, size=28, theme=theme
            ).built()

        products = VGroup(
            row(
                candidate=self.narrow,
                color_name="narrow",
                value=self.narrow.product_text(),
            ),
            row(
                candidate=self.broad,
                color_name="broad",
                value=self.broad.product_text(),
            ),
        ).arrange(DOWN, buff=0.3)
        products.shift(UP * 0.4)
        logarithm = formula(
            latex=r"\ell(\theta) = \log L(\theta) = \sum_{i=1}^{n} \log p(x_i \mid \theta)",
            theme=theme,
            size=40,
        ).to_edge(UP, buff=0.8)
        scores = VGroup(
            formula(latex=r"\ell(\theta) / n", theme=theme, size=34),
            row(
                candidate=self.narrow,
                color_name="narrow",
                value=f"{self.narrow.average_log_likelihood:.2f}",
            ),
            row(
                candidate=self.broad,
                color_name="broad",
                value=f"{self.broad.average_log_likelihood:.2f}",
            ),
        ).arrange(DOWN, buff=0.3)
        scores.shift(DOWN * 0.3)
        parts = VGroup(
            formula(
                latex=r"\text{average } \log p(x_i \mid \theta)", theme=theme, size=30
            ),
            row(
                candidate=self.narrow,
                color_name="narrow",
                value=f"{self.narrow.near_sink:+.2f} near the sink, "
                f"{self.narrow.near_coffee_machine:+.2f} near the coffee machine",
            ),
            row(
                candidate=self.broad,
                color_name="broad",
                value=f"{self.broad.near_sink:+.2f} near the sink, "
                f"{self.broad.near_coffee_machine:+.2f} near the coffee machine",
            ),
        ).arrange(DOWN, buff=0.3)
        parts.shift(DOWN * 0.3)
        return [
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        LaggedStart(
                            *(FadeIn(item) for item in products), lag_ratio=0.5
                        ),
                    ),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=0.8),
                    drawn=(Indicate(products[0], scale_factor=1.05),),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.6), drawn=(FadeOut(products),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5), drawn=(Write(logarithm),)
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        LaggedStart(*(FadeIn(item) for item in scores), lag_ratio=0.4),
                    ),
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=0.8),
                    drawn=(Indicate(scores[2], scale_factor=1.05),),
                ),
            ),
            (
                ManimAnimationStep(
                    length=timedelta(seconds=0.6), drawn=(FadeOut(scores),)
                ),
                ManimAnimationStep(
                    length=timedelta(seconds=1.5),
                    drawn=(
                        LaggedStart(*(FadeIn(item) for item in parts), lag_ratio=0.4),
                    ),
                ),
            ),
            (ManimAnimationStep(),),
        ]


# %% the lesson


def main() -> None:
    """
    Render the video into the book's ``_static/videos``.
    """
    sightings = CupSightings()
    positions = sightings.positions()
    near_sink = positions[:, 0] < 1.0

    def scored(*, location: float, scale: float) -> ScoredCandidate:
        """
        :return: The bell curve at *location* with spread *scale*, with its scores.
        """
        candidate = GaussianDistribution(
            variable=sightings.position, location=location, scale=scale
        )
        log_densities = candidate.log_likelihood(events=positions)
        return ScoredCandidate(
            location=location,
            scale=scale,
            curve=DensityCurve.from_model(model=candidate),
            product=float(np.prod(candidate.likelihood(events=positions))),
            log_likelihood=float(log_densities.sum()),
            average_log_likelihood=float(log_densities.mean()),
            near_sink=float(log_densities[near_sink].mean()),
            near_coffee_machine=float(log_densities[~near_sink].mean()),
        )

    narrow = scored(location=0.55, scale=0.15)
    broad = scored(location=1.0, scale=0.5)
    sightings_tuple = tuple(float(value) for value in positions[:, 0])

    def spoken(value: float) -> str:
        """
        :return: *value* rounded to two places, as the narrator says it.
        """
        sign = "minus " if value < 0 else ""
        return f"{sign}{abs(value):.2f}"

    LessonVideo(
        heading="Likelihood",
        question="How well does a model explain the data?",
        opening=(
            NarratedLine(
                written="We have two hundred sightings and many possible bell curves. To choose between them, we need a number that says how well a model explains data we have already seen. That number is the likelihood."
            ),
        ),
        chapters=(
            Chapter(
                painting=FamilyChapter(
                    positions=sightings_tuple, narrow=narrow, broad=broad
                ),
                lines=(
                    NarratedLine(
                        written="A bell curve is fixed by its parameters, the centre mu and the spread sigma. We write them together as theta, and the density as p of x given theta. Here are two choices of theta."
                    ),
                    NarratedLine(
                        written="Which theta explains the two hundred sightings better? To score a model on all of them at once, we need their joint density."
                    ),
                ),
            ),
            Chapter(
                painting=IndependenceChapter(),
                lines=(
                    NarratedLine(
                        written="We assume the searches are independent, so one search tells nothing about the next, and identically distributed, so every search follows the same density. Then the joint density is the product of the single densities."
                    ),
                    NarratedLine(
                        written="This is an assumption, not a fact. If the cup tends to stay where it was left, the product is the wrong joint density."
                    ),
                ),
            ),
            Chapter(
                painting=HeightsChapter(
                    positions=sightings_tuple, narrow=narrow, broad=broad
                ),
                lines=(
                    NarratedLine(
                        written="Hold the data fixed and let theta vary: this product is the likelihood of theta. It is not the probability of the data, and not the probability that theta is right."
                    ),
                    NarratedLine(
                        written="Each factor is the height of the density at one sighting. The narrow curve is tall at the sink. Its heights there are above one, which a density may be."
                    ),
                    NarratedLine(
                        written="But near the coffee machine its density is almost zero. Those factors make its whole product tiny."
                    ),
                    NarratedLine(
                        written="The broad curve is never tall, but it never drops near zero where the cups were."
                    ),
                ),
            ),
            Chapter(
                painting=LogLikelihoodChapter(narrow=narrow, broad=broad),
                lines=(
                    NarratedLine(
                        written="Multiply the two hundred densities on a computer, and the narrow curve's product is too small to store: it is rounded to exactly zero."
                    ),
                    NarratedLine(
                        written="So we take the logarithm. It turns the product into a sum, and it keeps the order: the model with the larger likelihood also has the larger log-likelihood."
                    ),
                    NarratedLine(
                        written=f"Divided by the number of sightings: {narrow.average_log_likelihood:.2f} for the narrow curve, {broad.average_log_likelihood:.2f} for the broad one. Higher is better, so the broad curve explains these sightings better.",
                        spoken=f"Divided by the number of sightings: {spoken(narrow.average_log_likelihood)} for the narrow curve, {spoken(broad.average_log_likelihood)} for the broad one. Higher is better, so the broad curve explains these sightings better.",
                    ),
                    NarratedLine(
                        written=f"Near the sink, the narrow curve scores higher. But each sighting near the coffee machine costs it about {-narrow.near_coffee_machine:.0f}."
                    ),
                    NarratedLine(
                        written="Remember: the likelihood only compares models on the same data. Next, we find the theta with the largest likelihood."
                    ),
                ),
            ),
        ),
        next_heading="Maximum likelihood",
        next_question="Which parameters explain the data best?",
        file_name="likelihood.mp4",
    ).written()


if __name__ == "__main__":
    main()
