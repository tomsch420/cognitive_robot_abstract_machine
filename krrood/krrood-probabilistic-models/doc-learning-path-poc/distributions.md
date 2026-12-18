---
jupytext:
  formats: md:myst
  text_representation:
    extension: .md
    format_name: myst
kernelspec:
  display_name: Python 3
  language: python
  name: python3
prerequisites: [intro]
---

# Probability distributions

```{div} page-summary
A probability distribution says how probable every *event* is: every set of values a
quantity can take. For a quantity measured on a continuous scale, such as a position, we
describe it with a *density*, whose area over a range of values is that range's
probability.
```

```{lesson-video}
:file: distributions.mp4
```

## Random variables

Before the robot looks, we don't know where it will find the cup. We give that unknown
quantity a name: the **random variable** $X$, the cup's position along the counter in
metres. Every time the robot looks, $X$ takes one **value**, a number $x$. The 200
sightings of the running example are 200 values $x_1, \dots, x_{200}$ of $X$.

```{code-cell} ipython3
from running_example import CupSightings

sightings = CupSightings()
X = sightings.position  # the random variable
sightings.positions()[:5, 0]  # its first five values, in metres
```

## Events and their probability

An **event** is a set of values, for example "the cup is between 1 m and 1.5 m":
$A = [1, 1.5]$. Its probability is written $P(X \in A)$: how often, in the long run, the
cup ends up in $A$.

```{admonition} Definition: a probability distribution
:class: note
A probability distribution $P$ gives every event $A$ a number $P(X \in A)$ such that

1. $P(X \in A) \ge 0$: no event is less than impossible,
2. $P(X \in \mathbb{R}) = 1$: $X$ takes *some* value,
3. $P(X \in A \cup B) = P(X \in A) + P(X \in B)$ whenever $A$ and $B$ have no value in
   common.
```

The third rule is why we can measure big events by adding up small ones.

## Why we need a density

A position can be any real number, so there are infinitely many values. The probability
of hitting one *exact* value, say $X = 1.2$ m, is $0$: if every exact value had some
positive probability, infinitely many of them would add up to more than 1. So we cannot
describe $X$ by listing the probability of each value.

Instead, we describe it by a **probability density** $p(x)$: the probability *per metre*
around $x$. A short stretch $[x, x + h]$ of length $h$ has probability of about
$p(x) \cdot h$, and an event $[a, b]$ has the **area under the density** over it:

$$
P(X \in [a, b]) = \int_a^b p(x) \, dx .
$$

```{admonition} A density is not a probability
:class: warning
$p(x)$ must be non-negative and have total area $\int_{-\infty}^{\infty} p(x)\,dx = 1$,
but $p(x)$ itself can be larger than 1: it is measured in "probability per metre". Only
areas under it are probabilities.
```

## The Gaussian density

A simple and very common density is the **Gaussian**, or bell curve, with a centre $\mu$
and a spread $\sigma$:

$$
p(x \mid \mu, \sigma) = \frac{1}{\sigma \sqrt{2\pi}}
\exp\!\left(-\frac{(x - \mu)^2}{2\sigma^2}\right).
$$

Here is the Gaussian with $\mu = 1$ m and $\sigma = 0.5$ m, over the sightings. The
histogram is drawn as a density too: each bar's height is the fraction of sightings in
it divided by the bar's width, so the bars' areas add up to 1, just like the curve's.

```{code-cell} ipython3
import plotly.graph_objects as go
import plotly.io

from krrood.probabilistic_models.distributions.gaussian import (
    GaussianDistribution,
)

plotly.io.renderers.default = "notebook_connected"
bell_curve = GaussianDistribution(variable=X, location=1.0, scale=0.5)

density, *_ = bell_curve.plot()  # keep only the density curve
figure = go.Figure(density)
figure.add_histogram(
    x=sightings.positions()[:, 0],
    histnorm="probability density",
    xbins=dict(start=0, end=2, size=0.05),
    opacity=0.4,
    name="sightings",
)
figure.update_layout(
    xaxis_title="position x (m)",
    yaxis_title="density p(x) (1/m)",
    height=360,
    margin=dict(t=20),
)
```

## Computing a probability

The probability that the cup is between 1 m and 1.5 m is the area under the curve over
$[1, 1.5]$. In the library, an event is a set of values of the variable:

```{code-cell} ipython3
from krrood.random_events.interval import closed
from krrood.random_events.product_algebra import SimpleEvent

A = SimpleEvent.from_data({X: closed(1.0, 1.5)}).as_composite_set()
round(float(bell_curve.probability(event=A)), 4)
```

That's about 0.34: under this model, roughly one search in three finds the cup in that
half metre.

## What this model gets wrong

A model is only as good as the events it gets right. Two of this one's are clearly
wrong:

```{code-cell} ipython3
counter = SimpleEvent.from_data({X: closed(0.0, 2.0)}).as_composite_set()
round(float(bell_curve.probability(event=counter)), 4)
```

It gives the counter itself a probability of only 0.9545: the remaining 4.55% of its
area lies below 0 m or beyond 2 m, where no cup can be. And it has one bump where the
sightings have two. The next page measures how well a density explains the sightings,
so that we can compare it with a better one.

```{admonition} In short
:class: tip
- A random variable $X$ is an unknown quantity; each observation is one value $x$ of it.
- A distribution gives every event $A$ a probability $P(X \in A)$.
- For a continuous $X$, single values have probability 0; a density $p(x)$ gives
  $P(X \in [a, b]) = \int_a^b p(x)\,dx$, with total area 1.
- A density can exceed 1; only its areas are probabilities.
```
