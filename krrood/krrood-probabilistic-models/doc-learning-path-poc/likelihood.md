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
prerequisites: [distributions]
---

# Likelihood

```{div} page-summary
The likelihood measures how well a model explains data that was already observed: it
is the density the model gives those exact observations, read as a function of the
model's parameters.
```

```{lesson-video}
:file: likelihood.mp4
```

## A family of models

The bell curve on the last page had a centre $\mu$ and a spread $\sigma$. Each choice of
these **parameters**, written together as $\theta = (\mu, \sigma)$, gives a different
density $p(x \mid \theta)$. We want to say which $\theta$ explains the sightings
$x_1, \dots, x_n$ (here $n = 200$) better.

## The density of all the sightings at once

All the sightings together are one observation of $n$ random variables
$X_1, \dots, X_n$, one per search. To score a model on them we need their **joint
density** $p(x_1, \dots, x_n \mid \theta)$. We make one assumption to get it:

```{admonition} Assumption: the sightings are i.i.d.
:class: note
The searches are **independent** (where the cup was in one search tells nothing about
the next) and **identically distributed** (every search follows the same density
$p(x \mid \theta)$). Then the joint density is the product of the single densities:

$$
p(x_1, \dots, x_n \mid \theta) = \prod_{i=1}^{n} p(x_i \mid \theta).
$$
```

If the assumption is wrong, for example because the cup tends to stay where it was
left, the product is the wrong joint density, and so is everything built on it below.

## The likelihood

```{admonition} Definition: likelihood
:class: note
The **likelihood** of $\theta$ is the joint density of the observed data, read as a
function of $\theta$ with the data held fixed:

$$
L(\theta) = \prod_{i=1}^{n} p(x_i \mid \theta).
$$
```

Two things it is *not*:

- It is not the probability of the data: the probability of any exact set of positions
  is 0. It is a product of densities, which can each be larger than 1.
- It is not the probability that $\theta$ is right: it is not a distribution over
  $\theta$, and its integral over all $\theta$ need not be 1.

What it does tell us: a model that puts more density where the sightings actually are
has a larger likelihood. Comparing $L(\theta)$ for two choices of $\theta$ on the
*same* data tells which explains that data better.

## Taking the logarithm

Multiplying 200 densities goes wrong on a computer. A product of many factors below 1
becomes too small to store and is rounded to 0, and a product of many factors above 1
becomes too large. So we use the **log-likelihood**,

$$
\ell(\theta) = \log L(\theta) = \sum_{i=1}^{n} \log p(x_i \mid \theta),
$$

which turns the product into a sum. The logarithm only grows, so whichever $\theta$ has
the larger likelihood also has the larger log-likelihood. Dividing by $n$ gives the
**average log-likelihood** $\ell(\theta) / n$, which doesn't grow just because there is
more data.

## Comparing two candidates

Two candidates: a narrow bell curve at the sink, $\theta_1 = (0.55, 0.15)$, and the
broad one from the last page, $\theta_2 = (1.0, 0.5)$.

```{code-cell} ipython3
import numpy as np
import plotly.graph_objects as go
import plotly.io

from krrood.probabilistic_models.distributions.gaussian import (
    GaussianDistribution,
)
from running_example import CupSightings

plotly.io.renderers.default = "notebook_connected"
sightings = CupSightings()
positions = sightings.positions()
candidates = {
    "narrow, at the sink": GaussianDistribution(
        variable=sightings.position, location=0.55, scale=0.15
    ),
    "broad, centred": GaussianDistribution(
        variable=sightings.position, location=1.0, scale=0.5
    ),
}

figure = go.Figure()
figure.add_histogram(
    x=positions[:, 0],
    histnorm="probability density",
    xbins=dict(start=0, end=2, size=0.05),
    opacity=0.4,
    name="sightings",
)
colors = {"narrow, at the sink": "#B42318", "broad, centred": "#1D4ED8"}
for name, candidate in candidates.items():
    density, *_ = candidate.plot()
    figure.add_trace(
        density.update(name=name, legendgroup=name, line_color=colors[name])
    )
figure.update_layout(
    xaxis_title="position x (m)",
    yaxis_title="density p(x) (1/m)",
    height=360,
    margin=dict(t=20),
)
```

First, the likelihood itself, the product of the 200 densities:

```{code-cell} ipython3
{
    name: float(np.prod(candidate.likelihood(events=positions)))
    for name, candidate in candidates.items()
}
```

The narrow curve's product came out as exactly 0.0: it is too small to store, and
can't be compared any more. The average log-likelihood has no such problem:

```{code-cell} ipython3
{
    name: round(float(candidate.log_likelihood(events=positions).mean()), 2)
    for name, candidate in candidates.items()
}
```

The broad curve wins clearly. To see why, split the sightings at 1 m, into those near
the sink and those near the coffee machine, and average $\log p(x_i \mid \theta)$ over
each part:

```{code-cell} ipython3
near_sink = positions[:, 0] < 1.0
{
    name: {
        "near the sink": round(float(log_densities[near_sink].mean()), 2),
        "near the coffee machine": round(float(log_densities[~near_sink].mean()), 2),
    }
    for name, candidate in candidates.items()
    for log_densities in [candidate.log_likelihood(events=positions)]
}
```

Near the sink, the narrow curve does better. Its log-densities there are even positive,
because its density is above 1. But near the coffee machine its density is so small
that each of those sightings costs it about 21 in log-likelihood. The broad curve never
puts much density anywhere, but it puts some everywhere the cups were, and that wins
on average.

```{admonition} In short
:class: tip
- Assuming the observations are i.i.d., their joint density is
  $\prod_i p(x_i \mid \theta)$.
- Read as a function of $\theta$, that is the likelihood $L(\theta)$. It is neither the
  probability of the data nor the probability of $\theta$.
- We use the log-likelihood $\ell(\theta) = \sum_i \log p(x_i \mid \theta)$, because it
  can be computed and ranks models the same way.
- It only compares models on the same data. The next page, **maximum likelihood**,
  finds the $\theta$ with the largest likelihood.
```
