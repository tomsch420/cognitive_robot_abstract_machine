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
The likelihood measures how well a distribution explains the data we saw.
```

```{lesson-video}
:file: likelihood.mp4
```

## The idea

Read the height of the curve at every sighting. A distribution that explains the data
well is high where the cups actually were. The **likelihood** combines those heights
into one number.

Multiplying 200 small numbers gives a number too tiny for a computer to hold, so we add
their logarithms instead, and take the average: the **average log-likelihood**. Higher
is better.

## Try it

Two candidates: a narrow curve right at the sink, and the broad curve from the last
page.

```{code-cell} ipython3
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
figure.update_layout(xaxis_title="position (m)", height=340, margin=dict(t=20))
```

Which one explains the sightings better?

```{code-cell} ipython3
{
    name: round(float(candidate.log_likelihood(events=positions).mean()), 2)
    for name, candidate in candidates.items()
}
```

The narrow curve fits the cups at the sink perfectly. But it says a cup at the coffee
machine is almost impossible, and those sightings pull its score far down. The broad
curve explains *all* the sightings a little, and wins.

Next on the path, **maximum likelihood** finds the best curve of a kind automatically,
not just the better of two.
