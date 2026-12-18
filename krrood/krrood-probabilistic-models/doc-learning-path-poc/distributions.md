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
A probability distribution says how plausible every possible value is.
```

```{lesson-video}
:file: distributions.mp4
```

## The idea

We don't know where the robot will find the cup next. We still know something: near the
sink is likely, and the middle of the counter is not.

A **probability distribution** writes that down as a curve over every position. Where
the curve is high, the cup is likely. The **probability** that the cup lies in some
stretch of the counter is the **area under the curve** over that stretch. The whole area
is 1, because the cup is somewhere on the counter.

## Try it

Here is a simple distribution, a bell curve (a *Gaussian*) centred at 1 m, drawn over
the sightings:

```{code-cell} ipython3
import plotly.graph_objects as go
import plotly.io

from krrood.probabilistic_models.distributions.gaussian import (
    GaussianDistribution,
)
from running_example import CupSightings

plotly.io.renderers.default = "notebook_connected"
sightings = CupSightings()
bell_curve = GaussianDistribution(
    variable=sightings.position, location=1.0, scale=0.5
)

density, *_ = bell_curve.plot()  # keep only the curve
figure = go.Figure(density)
figure.add_histogram(
    x=sightings.positions()[:, 0],
    histnorm="probability density",
    xbins=dict(start=0, end=2, size=0.05),
    opacity=0.4,
    name="sightings",
)
figure.update_layout(xaxis_title="position (m)", height=340, margin=dict(t=20))
```

How likely is the cup between 1 m and 1.5 m? That's the area under the curve there:

```{code-cell} ipython3
from krrood.random_events.interval import closed
from krrood.random_events.product_algebra import SimpleEvent

between = SimpleEvent.from_data(
    {sightings.position: closed(1.0, 1.5)}
).as_composite_set()
round(float(bell_curve.probability(event=between)), 2)
```

This bell curve misses the two bumps in the sightings. The next page shows how to
measure how well a distribution explains the data.
