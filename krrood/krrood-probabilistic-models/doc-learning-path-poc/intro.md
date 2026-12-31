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
---

# Start here

```{div} page-summary
This library lets a program say *how sure* it is about the world, learn that from data,
and answer questions with it.
```

## How to follow the path

Every page explains **one idea** in a few minutes, with a short video and a small
example you can run. A page that builds on others starts with a
**Read and watch first** box. Follow the arrows from here, and you will never meet an
idea you haven't seen yet.

```{learning-path-graph}
```

## The example on every page

A robot looks for a cup on a two-metre kitchen counter, 200 times, and writes down where
it found it. Every page uses these same sightings, so you can focus on the new idea.

```{code-cell} ipython3
import plotly.graph_objects as go
import plotly.io

from running_example import CupSightings

plotly.io.renderers.default = "notebook_connected"
sightings = CupSightings()
positions = sightings.positions()[:, 0]

go.Figure(
    go.Histogram(x=positions, xbins=dict(start=0, end=2, size=0.05)),
    layout=dict(
        xaxis_title="position on the counter (m)",
        yaxis_title="sightings",
        height=320,
        margin=dict(t=20),
    ),
)
```

Most cups end up near the sink, on the left, and some near the coffee machine, on the
right.
