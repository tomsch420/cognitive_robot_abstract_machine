# Survey of probabilistic circuit learning methods

- Every method reports the metrics of the circuit-learning-methods roadmap on the shared benchmark: training time and resources, train and test log-likelihood, query speed, model size and the queries it answers exactly.
- Every method runs under one protocol: the same seeds, hyperparameter budget, splits and validation-based selection.
- Implement each method as published; name every deviation from the paper in the pull request description.
- Methods train the tensorized layered circuits on any array backend wherever the method allows; rustworkx only where structure search needs it.
- A new dependency is approved by the developer before it is added; benchmark dependencies are optional extras of experiments, never of krrood.
- A method that turns out to duplicate an existing one is deferred and recorded in the survey instead of implemented twice.
- The manuscript lives outside the repository; items deliver code, runs, tables and figures.
- Every structural change to the plan is announced on the tracking issue.
