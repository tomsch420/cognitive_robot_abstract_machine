# Trial campaigns that try plan structures

- Build on the relational probabilistic circuits and TrialCampaign that exist; TrialCampaign itself stays structure agnostic.
- Every capability is tested against mimics in test/krrood_test/dataset, never against RoboCasa or another workspace package.
- New step kinds are added by the developer or proposed to them; a campaign never invents step kinds on its own.
- Pull requests target cram2 main from the fork, as drafts.
- Every structural change to the plan is announced on tracking issue 65.
- Structural uncertainty is a generic capability of the relational circuits of krrood, for any class; nothing in it is specific to trials.
- A query states the structures it allows; only where it cannot is a way to define them added. A collection left open with ... allows any count of parts of any non abstract subclass of its declared element type.
- A relation's declared collection type decides its order: set is unordered (exchangeable), list or tuple is ordered.
- The evaluation wave runs campaigns on NAS-Bench-201 and on robosuite primitives, each with folded-JPT and RAT-SPN circuits, against exploring only and a flat baseline. Benchmark dependencies are optional extras of experiments, never of krrood; benchmark data is downloaded outside the repository.
