# Trial campaigns that try plan structures

- Build on the relational probabilistic circuits and TrialCampaign that exist; TrialCampaign itself stays structure agnostic.
- Every capability is tested against mimics in test/krrood_test/dataset, never against RoboCasa or another workspace package.
- New step kinds are added by the developer or proposed to them; a campaign never invents step kinds on its own.
- Pull requests target cram2 main from the fork, as drafts.
- Every structural change to the plan is announced on tracking issue 65.
- Structural uncertainty is a generic capability of the relational circuits of krrood, for any class; nothing in it is specific to trials.
- A relation's declared collection type decides its order: set is unordered (exchangeable), list or tuple is ordered.
- Each part of #76 is cut from #76's final tree onto its base (files, or hunks of shared files), never by cherry-picking commits; it is filled in only where the cut does not build or test on that base.
- When every part is open, the tip of the stack has #76's tree (up to merges of main); #76 is then closed with a pointer to its parts.
- Benchmark dependencies are optional extras of experiments, never of krrood; benchmark data is downloaded outside the repository.
