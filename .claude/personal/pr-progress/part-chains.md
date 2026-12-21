Plan
- part chains through hidden states (draft #97, stacked on #76); developer review next

Done
- f400cd0942 pushed: PartChain fit, HMM grounding in rx circuits, layered refusal; StructuralQuery keyword fix
- furniture (JPT room sharing, 3 seeds x 5 folds): front energy distance 0.165 -> 0.027 (copies 0.02), fit 0.961 -> 0.971; learning 3.7 s -> 60.7 s
- tests at f400cd0942: part chains 6 passed; krrood 4401 passed (4 env-only); models 2801 passed (18 GUI, also failing on #76)

Next
- coarser states (split on the part's own fields only) instead of leaves split on owner statistics
- faster state assignment (rows evaluated one at a time); RAT-SPN chains
