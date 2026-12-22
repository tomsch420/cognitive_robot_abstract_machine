Plan
- part chains through hidden states (draft #97, stacked on #76); developer review next

Done
- f400cd0942: PartChain fit, HMM grounding in rx circuits; StructuralQuery keyword fix
- a357765067: layered chains via ChowLiuTree.build_layers (moved to chow_liu_tree.py); PointConditionedCopies shared
- furniture (JPT room sharing): front energy distance 0.165 -> 0.027 (copies 0.02); fit 0.961 -> 0.971
- tests at a357765067: part chains 7 passed; krrood 4402 (4 env-only); models 2800 (18 GUI)

Next
- coarser states; faster state assignment; RAT-SPN chains once #77 is under it (soft counts / LVD states)
