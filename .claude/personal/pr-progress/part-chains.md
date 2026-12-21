Plan
- chain the parts of ordered relations with hidden states (root components of each part class template); transitions per pair of consecutive part classes
- measure on the furniture benchmark (front energy distance 0.17 -> towards 0.02, fit share ~96 %)

Done
- f400cd0942 (local): PartChain fit + HMM grounding of chained copies in rx circuits; layered circuits refuse; test_part_chains 6 passed (shelf mimic: neighbours of one finish 46 % -> 17 %)
- fixed StructuralQuery positional call in LayeredProbabilisticCircuit.marginal_log_likelihood

Next
- read regression runs (krrood_probabilistic_models_test, krrood_test) and the chained furniture run, then push + PR description
- states are fine (JPT leaves, 80 for boards): coarser states, e.g. leaves split on the part's own fields only
