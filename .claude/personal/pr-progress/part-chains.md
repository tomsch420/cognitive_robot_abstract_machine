Plan
- chain the parts of ordered relations with hidden states: states = root components of each part class template; transitions per pair of consecutive part classes
- 1 fit: assign training parts their most probable state, estimate start + transition tables (tests first)
- 2 ground: chain the conditioned part copies like an HMM instead of independent copies (rx circuits first)
- 3 measure on the furniture benchmark (front energy distance 0.17 -> towards 0.02, fit share ~96 %)

Done
- branch off structured-randomness (fb9d174378), draft PR #97, item recorded in progress

Next
- step 1, tests first, in krrood-probabilistic-models relational
