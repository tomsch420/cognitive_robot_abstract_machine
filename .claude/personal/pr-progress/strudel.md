## strudel (plan circuit-learning-methods), tomsch420#81 (draft), upstream cram2#1194 (draft)

Plan:
- Strudel as published (eFlow + vMI splits of the centre-rooted Chow-Liu tree circuit, pseudocount 1, depth 1, patience 100); benchmark method StrudelByValidation on symbolic datasets.

Done:
- Library, benchmark method and tests at e3c912d038: 18 Strudel tests + 3 method tests pass locally; review (medium) applied.
- NLTCS: test LL -6.055 (paper -6.06), 714 splits, 103 s.
- Upstream draft cram2#1194 opened from tomsch420:strudel, label new-feature.

Next:
- Plants, MSNBC, Ad runs (scratchpad bench/all.log) -> results table in both descriptions.
- CI on cram2#1194 (experiments ORM can't be generated locally: coraplex fails on main).
- Left from review: keep best circuit instead of re-running the search (~2x time); tuple keys -> dataclass.
- Shared benchmark run against RAT-SPN and JPT (standing rule).
