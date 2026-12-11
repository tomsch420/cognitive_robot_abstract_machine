## strudel (plan circuit-learning-methods), tomsch420#81 (draft), upstream cram2#1194 (draft)

Plan:
- Strudel as published, plus continuous variables as quantile intervals with uniform leaves (user's choice, 2026-12-12), a time limit and replay of the best splits.
- Full experiment on neem-4: every benchmark method with a hyperparameter search on diamonds, allstate_claims_severity, kdd_cup_99 (user's choice), then queries of each best variant.

Done:
- Library + benchmark method at 22b4eb5aaf (24 Strudel tests, 3 method tests pass locally); review (medium) applied; both PR descriptions current.
- NLTCS test LL -6.055 (paper -6.06); Plants -13.854 (paper -13.72), 2869 s.
- neem-4: worktree /root/strudel (ORM regenerated), env /root/strudel-env.sh; tuning driver /root/strudel-tuning/tune.sh {run|queries} --output ..., summary tune_summary.py; smoke run /root/circuit-learning-results/strudel-tuning-smoke (diamonds, 60 s).

Next:
- Smoke run -> fix failures -> full search (30 min per training) into /root/circuit-learning-results/strudel-tuning, then queries of the best variants, results table in both PR descriptions.
- MSNBC, Ad Strudel runs (laptop scratchpad bench/all.log).
- CI on cram2#1194.
