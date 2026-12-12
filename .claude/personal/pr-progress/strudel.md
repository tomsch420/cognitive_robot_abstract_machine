Plan:
- Strudel as published, plus continuous variables as quantile intervals with uniform leaves (user's choice, 2026-12-12), a time limit and replay of the best splits.
- Full experiment on neem-4 (user: run everything there): every benchmark method with a hyperparameter search on diamonds, allstate_claims_severity, kdd_cup_99, then queries of each best variant; Strudel's paper datasets rerun on neem-4.

Done:
- Library + benchmark method at 22b4eb5aaf (24 Strudel tests, 3 method tests pass locally); review (medium) applied; both PR descriptions current.
- Laptop (old code, no time limit): NLTCS -6.055, Plants -13.854, Ad -16.945, MSNBC stopped at 4 h.
- neem-4 ROS container: worktree /root/strudel; search running (tune.sh run -> /root/circuit-learning-results/strudel-tuning, log strudel-tuning.log); followup.sh queued (Strudel 160 intervals, then tune.sh queries -> strudel-queries.log); paper runs paper.sh <dataset> 8 h -> /root/circuit-learning-results/strudel-paper/*.log.

Next:
- When done: summary.sh, inspect failed jobs (allstate regularized HCLT 128, pruning and growing 96), results table (search + paper runs from neem-4) in both PR descriptions.
- CI on cram2#1194.
