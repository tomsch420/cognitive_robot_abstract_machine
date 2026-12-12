Plan:
- Strudel as published, plus continuous variables as quantile intervals with uniform leaves (user's choice, 2026-12-12), a time limit and replay of the best splits.
- Full experiment on neem-4 (user: run everything there): every benchmark method with a hyperparameter search on diamonds, allstate_claims_severity, kdd_cup_99, then queries of each best variant; Strudel's paper datasets rerun on neem-4.

Done:
- Library + benchmark method at 22b4eb5aaf (24 Strudel tests, 3 method tests pass locally); review (medium) applied; both PR descriptions current.
- Paper datasets on neem-4 (8 h limit): NLTCS -6.055, Plants -13.854, Ad -16.945, MSNBC -6.044 (paper -6.05); in both PR descriptions.
- part-finding-robocasa-experiments container stopped (user: free the GPU); restart with docker start.
- neem-4 ROS container: worktree /root/strudel; search pass 1 running (2 GPU + 8 CPU shares, log strudel-tuning.log); followup.sh queued: pass 2 repeats failed/OOM/timed-out runs (1 GPU share, 3 h evaluation allowance), pass 3 repeats host-OOM runs (3 CPU shares), then queries -> strudel-queries.log ('done' at the end). Earlier attempts in strudel-tuning-first-attempt / strudel-tuning-attempts.

Next:
- When strudel-queries.log says done: summary.sh, results table of the search in both PR descriptions (KDD timeouts came from evaluating 4.5M rows in the 30 min allowance).
- CI on cram2#1194.
