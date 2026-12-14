## random-events-groundwork (plan structural-trial-campaigns), tomsch420#83 (draft), upstream cram2#1204 (draft)

Plan (developer, 2026-12-14: fix the bindings' bugs and design problems in this PR, test on neem-4 with many workers):
- Bindings repair committed at 36cc8caa59; neem-4 suites (krrood, probabilistic models, experiments, sdt, coraplex) on branch vs main.

Done:
- Cut 7ef4927934, review fixes 020b135666, bindings 36cc8caa59 (pushed). Local: 135 random-events tests, 34 C++ gtests (ASan/UBSan) pass; speed equal, simple_sets reads ~30% faster.
- neem-4: trees /root/reg and /root/reg-main in tom-structural-trial-campaigns, runner /root/reg-suites.sh, logs /root/reg-logs/summary.txt.

Next:
- Compare suite failures with the baseline; fix regressions; update both PR descriptions (draft /tmp scratch body-head.md), add api-break upstream.
- Developer: port to #76? Bounds.normalize/denormalize? Abstract X in type[X]? Set.hash_map collisions in probabilistic models.
