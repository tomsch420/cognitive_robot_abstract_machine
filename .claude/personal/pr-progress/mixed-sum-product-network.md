Plan
- Results table of the benchmark at b84bfeeed1 (its log shows 156 finished runs and no process left; check it completed) in fork PR #93 and cram2#1266
- User decides whether the leaf-range default changes or a flat tail is added; cluster-only fit is opt in since 0262ee3e2d (thread r4980505316 left open for the reviewer)
- User: discuss the API break (learners built from strategies, ORM schema, moved exceptions) with the code owners before review is requested

Done
- a21af8f4dc..0e2c89cbaf: linear densities, RDC, piecewise linear leaves, MSPN, strategy refactoring, cram2 main merged; tests and krrood check green at 0e2c89cbaf
- dd61ed5feb: exceptions only distributions raise moved to distributions/exceptions.py (review thread r4980521585, replied and resolved); 318 passed in /root/cram-review, krrood check exit 0
- Leaf range checked on diamonds (/root/cluster_range_check.py, /root/cluster_tail_check.py): stretch -19.77, cluster -7.75 with 58 impossible test rows, cluster+tail -7.87 with 1; replied, thread left open; nyc_green_taxi run going (/root/cluster-range-check.log)

- 0262ee3e2d: PiecewiseLinearLeafFitting(reaches_training_range=False) opt in; 363 learning + 259 ORM/distribution passed in /root/cram-review with ORM regenerated, krrood check exit 0

Next
- Add the taxi numbers to the thread when that run ends; sync /opt/cram to 0262ee3e2d and regenerate its ORM interfaces once no benchmark runs
