**Plan** (PR #111, stacked on #103)
- Measure the requests of an agent on the stored circuits of the finished benchmark; prepared only, the user discusses it with the co-author first (2027-01-01).

**Done**
- Measurement, `--decision-cycle` option of the runner, tests; all circuit_learning tests and krrood check pass on neem-4.
- Trial on a copy of the benchmark database: 4 circuits, 400 requests stored; copy deleted.
- neem-4, container tom-circuit-learning-benchmark: frozen code /root/runs/decision-cycle, start script /root/cycle-measurement/start.sh (works on its own copy of the database, 380 runs, refuses to start anything else).

**Next**
- User: say whether to run it (1 to 5 hours, maybe longer).
- Afterwards: update abstract, 5.3, 5.4, 5.6 and Figure 3 of the paper.
- Not measured: how the best of 50 samples compares with the mode, which the plan item mentions.
