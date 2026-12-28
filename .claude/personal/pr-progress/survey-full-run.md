## Plan
- Fix what the runs of the survey protocol expose, run everything on neem-4, tables for the paper

## Done
- Up to 0.1 % of the rows without density is still ranked normally; heatmap of all methods is the main figure
- Fairness rules approved by the user and implemented: one hour per training, methods that cannot stop count as time, infinite loss ends training, trainings a limit ended are counted, mixed datasets standardized
- New run prepared: container tom-circuit-learning-benchmark (GPU), frozen copy /root/runs/full-3, start script /root/run-full-3.sh

- A training that overruns returns its best finished circuit; StepMix queries on jax and torch, and the memory of the likelihood timing fixed (found by the smoke run)
- Asked by the user: every model tried is in the database. Circuits of all trainings, configured methods, loss curves, machine share and limits are stored in results.sqlite (a83db444b5)
- Fixed from the smoke runs: torch GPU memory limit, room for a step in the GPU share, ensembles without time for a second component, memory probe of huge torch circuits, queries stored one by one, exact queries before truncation; smoke database holds every circuit, all tests pass (fde4defe8f)
- Clean pause (`runner pause`), asked for by the user

## Next
- Full benchmark running on neem-4 since 2026-12-27 20:54 (/root/run-full-3.sh, 21 runs in parallel)
- Approved by the user: rerun out-of-memory runs with 60 GB after the search and at the end, training likelihood on a sample (899065e61e); first time one run, then start the two scripts in /root again
- Afterwards the trainings with missing values, then the tables and the paper
- Decided by the user: the heatmap and tables of the paper are generated directly from the benchmark database (no JSON export)
- Decided by the user: the decision cycle and CPU/GPU measurements are stored through ORMatic when they are redone, instead of JSON
- The user decides on threadpoolctl
