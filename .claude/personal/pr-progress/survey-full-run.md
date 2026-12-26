## Plan
- Fix what the runs of the survey protocol expose, run everything on neem-4, tables for the paper

## Done
- Uniform leaves, host evaluation speed, ensemble time, memory probe; code review applied; #104 and #108 merged
- First full run stopped before it finished; results kept in /root/circuit-learning-results/survey
- Up to 0.1 % of the rows without density is still ranked normally; heatmap of all methods is the main figure
- Fairness rules approved by the user and implemented: one hour per training, methods that cannot stop count as time, infinite loss ends training, trainings a limit ended are counted, mixed datasets standardized
- New run prepared: container tom-circuit-learning-benchmark (GPU), frozen copy /root/runs/full-3, start script /root/run-full-3.sh

## Next
- Start /root/run-full-3.sh only when the user says so
- Afterwards the trainings with missing values, then the tables and the paper
- The user decides on threadpoolctl
