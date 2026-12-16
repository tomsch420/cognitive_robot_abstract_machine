## cutset-networks (fork PR #88)

### Plan
- krrood: cutset_network package: learner (info gain, 10 rows / 0.01 entropy, 1-Laplace, row weights), reduced-error pruning, rx circuit -> layered
- experiments: CNet, CNetP, MCNet (random responsibilities -> structures, tensorized EM), bagging + boosting registrations
- tests first; run in neem-4 container tom-cutset-networks; benchmark run vs hidden Chow-Liu tree

### Done
- bootstrap: branch, draft PR #88, plan record in progress
- container tom-cutset-networks being set up (clone /raid/users/tom_sch/repos/cram-cutset-networks)

### Next
- write krrood tests + learner
