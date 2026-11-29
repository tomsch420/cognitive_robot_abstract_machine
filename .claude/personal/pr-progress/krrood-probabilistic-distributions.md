## PR cram2#1096 krrood-probabilistic-distributions

### Plan
- Developer reviews; stacked on #1094, so it carries #1094's commits until that merges

### Done
- e09a8c3ada: random_events/probabilistic_model moved to krrood-random-events/krrood-probabilistic-models (krrood.* namespace), classes_of_package skips generated ORM interfaces, AtomicFileReplacement fixes the krrood xdist collection race, install-alone check loads only a declared core
- neem-4 (container tom-krrood-probabilistic, clone /raid/users/tom_sch/repos/cram-krrood-probabilistic) at e09a8c3ada: krrood 3999, probabilistic models 2067 passed; every other failure also fails on #1094's head e715bd24d7
- krrood check --since e715bd24d7 passes

### Next
- CI on e09a8c3ada not read yet
- PyPI trusted publishers for pypi-krrood-random-events / pypi-krrood-probabilistic-models (developer)
- Discuss the api-break with the krrood code owners
