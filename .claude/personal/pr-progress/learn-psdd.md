**Plan**
- Vtree by bottom-up max-weight matching on average pairwise MI
- Initial fully factorized circuit from the vtree (StructuredDeterministicCircuit.from_vtree)
- Clone operation; exact split/clone simulation (LL gain, size added); greedy search by gain per size
- Benchmark method LearnPSDD; tests and runs in neem-4 container tom-learn-psdd

**Done**
- Draft PR #95 with plan, defaults and deviations

**Next**
- Stand up tom-learn-psdd on neem-4
- Write failing tests for vtree, initial circuit, simulation exactness
