### random-probabilistic-circuits (fork PR tomsch420#85, upstream draft cram2#1215)

Plan
- XPC learner `structure/extremely_randomized_circuit/` (draft written locally, untested), then its tests
- Benchmark methods for one XPC and the ensemble, grid search by validation
- Run on neem-4 in `tom-random-probabilistic-circuits`

Done
- Shared discretization `structure/variable_states.py` pushed (ab7ac8291e); Strudel tests 26+3 pass, krrood check clean
- Upstream draft cram2#1215 open (new-feature, api-break); code review of it found nothing
- Container set up; all 7 ORM interfaces generate there

Next
- Write the XPC tests, run them in the container, commit the learner
- User: discuss the api-break with the code owners before review is requested
