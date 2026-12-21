cram2#1280 (fork #95), branch learn-psdd.

Plan:
- Wait for the next upstream review round.

Done:
- Review rounds 1 (cc7d181c2b) and 2 (ad265ae285: patience in GreedyStructureSearch, index checks in is_applicable, shared GreedyStructureSearchByValidation) pushed, threads answered and resolved; Strudel dedup 8c589a73e1; speed-up e99d5d59ac.
- 78 tests pass, krrood check clean, NLTCS 239 ops / test -6.0494.
- Merged cram2 main cleanly (42b4f034e2), pushed; 1823 krrood + 102 benchmark tests pass. Both descriptions updated.
- Main's PyPI publish fixed in 0282577e93 (manylinux_2_28 image; numpy 2.5.5 has no manylinux2014 wheel), verified with cibuildwheel on neem-4.

Next:
- Nothing pending.
