**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork #106 and upstream cram2#1305 at 44080ae636, merged with cram2 main 2907c671cf; the krrood, models and causal experiments suites ran on neem-4 (only the known environment failures).
- AbdelrhmanBassiouny's review of 2026-12-26 is answered: position_variables and succession_* names, CircuitLearner as base of the learners, RelationCountEndpoint, a warning when there are too few positions, mypy findings, timings of the positions, the unread cache tuple of UnderspecifiedParameters removed.
- Positions stay out of causal learning because they determine the counts.
- The length-independent sequence model is its own plan item, length-independent-part-sequences.

**Next**
- Read CI at 44080ae636.
- LucaKro and AbdelrhmanBassiouny review again (both request changes).
- Tom discusses the API break with the code owners.
