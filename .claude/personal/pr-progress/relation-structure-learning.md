**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork draft #106 and upstream cram2#1305 at 9c46938e58; the full suites last ran on neem-4 at 2f6c7fadb3, the tests affected since then pass locally.
- Grounding warns when it leaves a relation unconditioned because its structure was never seen in training.
- LucaKro's threads are answered and resolved; positions stay out of causal learning because they determine the counts.
- The length-independent sequence model is its own plan item, length-independent-part-sequences.
- The tree and rx expectation maximization raise UnknownValuesError on rows with unknown values.
- marginal_log_likelihood was removed here, but part-chains (#97) needs it to score rows with unknown fields.

**Next**
- Decide whether marginal_log_likelihood comes back here or with part-chains.
- Read CI at 9c46938e58.
- LucaKro reviews again (the review still requests changes).
- Tom discusses the API break with the code owners.
