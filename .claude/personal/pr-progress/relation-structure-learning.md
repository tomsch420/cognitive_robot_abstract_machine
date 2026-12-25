**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork draft #106 and upstream cram2#1305 at 0abea1df43; CI passed at 9c46938e58; the full suites last ran on neem-4 at 2f6c7fadb3, the tests affected since then pass locally.
- Grounding warns when it leaves a relation unconditioned because its structure was never seen in training.
- LucaKro's threads are answered and resolved; positions stay out of causal learning because they determine the counts.
- The length-independent sequence model is its own plan item, length-independent-part-sequences.
- The tree, rx expectation maximization and stratified learning (for what it partitions by) raise UnknownValuesError on rows with unknown values.
- marginal_log_likelihood is back on both circuits; part-chains (#97) scores rows with unknown fields by it.

**Next**
- Read CI at 0abea1df43.
- LucaKro reviews again (the review still requests changes).
- Tom discusses the API break with the code owners.
