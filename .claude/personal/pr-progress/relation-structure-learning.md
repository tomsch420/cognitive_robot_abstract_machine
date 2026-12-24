**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork draft #106 and upstream cram2#1305 at 2f6c7fadb3; suites match main on neem-4 apart from one crashed test worker, which passes alone.
- Grounding warns when it leaves a relation unconditioned because its structure was never seen in training.
- LucaKro's threads are answered and resolved; positions stay out of causal learning because they determine the counts.
- The length-independent sequence model is its own plan item, length-independent-part-sequences.

**Next**
- LucaKro reviews again (the review still requests changes).
- Tom discusses the API break with the code owners.
