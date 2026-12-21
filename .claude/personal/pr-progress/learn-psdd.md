cram2#1280 (fork #95), branch learn-psdd.

Plan:
- Wait for the next upstream review round.

Done:
- Review round 1 (cc7d181c2b) and the Strudel deduplication (8c589a73e1) pushed; API breaks accepted.
- Profiling speed-up e99d5d59ac: Plants 500 ops 180->129 s, Ad 1000 ops 134->92 s, identical curves; 436 krrood + 6 experiments tests pass, krrood check clean, NLTCS unchanged (35 s). Both descriptions updated.

Next:
- Nothing pending. Left on purpose: Ad's 33 s variable-tree matching, and the queue's full scan of decision nodes after every operation (would need a redesign).
