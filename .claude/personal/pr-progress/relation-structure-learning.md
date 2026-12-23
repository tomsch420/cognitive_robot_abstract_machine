**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork draft #106 and upstream cram2#1305 at 2f6c7fadb3; CI was green at d52a72a6a4; LucaKro's type comment addressed with PartialPointType; suites match main on neem-4.
- Probed the conceptual concern: a structure never seen in training gets probability zero and grounding leaves its relation unconditioned, now with a warning. The PartNet experiments (chain-relational-part-fronts) are not affected.

**Next**
- Tom confirms why positions are left out of causal learning, so LucaKro's last thread can be answered; decides on a length-independent sequence model as a plan item.
- Discuss the API break with the code owners.
