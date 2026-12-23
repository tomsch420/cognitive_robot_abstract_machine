**Plan**
- Cut positions and successions of part classes from #76 onto cram2 main, with grounding conditioned on them.

**Done**
- Fork draft #106 and upstream cram2#1305 at 1dd3f0aa5a; CI was green at d52a72a6a4; LucaKro's type comment addressed with PartialPointType; suites match main on neem-4.
- Probed the conceptual concern: a structure never seen in training gets probability zero and grounding silently leaves its relation unconditioned.

**Next**
- Tom decides what grounding does with a ruled-out structure (warn, fall back to counts) and answers the open threads: list means ordered, notification, positions left out of causal learning.
- Discuss the API break with the code owners.
