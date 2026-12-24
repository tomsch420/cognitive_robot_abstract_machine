Plan
- Structure-only judging on PartNet-Mobility (user's option 1): learn and judge the part structure, take geometry from the pieces of the nearest real training object.
- First make drawing fast enough (local scratch branch scratch-partnet-worlds, not pushed).

Done
- Profiled drawing (JPT, 120 objects, 20 drawn: 357 s, 73 % in StructureGrounding.ground, 70 % in log_truncated_in_place deep copies).
- 32924de991: structure circuits truncated on the positions alone and cached per (circuit, event), shared by registry and part groundings. Local tests green at 32924de991: test_feature_extraction 358 passed, test_underspecified_knowledge 97 passed.
- User said not to push parts-given-owner-attributes.

Next
- Re-time the 20-object draw on neem-4 once ssh answers again (unreachable since 2026-12-23 evening).
- Check run A (body pieces, /root/runs/learn_pieces.log); stop it only if the user says so.
- Implement option 1 (structure-only scoring, nearest-real geometry).
