PR cram2#1143 (draft, bug-fix): rest check while holding still uses measured motion, fixes the time outs of cram2#1126.

Plan
- Rest check on the motion measured between ticks, no write into the world state (done).
- Address Luca's review (done).

Done
- 842a01027f fix + test; 6a0f861d21 after_compile forgets the measurement (Luca's review), fallback to commanded velocity kept (user decision: existing tests set world.state velocities).
- giskardpy statechart+executor 622 pass at 6a0f861d21; neem-4 replay of 16 timed out trials at 842a01027f: 0 time outs (before 11).
- Replied to Luca's thread (not resolved, fallback kept) and review.

Next
- Wait for Luca's answer; nothing else pending.
