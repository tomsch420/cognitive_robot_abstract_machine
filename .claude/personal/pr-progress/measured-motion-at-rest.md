PR cram2#1143 (draft, bug-fix): rest check while holding still uses measured motion, fixes the time outs of cram2#1126.

Plan
- Rest check on the motion measured between ticks, no write into the world state (done).
- Verify on the neem-4 replays of the timed out trials (done).

Done
- 842a01027f on measured-motion-at-rest: MotionControl measures position change per tick, checks every DOF of commanded connections (passive ones for drives), falls back to command before two ticks.
- New test fails before, passes after; giskardpy statechart+executor 622 pass locally; coraplex on neem-4 1252 pass, 3 flaky in test_underspecified_designator.py (fail on base too).
- neem-4 replay of 16 timed out trials (/root/work/replay_measured, tree /root/work/wt_measured): 0 time outs (before 11), 3 succeed, 10 collision violations, 3 did not finish.

Next
- Nothing pending; collision violations of the campaign are a separate problem.
