PR cram2#1137 (draft): StillProgressing/Stalled count a hold pushed off its pose as unfinished work (part of issue cram2#1126, does not close it).

Plan
- Fix one hang mechanism (done); find what still hangs the SlideOvenRack campaign trials.

Done
- Fix and test pushed (9bad8a4d69, message reworded to "Part of"); local giskardpy 621 pass; neem-4 giskardpy 624 pass (2 pre-existing failures), coraplex stall files 59 pass.
- Issue repro trial does not hang reliably: 8/8 succeed with and without fix.
- Campaign with fix finished (/root/work/campaign_1126/campaign.sqlite): 20 of 64 time-outs, same as campaigns 13-15 (20,16,19). Fix does not remove them; in PR description.
- neem-4 container tom-cram-robocasa-experiments: /root/work/wt_1126 (patched, env /root/work/wt_1126_env.sh), /root/work/wt_1126_base (unpatched).

Next
- Replays of 16 timed-out trials done (/root/work/replay_1126/trial_*.log): 11 timed out again: 5 in 'pull at 90 degrees', 5 in 'pull the rest with the base', 1 in 'open the hand' (trial 15, with the fix); 3 collision violations, 2 succeeded. DUMP empty (Deferred children built at run time): need a watcher reading the expanded nodes.
- Asked user: measure why HoldPose in 'open the hand' stays off (commanded vs reached velocities), or investigate the two pull steps first.
