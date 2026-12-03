PR cram2#1137 (draft): StillProgressing/Stalled count a hold pushed off its pose as unfinished work (part of issue cram2#1126, does not close it).

Plan
- Fix one hang mechanism (done); find what still hangs the SlideOvenRack campaign trials.

Done
- Fix and test pushed (9bad8a4d69, message reworded to "Part of"); local giskardpy 621 pass; neem-4 giskardpy 624 pass (2 pre-existing failures), coraplex stall files 59 pass.
- Issue repro trial does not hang reliably: 8/8 succeed with and without fix.
- Campaign with fix (/root/work/campaign_1126/campaign.sqlite): 16 of 59 time-outs, same rate as campaigns 13-15 (20,16,19 of 64). Fix does not remove them.
- neem-4 container tom-cram-robocasa-experiments: /root/work/wt_1126 (patched, env /root/work/wt_1126_env.sh), /root/work/wt_1126_base (unpatched).

Next
- Replays of the 16 timed-out trials with a step watcher running: /root/work/replay_1126/trial_*.log (STEP / DUMP lines). Find the hanging step and nodes, report in issue/PR.
