PR cram2#1137 (draft): StillProgressing/Stalled count a hold pushed off its pose as unfinished work (issue cram2#1126).

Plan
- Fix in progress_monitors.py (AnyMonitoredTaskShortOfItsGoal watches every Task), test, validate on neem-4.

Done
- Fix and test pushed (798c837913); local giskardpy motion_statechart 621 pass; neem-4 giskardpy 624 pass (2 pre-existing failures), coraplex stall files 59 pass; issue repro trial 8/8 succeed.
- neem-4 worktrees in tom-cram-robocasa-experiments: /root/work/wt_1126 (patched, env /root/work/wt_1126_env.sh), /root/work/wt_1126_base (unpatched baseline).

Next
- 64 trial campaign with fix running: /root/work/campaign_1126/campaign.sqlite (before: 19/64 timed out); put result in PR description.
