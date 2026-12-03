PR cram2#1137 CLOSED (did not solve issue cram2#1126; branch stall-of-unheld-holds kept on fork). Debugging #1126 continues here.

Plan
- Find why SlideOvenRack plans hang (done), then agree a fix with the user.

Done
- Root cause of the hangs: a Deferred step waiting for its child chooses only when the robot holds still (Statechart._let_waiting_nodes_choose_their_child -> compiler.when_held_still -> MotionControl.before_recompile, every commanded DOF |velocity| <= speed_at_rest 1e-3, added 8fcd72e98b). In physics the wrist robot0_joint6 sits 0.3-0.5 mrad past its upper limit 3.7525 (pushed by the bar contact); the controller commands -overshoot/dt ~ -0.04 rad/s every tick, the joint never moves, so the velocity check never passes and the step waits until the 880 s limit. Seen in 6 of 6 hanging replays (/root/work/replay2_1126/trial_*.log on neem-4, watcher /root/work/replay_nodes.py).

Next
- Ask user which fix: rest check on measured motion / ignore a DOF beyond its limit whose command only returns it / timeout on holding still; then TDD fix PR (labels bug-fix).
