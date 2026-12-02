PR #61 (draft, fork, base main): krrood_image domain model with Color moved out of SemDT, plan item krrollywood / krrimage.

Plan
- Verify at d262747cd4: CI and the ROS dependent SemDT, robokudo and giskardpy tests.
- Open to cram2 once verified (#527 landed as cram2#1019 on 2026-12-02).

Done
- Merged main (f39a4d45c1): version files follow main, krrood_image back in the workspace, CI job and dependents, Color imports and calls main added moved.
- Ported krrood_image onto Point[vector] and frame axes, generic over the coordinate type, tests first with symbolic coordinates (d262747cd4).
- Merge probe against main 896524d5 clean at d262747cd4; krrood_image 328, version and ORM interface 211 tests pass; pre-commit with krrood check passes.

Next
- Mark ready (your call) so CI runs; check the ROS dependent tests in a ROS environment.
