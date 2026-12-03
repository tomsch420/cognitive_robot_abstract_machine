PR cram2#1136 (draft): trials whose steps are a relational part, plan item structural-trial-campaigns / trial-records-with-steps.

Plan
- Rescoped 2026-12-03: steps typed to an abstract step class, step kinds as concrete subclasses; list ordered, set unordered. Drop the step kind enum, position, StepPositionsNotConsecutive and count_of_kind.
- Blocked until polymorphic-exchangeable-parts and ordered-and-unordered-relations land.

Done
- 8ed241d143, 484cc5ef27 pushed: first design (enum kind, position, counts per kind), 7 tests, review fixes.
- Plan restructured (new track relational-structure), announced on tracking issue 65.

Next
- After the two prerequisite items land: rework the mimic and TrialWithSteps, update the PR description.
