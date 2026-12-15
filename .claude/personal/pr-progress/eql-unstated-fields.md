### eql-unstated-fields (fork PR tomsch420#86, plan structural-trial-campaigns)

Plan
- Cut from #76's tree merged with main (739a82b9b9 in scratch), files or hunks onto main
- EQL core: UnstatedField(Treatment), UnstatedFieldDrawing, `...` in lists/sets/optional fields, cycle detection, exceptions; set patterns
- Probabilistic: RandomVariableDrawing.can_draw, UnderspecifiedParameters.field_drawing
- Verbalization, RDR target_attribute_name, docs; migrations (coraplex, sdt, experiments, tests)
- Left out: _value_conversion_, _pattern_copy_, PositionedElements, value_of_drawn_part, MatchedEntity._match_, access path values, entity candidates, structures, parameter_condition

Done
- Stack pass clean at main ce66c1e057; mode auto
- Local WIP commit 840c30c7c9 on worktree branch worktree-validated-swinging-knuth (not pushed, untested): files and hunks taken, later parts' pieces removed (_value_conversion_, _pattern_copy_, PositionedElements, value_of_drawn_part, MatchedEntity._match_, PatternWithConditionsCopied, parameter_condition test, relational_grounding rename)

Next
- Docs: drop "relations when its registry gives their structures" in underspecified.md; check match.md wording on optional fields
- grep main for remaining `field=...` on required fields; run krrood EQL, probabilistic, coraplex, sdt, experiments tests; krrood check, pre-commit
- Push with `git push origin HEAD:eql-unstated-fields` (main checkout holds that branch), update PR #86 description, plan.kickoff_review
