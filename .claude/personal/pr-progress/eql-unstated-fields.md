### eql-unstated-fields (fork PR tomsch420#86, plan structural-trial-campaigns)

Plan
- Cut from #76's tree merged with main (739a82b9b9 in scratch), files or hunks onto main
- EQL core: UnstatedField(Treatment), UnstatedFieldDrawing, `...` in lists/sets/optional fields, cycle detection, exceptions; set patterns
- Probabilistic: RandomVariableDrawing.can_draw, UnderspecifiedParameters.field_drawing
- Verbalization, RDR target_attribute_name, docs; migrations (coraplex, sdt, experiments, tests)
- Left out: _value_conversion_, _pattern_copy_, PositionedElements, value_of_drawn_part, MatchedEntity._match_, access path values, entity candidates, structures, parameter_condition

Done
- Stack pass clean at main ce66c1e057; mode auto

Next
- Take the files and hunks, fill in where the cut does not build, run the krrood EQL and probabilistic tests
- Work on worktree branch, push to origin eql-unstated-fields (main checkout holds that branch)
