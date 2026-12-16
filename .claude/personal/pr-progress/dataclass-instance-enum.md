Plan
- DataclassInstanceEnum in krrood.patterns for cram2#1236 (cram2#1240, draft)

Done
- 283bb1f88c: base + metaclass, lookup by value, replace() documented, misuse exceptions
- f2d56fcdd7 (main merged): frozen no longer required (user's call); members compare by current fields, hash as the dataclass or by name
- Tests at f2d56fcdd7: test_patterns + test_development_tools 405 passed; krrood check --since origin/main and pre-commit clean

Next
- User: remove the new-feature label set on cram2#1240? (main's new rule: pr_label.yml sets labels)
- Once #935's rule ships, name this base in it; krrollywood's three enums can switch after release
