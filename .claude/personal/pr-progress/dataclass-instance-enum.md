Plan
- DataclassInstanceEnum in krrood.patterns for cram2#1236 (cram2#1240, draft)

Done
- 283bb1f88c: base + metaclass, lookup by value, replace() documented, misuse exceptions
- f2d56fcdd7 (main merged): frozen no longer required (user's call); members compare by current fields, hash as the dataclass or by name
- new-feature label removed from cram2#1240
- Tests at f2d56fcdd7: test_patterns + test_development_tools 405 passed; krrood check --since origin/main and pre-commit clean

Next
- Follow-up: enums to switch to the base, listed on cram2#1236 (comment 7773247337); group 1 (callers reach through .value) first, one PR per framework, after #1240 merges
- Once #935's rule ships, name this base in it; krrollywood's three enums can switch after release
