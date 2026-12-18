Plan
- cram2#1257 (branch eql-implies, on cram2 main): the implies operator of EQL, split from #1241

Done
- 502598b97c: Implies, >> and implies; HasType >> in_/contains on a literal collection gives generated parts their domain; docs and tests
- e1321cf240: first review applied (renames, any iterable, recognized_conditions.py, Where.conjuncts, StatedValue.is_left_open, ImpliedDomain from any where conditions)
- d95b2b5262: _values_stated_by_pattern_ on the expression classes replaces Match's isinstance chain (open/closed review); issue cram2#1263 opened for a general condition matcher; both threads replied and resolved
- At d95b2b5262: test_eql + test_underspecified_knowledge + test_eql_rdr 1882 passed; pre-commit clean
- 48562fba71: >> removed at the user's request, only implies(...) remains; 81 passed; LucaKro's thread replied and resolved

Next
- #1241: its removed gripper test must use implies(...) instead of >> when it returns
- Found on main, not fixed: the probabilistic backend cannot draw a number or enum field from a domain (element_indices AttributeError, KeyError)
