Plan
- cram2#1257 (branch eql-implies, on cram2 main): the implies operator of EQL, split from #1241

Done
- 502598b97c: Implies, >> and implies; HasType >> in_/contains on a literal collection gives generated parts their domain; docs and tests
- e1321cf240: review applied (checked_variable/checked_types, any iterable, TypeCheck and AttributeMembership in recognized_conditions.py, Where.conjuncts/split_conjunctions, StatedValue.is_left_open, ImpliedDomain from any where conditions, an(InspectionStep)); 9 threads replied and resolved
- At e1321cf240: test_eql + test_underspecified_knowledge + test_eql_rdr 1882 passed; pre-commit clean

Next
- Thread on Exists and general graph pattern detection left open: answered that Exists cannot carry a domain and a general matcher is a big separate change; user decides
- Found on main, not fixed: the probabilistic backend cannot draw a number or enum field from a domain (element_indices AttributeError, KeyError)
