Plan
- cram2#1257 (branch eql-implies, on cram2 main): the implies operator of EQL, split from #1241

Done
- 502598b97c: Implies, >> and implies; HasType >> in_/contains on a literal collection gives generated parts their domain; docs and tests
- test_eql, test_feature_extraction, test_underspecified_knowledge and test_ormatic/test_eql.py passed

Next
- Apply reviews as the user directs
- Found on main, not fixed: the probabilistic backend cannot draw a number or enum field from a domain (element_indices AttributeError, KeyError)
