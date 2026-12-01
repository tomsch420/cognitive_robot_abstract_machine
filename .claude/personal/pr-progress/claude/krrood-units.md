## Plan
- krrood.units (Quantity, DataSize, Rate, BitRate) from #472's ecdf83325 into krrood-core, DifferentQuantities into krrood/exceptions.py
- Rule fixes: kw_only, keyword-only params, from_bytes, whole_bytes, accumulated_amount

## Done
- Draft PR #62 open; plan item restored after the handover import wrongly dropped it as landed

## Next
- Tests first in test/krrood_test/test_units.py, then the module; krrood check, ruff, docformatter
- Promote to cram2 once ready
