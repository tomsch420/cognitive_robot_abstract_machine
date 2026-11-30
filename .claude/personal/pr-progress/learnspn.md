## Plan
- Rerun LearnSPN on the large datasets with the faster clustering (0da01f5256) and fewer shares
- JPT gives training rows probability 0 on allstate, diamonds, nyc_green_taxi: investigate (leaf supports)

## Done
- LearnSPN, shared TopDownStructureLearning + DiscreteLeafFitting with JPT (api-break on cram2#1100)
- All 8 /code-review high findings fixed (0da01f5256); tests on neem-4 pass (107 + 19 krrood, 35 benchmark)
- PR tables: JPT -inf test-row percentages and LL of the supported rows

## Next
- api-break: discuss with code owners before review
