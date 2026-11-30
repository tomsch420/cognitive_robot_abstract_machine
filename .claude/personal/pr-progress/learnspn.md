## Plan
- Rerun LearnSPN on the large datasets with the faster clustering (0da01f5256) and fewer shares
- JPT gives training rows probability 0 on allstate, diamonds, nyc_green_taxi: investigate (leaf supports)

## Done
- LearnSPN, shared TopDownStructureLearning + DiscreteLeafFitting with JPT (api-break on cram2#1100)
- All 8 /code-review high findings fixed (0da01f5256)
- Review threads on cram2#1100 (JPT raises UnsupportedStructureVariableError, no LearnSPN abbreviation in tests) fixed in c3577c6c0a, replied and resolved; 145 krrood tests pass on neem-4

## Next
- api-break: discuss with code owners before review
