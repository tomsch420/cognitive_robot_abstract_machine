## Plan
- Rerun LearnSPN on the large datasets with the faster clustering (0da01f5256) and fewer shares
- JPT gives training rows probability 0 on allstate, diamonds, nyc_green_taxi: investigate (leaf supports)

## Done
- LearnSPN, shared TopDownStructureLearning + DiscreteLeafFitting with JPT (api-break on cram2#1100)
- All 8 /code-review high findings fixed (0da01f5256); review threads fixed in c3577c6c0a
- Docs CI fix: JPT tutorial migrated from c45 to keyword-only expand (51b4bc54c8); its cells run locally

## Next
- Check CI on cram2#1100 at 51b4bc54c8 (other jobs were still pending when the docs job failed)
- api-break: discuss with code owners before review
