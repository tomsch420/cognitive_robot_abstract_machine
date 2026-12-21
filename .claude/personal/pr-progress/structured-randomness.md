Plan
- draft #76; now contains #89 (relation-and-entity-features) and main 051cf23cdb; later parts ported onto #89's reviewed APIs

Done
- merged #89 + main (d732c039ff, 8fdd3a0152); port fixes fb9d174378; merge-probe CLEAN vs main and #89 at fb9d174378
- krrood tests at fb9d174378: 4396 passed, 3 env-only failures (python -I loads old krrood)

Next
- rerun krrood-probabilistic-models, experiments, coraplex at fb9d174378
- for relational-structure-queries: structure drawing copies patterns, so #89's for_all/in_ choice of world objects fails (PatternWithConditionsCopied)
- consider retargeting #76 onto relation-and-entity-features while #89 is open
