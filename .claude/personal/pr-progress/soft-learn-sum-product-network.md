Plan
- SoftLearn (plan item soft-learn-sum-product-network); fork PR #90, upstream draft cram2#1250

Done
- Implemented at 477d011046; all tests passed there (see PR description)
- 1d02e95952 merges cram2 main (references.bib: both citations kept); krrood SoftLearn/LearnSPN/structure tests 49 passed, krrood check --since cram2/main clean
- 533aa881d3: PR's arrays typed with array_types names (5 new: SampleLevels, SampleClusterValues, ClusterLevelValues, VariablePairValues, LevelPairValues); krrood tests 54 passed, check and pre-commit clean
- 81f8733a4c: review of cram2#1250 (Narenvasant, four threads you directed) done and resolved: weighted tables and k-means centroids reuse NaiveBayesMixture counting, k-means summary rewritten, sharpness documented (the paper gives no beta); 74 tests passed, check clean
- Upstream draft cram2#1250 opened with an API-break section; fork PR #90 links it

Next
- Benchmark results table (neem-4 container tom-soft-learn-sum-product-network) into both descriptions
- Narenvasant's review is still CHANGES_REQUESTED until re-reviewed
- Developer answers: stopping rule, venue, grid
- Experiments tests at 1d02e95952 not checked locally at 1d02e95952, 533aa881d3 or 81f8733a4c (ORM generation fails on this machine, also on cram2 main); read cram2#1250 CI
- User: discuss the API break with the krrood code owners before review is requested
