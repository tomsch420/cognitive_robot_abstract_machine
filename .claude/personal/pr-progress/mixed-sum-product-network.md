Plan
- Benchmark: MixedSumProductNetworkByValidation, LearningMethod.MIXED_SUM_PRODUCT_NETWORK
- Benchmark run on neem-4 (tom-mixed-sum-product-network), results table in PR #93
- Kickoff code review, PR description with deviations

Done
- a21af8f4dc LinearDensityDistribution and LinearDensityLayer (pieces of piecewise linear leaves)
- 9b0288a951 RDC, PiecewiseLinearLeafFitting, MixedSumProductNetwork; SumProductNetworkLearning split, IndependenceTestSumProductNetworkLearning keeps LearnSPN/SoftLearn steps
- Tests at 9b0288a951 in the container: krrood learning, distributions, tensorized, adapters 1875 passed; krrood check exit 0

Next
- methods.py registration and its tests
