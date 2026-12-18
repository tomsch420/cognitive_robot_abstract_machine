Plan
- Fix the open review findings: line stored by its value at x = 0 loses precision far from zero; uncapped histogram bins; mode outside a right-open segment; zero density beyond the training range (user's decision)
- Full benchmark of MSPN and LearnSPN in tom-mixed-sum-product-network, results table in PR #93

Done
- a21af8f4dc, 9b0288a951, 24d00602d8: linear densities, RDC, piecewise linear leaves, MSPN, benchmark method
- Review fix pushed: sampling clamps the square root (linear density tests and MSPN tests 25 passed)
- Tests in the container: krrood 1875 passed (9b0288a951), circuit learning 97 passed (24d00602d8), krrood check exit 0

Next
- Fix the precision finding first (store the line by its densities at the bounds)
- Start the benchmark only after the fixes are pulled into the clone
