Plan
- Kickoff code review (/code-review medium --fix mixed-sum-product-network), push its fixes
- Full benchmark of MSPN and LearnSPN in tom-mixed-sum-product-network, results table in PR #93

Done
- a21af8f4dc linear density distribution and layer; 9b0288a951 RDC, piecewise linear leaves, MSPN, base split; 24d00602d8 benchmark method, leaves cover the training range
- Tests in the container: krrood 1875 passed (9b0288a951), circuit learning 97 passed (24d00602d8), krrood check exit 0
- Smoke run (smoke-diamonds): NLTCS trained in 1:40; diamonds still running when the session stopped

Next
- Rerun the code review (the first run reviewed the wrong #93, an upstream giskardpy PR)
- Start the benchmark only after the review's fixes are pulled into the clone (runner imports from /opt/cram)
