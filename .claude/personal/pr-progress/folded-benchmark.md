Plan
- settings.py: grid and host store block edges only (tests first in test_settings.py)
- Rerun RAT-SPN gradient descent baseline folded on neem-4 (numpy/jax/torch queries, jax/torch training)
- cirkit RAT-SPN timed by a standalone script in the container's own venv (GPLv3, scipy~=1.14 pin: kept out of the repo), torch only
- Comparison table into PR #91's description

Done
- Branch folded-benchmark, draft PR #91, item recorded in progress
- Decided by the developer: block edges only; cirkit outside the repo

Next
- Failing tests for the block-only grid and host, then the settings change
