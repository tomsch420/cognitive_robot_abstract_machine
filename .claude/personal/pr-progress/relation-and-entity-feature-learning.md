## Plan
- Review round on cram2#1278 (fork #96) addressed; awaiting re-review by Narenvasant.

## Done
- be7b393414: uncomputable aggregation statistic left undetermined (the old except kept the value, so grounding raised); `part_classes_in`/`class_of` merged into their callers; `df` -> `dataframe` (API break on `preprocess_dataframe`, listed in the description).
- Three review threads replied to and resolved; both descriptions updated.
- Tests at be7b393414 on neem-4 (/root/pr1278): krrood feature_extraction + causal 344 passed, confidence_aware_eql 10 passed; krrood_probabilistic_models_test 2797 passed before the fallback fix. `krrood check` clean on the changed lines.

## Next
- CI on be7b393414 not read yet. Narenvasant's CHANGES_REQUESTED review needs a re-review.
- #1241 stacks on this branch: restack it onto be7b393414 (it may call `preprocess_dataframe(df=...)` / `part_classes_in`).
