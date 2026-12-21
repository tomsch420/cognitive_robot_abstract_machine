## Plan
- Address Narenvasant's review on cram2#1278 (fork #96): try-except in `FeatureDefinition.latent_variable_values`, one-caller `part_classes_in`/`class_of`, `df` abbreviation.
- Test on neem-4 (tom-structural-trial-campaigns, tree /root/pr1278, `bash /root/pr1278-env.sh`, at most 20 xdist workers).

## Done
- Inlined `part_classes_in` into `counts_in` and `class_of` into `part_classes_stated_in`.
- Renamed `df` -> `dataframe` in `hold_enumeration_members` and `preprocess_dataframe` (API break on main's `preprocess_dataframe`).
- Found the try-except kept the unparseable value, so grounding's `_is_concrete_statistic` would raise on it: now it is left out (undetermined). Test `test_a_statistic_that_cannot_be_calculated_is_left_undetermined`.

## Next
- Run krrood_test + krrood_probabilistic_models_test, commit, push via `maintenance push`, reply to the three threads, update PR description.
