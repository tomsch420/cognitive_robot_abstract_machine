Plan
- cram2#1260 (branch derived-associations, on cram2 main): associations with delegation, one class per domain class, stored alongside; split from #1241

Done
- 9e97c78bed: core patterns, Role on them, AlternativeMapping one per domain class, stored_alongside; tests on derived_summaries mimics; krrood and all ORM packages pass in the CI image
- 276e7f7d23: second class for one domain class refused when defined; families declare family_root; OtherPlantSummary moved into a test-local family; 948 krrood + 96 sdt/cramph ORM tests passed

Next
- When #1241 merges this again: FeatureDefinition must define family_root, or it gets no check
- User: discuss the api-break with the code owners before review is requested
