### eql-unstated-fields (fork PR tomsch420#86, upstream draft cram2#1220, plan structural-trial-campaigns)

Plan
- Cut from #76's tree merged with main, files or hunks onto main; later parts' pieces left out
- Review the cut, fix what it finds; user reviews cram2#1220

Done
- Pushed 18c9e8f3bd to origin eql-unstated-fields (worked on worktree branch; main checkout holds eql-unstated-fields)
- Filled in: RelationalGrounding draws unstated fields with RandomVariableDrawing; remaining field=... migrations
- Tests at 18c9e8f3bd: krrood EQL 1997 passed; underspecified_knowledge + feature_extraction 267 passed; pre-commit clean
- Upstream draft cram2#1220 opened at the user's request, labels api-break, new-feature

Next
- Not checked locally: coraplex and experiments tests (coraplex ORM does not generate: PlanExecutor in plans/underspecified.py; pr2_controllers_msgs missing), sdt test_gcs.py (iai_objects missing) - run on neem-4
- User: discuss the api-break with the code owners before review is requested
