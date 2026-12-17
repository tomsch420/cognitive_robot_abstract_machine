Plan
- cram2#1259 (branch keyword-only-data-access-object-conversion, on cram2 main): to_dao and from_dao become to_data_access_object and from_data_access_object, keyword-only; split from #1241

Done
- f026d2650e: methods, helper, callers, docs; tests of the using packages pass in the CI image

Next
- Once merged: #1241 merges main and renames its own uses (to_dao_conversion.py, test_stored_alongside.py)
- User: discuss the api-break with the code owners before review is requested
