### random-probabilistic-circuits (fork PR tomsch420#85, upstream draft cram2#1215)

Plan
- Benchmark methods for one XPC and the ensemble, grid search by validation within the training time
- Run the benchmark on neem-4 in `tom-random-probabilistic-circuits`, table in the PR

Done
- XPC on the shared region graph, compiled straight to layers; review of cram2#1215 addressed, all threads resolved (ca2cbb0805, 6406099efa)
- Merged cram2 main incl. #1204 (symbolic values as domain positions) (3589fe0350)
- Speed: shared leaves (56c2189ed8), product layers read only used child nodes (161eb3b7e1), one layer pair per tree depth (9f33135ffd); Plants EXPC10 learn 21->14.5 s, query 122->23 s
- Tests in the container: tensorized 1261, learning 374, benchmark 57 pass; krrood check clean

Next
- Benchmark methods and their test
- User: discuss the api-break with the code owners before review is requested
