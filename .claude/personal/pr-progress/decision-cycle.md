**Plan** (PR #111, stacked on #103)
- Measure the requests of an agent on the stored circuits of the finished benchmark.

**Done**
- Measurement, `--decision-cycle` option, tests, krrood check pass on neem-4.
- Running since 2027-01-02 08:19 on neem-4 (tom-circuit-learning-benchmark, /root/cycle-measurement/run.log, output decision-cycle) with the first version, whose mode check came first: circuits it failed on stored no requests.
- Fixed: mode check last, rows ModeCheck and RequestMode. /root/cycle-measurement/follow_up.sh (follow_up.log) waits for the first run, carries its finished runs into output decision-cycle-2, repeats the rest there. Replaced by follow_up_repeats.sh, which does this without a comparison run. RoboCasa trials ran from 09:03, so times after Plants are rough.

**Next**
- Check decision-cycle-2. User (2027-01-02): rough results first, load does not matter now; the undisturbed run comes later.
- Show the user the numbers; the paper changes only after they decided with the co-author.
