# Regression results

Results of `make regress`, run from the folder of this environment with the configurations of
`configs.list` and the runs of `regress.list`:

| Path | Content |
|---|---|
| `regress.txt` | One line per run: mode, configuration, test, seed, PASS or FAIL, exit code and log; the configuration list, date, host and simulator version on the first lines, and the totals on the last |
| `<mode>/<configuration>/build.log` | Compile and elaboration log of the configuration |
| `<mode>/<configuration>/<test>_s<seed>.log` | Simulation log of one run |
| `cov/` | Coverage reports of the merged database of the runs made with `COV=1` (`make cov-report`): `summary.txt`, `covergroups.txt`, `code_uncovered.txt`, `code_excluded.txt` (the items excluded by `cov/exclusions.tcl`, with their reasons), `imc.log` |
| `summary.md` | Tables of the regression and of the coverage (`make summary`) |

A run passes when the simulator exits with 0, the log has the line `<test> PASS`, and the log has
no `*E,` or `*F,` line. A configuration with `ELAB_FAIL=<name>` is only elaborated; its run passes
when elaboration fails with an error naming `<name>`. `make help` lists the targets and options.
