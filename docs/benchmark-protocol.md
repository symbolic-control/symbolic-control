# Benchmark protocol

## Ablations

Compare one change at a time with the same commit, executable, model, fixed
partition, specification, and resource limits. Record the selected strategy,
worker count, memory budget, compiler profile, and machine. If a strategy can
fall back, record which path actually ran.

For storage and algorithm changes on the same symbolic relation, check that the
winning domain agrees. Compare policy decisions when both paths use the same
tie-break. Record wall time, peak resident memory, and transition queries. Run
several trials with alternating configurations and report the median and spread.

### Safety witness storage

Use `synthesize_safety_controller` with `SafetyWitnessStorage::buffered` and
`SafetyWitnessStorage::reuse_builder` for matched on-demand runs. Use an empty
`DensePolicyBuilder` for each trial. Both strategies keep the decisions of the
converged pass. Reuse trades the temporary witness pairs for a table reset per
pass, so measure both dense and sparse safety domains.

Set the predecessor's worker count to one for a serial comparison. The reverse
worklist is a separate experiment. A zero worklist budget forces the on-demand
solver.
