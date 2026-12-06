# Round 2: incremental re-check and budget hiding (builder head 11cddc8)

```bash
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_TEST_DEBUG=0 CARGO_INCREMENTAL=0
R2_EDITS=600 cargo test --release -p forma-world --no-fail-fast \
  --test expect_verify_r2_incremental --test expect_verify_r2_budget -- --nocapture --test-threads 1
VERIFY_OUT=DIR cargo test --release -p forma-world --test expect_verify_r2_budget -- --nocapture   # DIR/budget_replies.jsonl
```

* New world source: a museum built as `forma.graph-export/1` JSON in the test (halls,
  hyphenated CamelCase names, a vitrine group, a vase in `Display` resting on a bracket in
  `Fixtures`), seeds 31-33 (property test), 41, 42, 77.
* Reference after every edit: the engine's `full` and a fresh session re-stating every claim
  from its current text. No undo / `tx` verb exists in graph sessions; save → restore of the
  session is exercised instead.
* `incremental/`: round-1 test status at 11cddc8, property-test output (1,503 edits), all r2
  test output. `budget/`: probe output and every reply (`replies.jsonl`, with the engine's
  estimate; o200k counted with tiktoken).
