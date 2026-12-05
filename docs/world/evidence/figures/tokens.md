# Tokens to create and to query a figure

Tokenizer: `tiktoken` o200k_base (and cl100k_base), offline, 2026-12-05. Session CLI
`forma-world` (`world` and `ask` tools).

| item | text | o200k | cl100k |
|---|---|---|---|
| create (tool + statement) | `world make ann : person female age=34 height=1.68m mass=62kg` | 19 | 19 |
| create, minimal | `world make ann : person female` | 6 | 6 |
| create reply | `WORLD r2 / MADE ann person female 34y 1.680m 62.0kg worst target 0.05% rig 163 bones 116ms -> ask ann` | 40 | 41 |
| query | `ask ann` | 2 | 2 |
| query reply | the `FIGURE …` report (heights, widths, girths, lengths, reach, segment masses, doorway/seat, rig) | 295 | 291 |

Create round trip 19 + 40 = 59 tokens (target ≤ 60); query reply 295 (budget 300).
