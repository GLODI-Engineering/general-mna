# Skills shared with every repository

A skill is a step-by-step procedure written so that **any** model follows it the same way. The
rules in [`../../AGENTS.md`](../../AGENTS.md) say *what* must hold; a skill says *how* a particular
job is done.

| Skill | Use it when |
|---|---|
| [`write-documentation`](write-documentation/SKILL.md) | Writing or changing any prose that claims something about this code - an architecture page, a module header, a README, a decision record, a journal entry - and **whenever code is deleted or renamed**. |
| [`write-a-gate`](write-a-gate/SKILL.md) | Adding, changing or relying on a gate - a test, a CI job, a check script, a hook - writing a list by hand, or copying a file in from another repository. |

Both are written in GLODI-Engineering/gsim-core and copied here byte for byte, with the scripts
that hold them (`scripts/check-skill-copies.sh`, `scripts/check-advertised-gates-tracked.sh`,
`scripts/check-anchored-statements.sh`), by the owner's decision on gsim-core#158 and #170.
[`COPIED_FROM_GSIM_CORE`](COPIED_FROM_GSIM_CORE) lists them, and CI's
`shared-files-match-gsim-core` job runs `check-skill-copies.sh`, which fails when a copy differs
from gsim-core's default branch. A change to any of them is made in gsim-core first.

This repository's own recurring workflows (commit, verify a circuit model, record a gotcha) are
in [`../../.claude/skills/`](../../.claude/skills/).
