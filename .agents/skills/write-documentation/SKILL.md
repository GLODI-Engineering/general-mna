---
name: write-documentation
description: Write or change any prose that makes a claim about this code - an architecture page, a module header, a README, a contract, a decision record, a release note, a journal entry. Use when adding documentation, when a document is found to be wrong, and - this is the step that keeps failing - whenever code is deleted or renamed.
---

# Write documentation that can be proven wrong

Five documents in this project were recently found asserting things that were not true. Each was
written accurately by someone who had just checked. Accuracy when written is not the property that
matters, because every one of them was overtaken by a later change and nothing went red.

"Keep the documentation up to date" was followed each time and produced all five. So this skill
says something else.

## Rules applied

- `AGENTS.md`: "Authority order" - mechanical gates outrank prose, including this prose.
- `docs/decisions/` holds *why*; it is never a substitute for an anchor on a *what*.

## Step 1 - Record or statement?

Decide this before writing a word. Everything else follows from it.

| | **Record** | **Statement** |
|---|---|---|
| Says | what was true on a date | what is true now |
| Examples | journal entry, release note, a measurement, a decision record's rationale | architecture page, module header, README, contract, badge, a decision record's *scope* |
| Carries a date | yes, always | no - which is why it has no excuse |
| When reality changes | **never edited.** Correcting it falsifies history | must be rewritten, or it is a lie |
| Anchor needed | no. The date is the anchor | **yes.** Step 3 |

This project is already good at records and the journal is trustworthy. All five failures were
statements quietly treated as records - written once, dated never, and left.

If what you are writing is a measurement, an observation, or an account of work done, make it a
record: give it a date, put it in `docs/journal/`, and stop. The rest of this skill is about
statements.

## Step 2 - Which repository's gates can prove this wrong?

**A document belongs in the repository whose CI can prove it wrong.**

A statement about `gsim-core`'s compiler, written in the editor's repo, cannot be checked by
either: the editor's CI does not build the compiler, and the compiler's CI never reads the editor's
prose. Such a document is not merely unverified - it is *unverifiable*, and it will rot silently.

If no repository's gates can reach the claim, you have three honest options, in order:

1. Move the document to the repository that can check it.
2. Narrow the claim until the local repository *can* check it.
3. Make it a record instead: date it, and let it say what was true then.

Writing it anyway, unanchored, in a repository that cannot see it, is the failure this skill
exists to prevent.

## Step 3 - Anchor it. Three tiers, strongest first

### Tier 1 - Executable: a gate checks the claim

The claim is enforced by something that fails the build. This project is already good at this -
`engine-catalogue-drift`, `The committed WebAssembly engine is the engine`, `keybinding-drift`,
`The examples still open, compile, and match their generators`, `licences-agree`. Each is a
document that cannot lie.

The technique existed for a long time before anyone pointed it at prose. Point it at prose.

### Tier 2 - Located: the claim names its code, and a gate checks the name

Use `scripts/check-anchored-statements.sh`, which is wired into CI. Mark the claim:

    <!-- anchored: crates/gsim-core/src/compile/mod.rs :: pub enum CompileError -->

The build fails when that file stops containing that text. A grep that fails the build is a weak
test and a strong document: it cannot tell you the prose is still *right*, but it guarantees
nobody deletes the subject without being told the prose exists.

For a claim that depends on something being **gone**:

    <!-- anchored-gone: crates/dae-runtime/src/linsolve.rs -->

Choose anchor text that is load-bearing, not incidental. Anchor to `pub enum CompileError`, not to
a comment or a blank line that happens to be nearby. An anchor you can satisfy by accident
protects nothing.

### Tier 3 - Dated: say when it was measured

Some claims genuinely cannot be gated - a benchmark number, a judgement about a third party, an
observation about a tool's behaviour. Give it the date it was established:

    As measured on 2026-12-02, factorisation is 0.03 s of a 6.33 s run.

This converts a statement into a record, and a record cannot go stale. It can only become
historical, which is honest.

**If a claim reaches tier 3 and is not actually a measurement, ask whether it is worth making at
all.** An ungateable assertion about current code is a liability with no owner.

## Step 4 - When code is deleted or renamed, find the statements about it

**This is the step that failed all five times.** A deletion is not finished when the code is gone
and the tests pass. It is finished when the prose that described it has been answered.

Before the change is committed:

1. `scripts/check-anchored-statements.sh` - anything anchored to what you touched fails here.
   This only covers what previous authors anchored, so it is a floor, not the job.
2. Grep the repository for the names you removed - the type, the function, the file stem, the
   flag - across `*.md`, `docs/`, module headers, `README.md`, and the workflow files.
3. For each hit, decide and act: rewrite the statement, delete it, or - if it was true on a date
   and reads as history - leave it and let its date carry it.
4. If the deleted thing was named in *another repository's* prose, say so in the pull request.
   Nothing else will.

A rename is a deletion with extra disguise. Treat it the same way.

## Step 5 - A contract document, written complete by construction

A contract is the hardest kind of statement, because its readers are in other repositories and its
failure mode is silence. `gsim-core#155` and `#157` set the pattern:

- **The contract lives with the thing that defines it**, not inside one of its implementations. A
  contract kept inside one consumer becomes a description of that consumer.
- **Every field says what absence means.** A field that is optional and silent about absence has
  no contract; each reader invents one, and they differ.
- **It ships fixtures.** A contract whose examples are prose is a contract two readers implement
  two ways. The fixtures are the tier-1 anchor: both sides test against the same bytes.
- **It says which part is the API.** When `code` is stable and `message` is not, write that down,
  or the message becomes the API by use - which is exactly how this project's engine ended up
  with consumers parsing its English, and its own binary scraping its `Debug` output.
- **Unknown values must render, not crash.** State it, and give a fixture containing one.

## What NOT to do

- Do not write a statement you cannot anchor and cannot date. Say less instead.
- Do not delete an anchor to make the gate pass. The gate failing is the gate working.
- Do not edit a record to make it true today. Write a new record; leave the old one.
- Do not describe behaviour you did not run. For anything user-visible, run it and attach what
  you saw (`AGENTS.md` invariant on rendering: produce the picture and look at it).
- Do not put a statement about another repository's code in this one.
