# Contributor licence signatures

This branch holds one file: `signatures/version1/cla.json`, the record of who has agreed to
`CLA.md` and when. The CLA workflow writes it; nobody writes it by hand.

It is a branch of its own, with no connection to the code, for one reason. The default branch
requires every change to arrive through a pull request, and the workflow's `GITHUB_TOKEN` is not a
bypass actor for that rule, so a signature committed to the default branch is refused outright.
Rather than open that rule up for every workflow in the repository, the signatures live here, where
the rule does not reach.

**Before merging a contribution from outside GLODI-Engineering, read
`signatures/version1/cla.json` on this branch.** The check on a pull request asks for the
agreement; it does not enforce it. This file is the record that the agreement was given.