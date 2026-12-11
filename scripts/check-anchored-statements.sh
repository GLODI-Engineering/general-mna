#!/usr/bin/env bash
# Every anchored statement still says something true about the code it names.
#
# A statement about code is a claim that can rot. This gate makes the middle tier of
# `.agents/skills/write-documentation` executable: a prose claim names the file it is about and
# a literal string that must still be in it, and the build fails when that stops being so.
#
# Two markers, both usable inside any comment syntax (Markdown `<!-- -->`, Rust `//`, shell `#`):
#
#   anchored: <path> :: <literal text that must appear in it>
#   anchored-gone: <path>          -- the claim depends on this path NOT existing
#
# `anchored-gone` is the one that failed us repeatedly: a module header outlived the code it
# described, because deleting code does not make any document go red. Now it can.
#
# The skill directory and this script are skipped, so their examples are not themselves checked.
set -euo pipefail

cd "$(dirname "$0")/.."

fail=0
note() { printf '%s\n' "$*" >&2; }

# Only tracked files, so a stray scratch file cannot fail the build.
mapfile -t tracked < <(git ls-files)

for file in "${tracked[@]}"; do
  case "$file" in
    .agents/skills/* | scripts/check-anchored-statements.sh) continue ;;
  esac
  [ -f "$file" ] || continue
  # Binary files have nothing to say.
  grep -Iq . "$file" 2>/dev/null || continue

  while IFS= read -r line; do
    case "$line" in
      *anchored-gone:*)
        path=$(printf '%s' "$line" | sed -e 's/.*anchored-gone:[[:space:]]*//' -e 's/[[:space:]]*-->.*$//' -e 's/[[:space:]]*$//')
        [ -n "$path" ] || { note "$file: an anchored-gone marker names no path"; fail=1; continue; }
        if [ -e "$path" ]; then
          note "$file: claims '$path' is gone, but it exists"
          fail=1
        fi
        ;;
      *anchored:*)
        body=$(printf '%s' "$line" | sed -e 's/.*anchored:[[:space:]]*//' -e 's/[[:space:]]*-->.*$//')
        path=${body%% :: *}
        text=${body#* :: }
        if [ "$path" = "$body" ] || [ -z "$text" ]; then
          note "$file: an anchor needs '<path> :: <text>', got: $body"
          fail=1
          continue
        fi
        if [ ! -f "$path" ]; then
          note "$file: anchored to '$path', which does not exist"
          fail=1
          continue
        fi
        if ! grep -qF -- "$text" "$path"; then
          note "$file: '$path' no longer contains: $text"
          fail=1
        fi
        ;;
    esac
  done < "$file"
done

if [ "$fail" -ne 0 ]; then
  note ""
  note "An anchored statement no longer matches the code it names."
  note "Either the statement is now false and must be rewritten, or the anchor needs re-pointing."
  note "Do not delete the anchor to make this pass."
  exit 1
fi

count=$(
  { git ls-files | xargs -r grep -lI -e 'anchored:' -e 'anchored-gone:' 2>/dev/null || true; } \
    | { grep -v -e '^\.agents/skills/' -e '^scripts/check-anchored-statements\.sh$' || true; } \
    | wc -l | tr -d ' '
)
echo "anchored statements: every claim in $count file(s) still matches the code it names"
