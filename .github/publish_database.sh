#!/usr/bin/env bash
# Exports the database for every commit on main since the last publish (.github/workflows/publish-database.yml).
# usage: publish_database.sh <checkout of main, full history> <checkout of the database branch> [<skipped list file>]
#
# The database branch's `published-from` holds the main commit the last publish went up to. Every main commit after
# it (main's own, first parent) that touched the table or the export is exported, oldest first, each with its own code, commit and date, so no
# database that was on main is left out (a run dropped while another waited, or one that failed) and history.json
# lists them in the order main had them. With no `published-from` yet (the first publish): main's tip only.
# A commit whose export fails (a table its own tests refuse) is skipped and the rest still exported, but loudly: builds
# cut from it can never take a downloaded database. The script still writes every file and `published-from`, lists the
# skipped commits (on stdout and, when given, one a line in the skipped list file) and exits 3; any other failure exits
# with its own code before writing `published-from`. A `published-from` that is not a commit of main's history up to
# its tip fails at once, before anything is written.
set -euo pipefail
lib=$(cd "$1" && pwd)
pub=$(cd "$2" && pwd)
skipped_file=${3:-}
skipped=()
marker="$pub/published-from"
tip=$(git -C "$lib" rev-parse HEAD)
if [ -f "$marker" ]; then
  from=$(cat "$marker")
  # a commit of main's history, or nothing is written: an empty or wrong one would skip every commit since
  if ! [[ "$from" =~ ^[0-9a-f]{40}$ ]] || ! git -C "$lib" merge-base --is-ancestor "$from" "$tip"; then
    echo "::error::published-from is '$from', not a commit of main's history up to $tip: correct it on the database branch"
    exit 1
  fi
  # first parent: only commits that were main's tip, never a merged branch's own commits
  commits=$(git -C "$lib" rev-list --first-parent --reverse "$from..$tip" -- core/module_tables.py core/database.py)
else
  commits=$tip
fi
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
for c in $commits; do
  rm -rf "$work/bluepilot_lateral"
  mkdir "$work/bluepilot_lateral"
  git -C "$lib" archive "$c" | tar -x -C "$work/bluepilot_lateral"
  if (cd "$work" && python3 -m bluepilot_lateral.core.database "$pub" --commit "$c" --date "$(git -C "$lib" log -1 --format=%cI "$c")"); then
    echo "exported $c"
  else
    echo "::error::the database at $c was not exported"
    skipped+=("$c")
  fi
done
echo "$tip" > "$marker"
if [ ${#skipped[@]} -gt 0 ]; then
  echo "skipped: ${skipped[*]}"
  if [ -n "$skipped_file" ]; then
    printf '%s\n' "${skipped[@]}" > "$skipped_file"
  fi
  exit 3
fi
