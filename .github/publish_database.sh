#!/usr/bin/env bash
# Exports the database for every commit on main since the last publish (.github/workflows/publish-database.yml).
# usage: publish_database.sh <checkout of main, full history> <checkout of the database branch>
#
# The database branch's `published-from` holds the main commit the last publish went up to. Every main commit after
# it that touched the table or the export is exported, oldest first, each with its own code, commit and date, so no
# database that was on main is left out (a run dropped while another waited, or one that failed) and history.json
# lists them in the order main had them. With no `published-from` yet (the first publish): main's tip only.
# A commit whose export fails (a table its own tests refuse) is skipped with a warning; the next one goes on.
set -euo pipefail
lib=$(cd "$1" && pwd)
pub=$(cd "$2" && pwd)
marker="$pub/published-from"
tip=$(git -C "$lib" rev-parse HEAD)
if [ -f "$marker" ]; then
  commits=$(git -C "$lib" rev-list --reverse "$(cat "$marker")..$tip" -- core/module_tables.py core/database.py)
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
    echo "::warning::the database at $c was not exported"
  fi
done
echo "$tip" > "$marker"
