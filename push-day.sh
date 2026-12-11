#!/usr/bin/env bash
# End-of-day push: ./push-day.sh "what got done" "what still needs doing"
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
REMOTE=biobuzz
if ! git remote get-url "$REMOTE" >/dev/null 2>&1; then
  echo "Missing remote '$REMOTE'. Add it with: git remote add biobuzz https://github.com/sandsrobotics/biobuzz27050.git" >&2
  exit 1
fi
URL=$(git remote get-url "$REMOTE")
if [[ "$URL" != "https://github.com/sandsrobotics/biobuzz27050.git" ]]; then
  echo "Refusing to push: '$REMOTE' points to unexpected repo ($URL)." >&2
  echo "Expected https://github.com/sandsrobotics/biobuzz27050.git" >&2
  exit 1
fi
DONE="${1:-}"; TODO="${2:-}"
[ -z "$DONE" ] && read -rp "What got done today? " DONE
[ -z "$TODO" ] && read -rp "What still needs to be done? " TODO
DATE=$(date +%F)
{ echo "## $DATE"; echo "- **Done:** $DONE"; echo "- **To do:** $TODO"; echo; } >> DEVLOG.md
git add -A
git commit -m "$DATE: $DONE" -m "Done: $DONE" -m "Still to do: $TODO" || echo "(nothing new to commit)"
git push -u "$REMOTE" "$(git branch --show-current)"
echo "Pushed to $URL"
