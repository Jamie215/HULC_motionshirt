#!/usr/bin/env bash
# Claude Code hook (PreToolUse, Bash): refuse risky git commands.
#
# Claude Code sends the command it is about to run as JSON on stdin.
# Exit 0 lets it run. Exit 2 blocks it, and what we print on stderr is shown
# to Claude so it can explain or change course. CLAUDE.md asks for the same
# things; this hook makes sure they hold even if a rule is forgotten.
#
# Blocks:
#   1. `git push` to main or master (pushing main deploys / publishes).
#   2. If PROTECTED_PATHS is set: committing files that match it, and
#      `git add -f`, which would bypass .gitignore.

# Files that must never be committed (extended regex on paths from the repo
# root), and files that may be despite matching. Empty = check off.
PROTECTED_PATHS='\.(bin|csv|html)$|(^|/)(capture[^/]*|regress_data)/'
ALLOWED_PATHS=''

input=$(cat)

# Read a field from the JSON. Use jq or Python if present; otherwise fall
# back to the raw text (good enough for the patterns below).
field() {
  if command -v jq >/dev/null 2>&1; then
    printf '%s' "$input" | jq -r "$1 // empty" 2>/dev/null
  elif command -v python3 >/dev/null 2>&1; then
    printf '%s' "$input" | python3 -c "import json,sys
d=json.load(sys.stdin)
for k in '$1'.lstrip('.').split('.'): d=(d or {}).get(k) if isinstance(d,dict) else None
print(d or '')" 2>/dev/null
  else
    printf '%s' "$input"
  fi
}

cmd=$(field .tool_input.command)
cwd=$(field .cwd)
[ -n "$cwd" ] && [ -d "$cwd" ] || cwd=.

case "$cmd" in *git*) ;; *) exit 0 ;; esac

block() { echo "Blocked by .claude/hooks/guard-bash.sh: $1" >&2; exit 2; }

# Check each part of a chained command (a && b; c | d) on its own.
segments=$(printf '%s\n' "$cmd" | tr ';&|' '\n\n\n')
git_re='^[[:space:]]*git([[:space:]]+-C[[:space:]]+[^[:space:]]+)?[[:space:]]+'

while IFS= read -r seg; do
  # 1. Pushing to main or master.
  if printf '%s' "$seg" | grep -Eq "${git_re}push([[:space:]]|$)"; then
    args=$(printf '%s' "$seg" | sed -E "s/${git_re}push//")
    if printf '%s' "$args" | grep -Eq '(^|[[:space:]:+])(main|master)([[:space:]]|$)'; then
      block "never push to main or master. Push your branch and let the user open a pull request."
    fi
    branch=$(git -C "$cwd" rev-parse --abbrev-ref HEAD 2>/dev/null)
    if [ "$branch" = main ] || [ "$branch" = master ]; then
      block "you are on '$branch'. Create a branch (git switch -c <name>) and push that instead."
    fi
  fi

  [ -n "$PROTECTED_PATHS" ] || continue

  # 2a. `git add -f` / `--force` bypasses .gitignore, which guards recordings.
  if printf '%s' "$seg" | grep -Eq "${git_re}add([[:space:]].*)?[[:space:]](-f|--force|-[a-zA-Z]*f[a-zA-Z]*)([[:space:]]|$)"; then
    block "don't force-add files: .gitignore keeps recordings and patient data out of git. If a file really belongs in git, add an exception to .gitignore and say why."
  fi

  # 2b. Committing files that look like recordings or per-session outputs.
  if printf '%s' "$seg" | grep -Eq "${git_re}commit([[:space:]]|$)"; then
    staged=$(git -C "$cwd" diff --cached --name-only 2>/dev/null)
    bad=$(printf '%s\n' "$staged" | grep -E "$PROTECTED_PATHS" | { if [ -n "$ALLOWED_PATHS" ]; then grep -Ev "$ALLOWED_PATHS"; else cat; fi; })
    if [ -n "$bad" ]; then
      block "these staged files look like recordings or session outputs and must not be committed:
$bad
Unstage them with: git restore --staged <file>"
    fi
  fi
done <<< "$segments"

exit 0
