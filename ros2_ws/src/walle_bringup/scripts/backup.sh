#!/usr/bin/env bash
# Back up what lives only on this Pi's SD card to a private GitHub repo
# (adhossain/wall-e-backup), so a dead card loses nothing that matters:
#
#   claude/   Claude Code's conversations (gzipped) and memory for this project,
#             plus ~/.claude/settings.json
#   walle/    ~/.walle: calibration.json, HuskyLens names, IR keymap, web certs
#   system/   reference copies: boot config, the installed systemd units,
#             crontab, installed package lists
#
# NEVER copied: the Claude login (~/.claude/.credentials.json, ~/.claude.json),
# the GitHub token (~/.config/gh), SSH keys, the Wi-Fi password (/etc/netplan),
# the images pasted into chats (~/.claude/uploads).
# Code, docs, sudoers, service files and the USB-link netplan are in the robot
# repo already. RESTORE.md (from backup-RESTORE.md here) says how to put it all back.
#
#   backup.sh            run once
#   backup.sh --if-due   only if the last good run is over 20 h old. Cron runs
#                        this hourly: a fixed 03:30 run was missed for 10 days
#                        while the robot was switched off at night to charge.
#   BACKUP_DIR=... backup.sh    use another local clone

set -euo pipefail

REPO="adhossain/wall-e-backup"
DEST="${BACKUP_DIR:-$HOME/wall-e-backup}"
PROJECT="$HOME/.claude/projects/-home-adnan-wall-e"
HERE="$(cd "$(dirname "$0")" && pwd)"
export PATH="/usr/local/bin:/usr/bin:/bin:$PATH"

log() { echo "$(date '+%F %T') backup: $*"; }

STAMP="$HOME/.cache/walle-backup.last"      # touched after every good run
if [ "${1:-}" = "--if-due" ] && [ -n "$(find "$STAMP" -mmin -1200 2>/dev/null)" ]; then
    exit 0
fi

if [ ! -d "$DEST/.git" ]; then
    gh repo clone "$REPO" "$DEST"
fi
cd "$DEST"
git pull --quiet --rebase 2>/dev/null || true    # empty on the first run

cp "$HERE/backup-RESTORE.md" RESTORE.md     # how to put it all back

# -- Claude Code: conversations + memory ---------------------------------------
mkdir -p claude/project
# Everything except the big .jsonl transcripts, which go in gzipped below.
rsync -a --delete --exclude '/*.jsonl' --exclude '*.jsonl.gz' "$PROJECT/" claude/project/
for f in "$PROJECT"/*.jsonl; do
    [ -e "$f" ] || continue
    out="claude/project/$(basename "$f").gz"
    # Only re-compress a transcript that changed (-n: no timestamp, so an
    # unchanged one compresses to identical bytes and git sees no change).
    if [ ! -e "$out" ] || [ "$f" -nt "$out" ]; then
        gzip -9 -n -c "$f" > "$out.tmp" && mv "$out.tmp" "$out"
    fi
done
# Subagent transcripts inside the session folders, gzipped the same way.
find claude/project -name '*.jsonl' -type f -exec gzip -9 -n -f {} +
cp -p "$HOME/.claude/settings.json" claude/ 2>/dev/null || true

# -- Robot state not in git ------------------------------------------------------
rsync -a --delete --exclude /voice/ --exclude /gemini_key "$HOME/.walle/" walle/    # not the voice recordings or the API key

# -- System reference copies -------------------------------------------------------
mkdir -p system
cp -p /boot/firmware/config.txt /boot/firmware/cmdline.txt system/ 2>/dev/null || true
cp -p /etc/systemd/system/walle.service /etc/systemd/system/wall-e-camera.service system/ 2>/dev/null || true
crontab -l > system/crontab.txt 2>/dev/null || true
dpkg --get-selections > system/dpkg-selections.txt
pip list --user --format=freeze > system/pip-user.txt 2>/dev/null || true
uname -a > system/uname.txt

# -- Safety net: refuse to push anything that looks like a login -------------------
if find . -path ./.git -prune -o -type f \( -name '.credentials.json' -o -name '.claude.json' \
        -o -name 'hosts.yml' -o -name 'id_*' \) -print | grep -q .; then
    log "a credential file slipped into $DEST -- not pushing"; exit 1
fi

git add -A
if git diff --cached --quiet; then
    log "nothing changed"
    touch "$STAMP"
    exit 0
fi
git commit --quiet -m "backup $(date '+%F %T')"
git push --quiet -u origin HEAD
log "pushed: $(git log -1 --format=%h) ($(du -sh --exclude=.git . | cut -f1) of files)"
touch "$STAMP"
