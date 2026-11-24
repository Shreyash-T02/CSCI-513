#!/bin/bash
# Fixes the garbled characters in the Claude/tmux terminal (run INSIDE Docker).
# Cause: LANG is empty, so tmux falls back to ASCII. Backups: *.bak-20261102
set -e
cd ~
for f in .zshrc .bashrc .profile; do cp -n "$f" "$f.bak-20261102"; done

grep -q 'LANG=C.UTF-8' .zshrc || { printf '%s\n' \
  '# UTF-8 so tmux / Claude Code draw correctly (added 2026-11-02)' \
  'export LANG=C.UTF-8 LC_ALL=C.UTF-8' 'alias tmux="tmux -u"' ''; cat .zshrc; } > .zshrc.new && mv .zshrc.new .zshrc
grep -q 'LANG=C.UTF-8' .bashrc  || printf '\n%s\n%s\n' 'export LANG=C.UTF-8 LC_ALL=C.UTF-8' 'alias tmux="tmux -u"' >> .bashrc
grep -q 'LANG=C.UTF-8' .profile || printf '\n%s\n' 'export LANG=C.UTF-8 LC_ALL=C.UTF-8' >> .profile

# Prompt theme expects "Font Awesome" icon fonts that aren't installed -> garbled
# icons in EVERY terminal (tmux or not). Switch to icons that normal fonts have.
cp -n .p10k.zsh .p10k.zsh.bak-20261102
sed -i 's/POWERLEVEL9K_MODE=awesome-fontconfig/POWERLEVEL9K_MODE=compatible/' .p10k.zsh
rm -f ~/.cache/p10k-instant-prompt-*.zsh ~/.cache/p10k-dump-*.zsh

[ -f .tmux.conf ] && cp -n .tmux.conf .tmux.conf.bak-20261102
cat > .tmux.conf <<'EOF'
set -g default-terminal "tmux-256color"
set -ga terminal-overrides ",xterm-256color:Tc,*256col*:Tc"
set-environment -g LANG C.UTF-8
set-environment -g LC_ALL C.UTF-8
set -g mouse on
set -g history-limit 50000
set -sg escape-time 10
EOF
tmux source-file ~/.tmux.conf 2>/dev/null || true
echo "Done. Close ALL terminals and open new ones (inside tmux: tmux -u attach)."
