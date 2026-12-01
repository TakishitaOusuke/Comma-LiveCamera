#!/bin/sh
# Re-append YOUR OWN extra SSH public key to the comma key file if a GitHub
# key refresh wiped it.
#
# Why this exists: on the comma four, sshd reads authorized keys from
# /data/params/d/GithubSshKeys (NOT ~/.ssh/authorized_keys). That file is
# refreshed from your GitHub keys when you re-enter your username in the
# device UI, which drops any manually added key. This script runs as an
# ExecStartPre of muse-tailscaled.service and puts the extra key back.
#
# WARNING: the stock file has NO trailing newline. Appending without a
# leading newline glues both keys into one unparseable line and locks you
# out of SSH completely (learned the hard way). The printf below starts
# with '\n' on purpose.
#
# Setup: replace KEY with your public key and MARKER with a distinctive
# substring of it.
KEY='ssh-ed25519 AAAA... your-public-key'
MARKER='distinctive-substring-of-your-key'
F=/data/params/d/GithubSshKeys
grep -q "$MARKER" "$F" 2>/dev/null || printf '\n%s\n' "$KEY" >> "$F"
exit 0
