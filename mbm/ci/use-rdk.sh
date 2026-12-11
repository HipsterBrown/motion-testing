#!/usr/bin/env bash
# Point go.mod's go.viam.com/rdk at a git ref (branch, tag or SHA) of viamrobotics/rdk.
# Restore with: git checkout go.mod go.sum
set -euo pipefail
ref="${1:?usage: use-rdk.sh <rdk ref>}"
dir="${RUNNER_TEMP:-$(mktemp -d)}/rdk-${ref//\//-}"
if [ ! -d "$dir" ]; then
  git clone --quiet --filter=blob:none https://github.com/viamrobotics/rdk "$dir"
fi
git -C "$dir" checkout --quiet "$ref"
go mod edit -replace go.viam.com/rdk="$dir"
go mod tidy
echo "rdk -> $ref ($(git -C "$dir" rev-parse --short HEAD))"
