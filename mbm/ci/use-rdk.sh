#!/usr/bin/env bash
# Point go.mod's go.viam.com/rdk at a git ref (branch, tag or SHA) of viamrobotics/rdk.
# The last stdout line is MBM_RDK=<ref>@<sha>; workflows export it. Restore with: git checkout go.mod go.sum
set -euo pipefail
ref="${1:?usage: use-rdk.sh <rdk ref>}"
dir="${RUNNER_TEMP:-$(mktemp -d)}/rdk-${ref//\//-}"
if [ ! -d "$dir" ]; then
  git clone --quiet --filter=blob:none https://github.com/viamrobotics/rdk "$dir"
fi
git -C "$dir" fetch --quiet origin "$ref" && git -C "$dir" checkout --quiet FETCH_HEAD
go mod edit -replace go.viam.com/rdk="$dir"
go mod tidy
sha=$(git -C "$dir" rev-parse --short HEAD)
echo "rdk -> $ref ($sha)"
echo "MBM_RDK=$ref@$sha"
