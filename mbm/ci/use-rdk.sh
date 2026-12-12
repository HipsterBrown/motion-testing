#!/usr/bin/env bash
# Point go.mod's go.viam.com/rdk at a git ref (branch, tag or SHA) of an rdk repo (default viamrobotics/rdk).
# The last stdout line is MBM_RDK=<ref>@<sha>; workflows export it. Restore with: git checkout go.mod go.sum
set -euo pipefail
ref="${1:?usage: use-rdk.sh <rdk ref> [owner/repo]}"
repo="${2:-viamrobotics/rdk}"
dir="${RUNNER_TEMP:-$(mktemp -d)}/rdk-${repo//\//-}-${ref//\//-}"
if [ ! -d "$dir" ]; then
  git clone --quiet --filter=blob:none "https://github.com/$repo" "$dir"
fi
git -C "$dir" fetch --quiet origin "$ref" && git -C "$dir" checkout --quiet FETCH_HEAD
go mod edit -replace go.viam.com/rdk="$dir"
go mod tidy
sha=$(git -C "$dir" rev-parse --short HEAD)
echo "rdk -> $ref ($sha)"
echo "MBM_RDK=$ref@$sha"
