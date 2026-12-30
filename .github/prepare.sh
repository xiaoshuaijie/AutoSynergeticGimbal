#!/usr/bin/env bash
# Populate an empty CI workspace using the same revisions as the BSP.
set -euo pipefail
ci=$(cd "$(dirname "$0")" && pwd)
while read -r path commit src; do
  case "$src" in
    mirrors/*) src="$ci/$src" ;;
    https://*) if [[ -n ${BSP_SOURCE:-} ]]; then src="$BSP_SOURCE/$path"; fi ;;
  esac
  git clone -q --no-checkout -- "$src" "$path"
  git -C "$path" checkout -q --detach "$commit"
  test "$(git -C "$path" rev-parse HEAD)" = "$commit"
  echo "$path $commit"
done < "$ci/dependencies.lock"
