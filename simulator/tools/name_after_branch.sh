#!/bin/zsh
set -eu
program=${1:A}
project=${0:A:h:h:h}
folder=${program:h}/named
branch=$(git -C "$project" branch --show-current 2>/dev/null || true)
rm -rf "$folder"
mkdir -p "$folder"
ln "$program" "$folder/${${branch:-${project:t} (copy)}//\//-}"
