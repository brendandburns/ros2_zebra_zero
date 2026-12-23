#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

for tool in ament_uncrustify ament_flake8; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    echo "Missing $tool; install the ROS Ament lint tools and source ROS first." >&2
    exit 1
  fi
done

# Ament returns 1 when it reformats files, so verify the result separately.
if ! ament_uncrustify --reformat .; then
  echo "Checking the reformatted files..." >&2
fi
ament_uncrustify .
ament_flake8 .
