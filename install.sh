#!/usr/bin/env bash
set -euo pipefail
src="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project="${1:-$HOME/rc_football_sim}"
[[ -f "$project/worlds/football_arena.sdf" ]] || { echo "Existing world not found: $project/worlds/football_arena.sdf"; exit 1; }
[[ "$src" != "$(cd "$project" && pwd)" ]] || { echo 'Run from the extracted package, not from the project directory.'; exit 1; }
backup="$project/backup_before_clean_$(date +%Y%m%d_%H%M%S)"
mkdir "$backup"
if [[ -e "$project/scripts" ]]; then mv "$project/scripts" "$backup/scripts"; fi
if [[ -e "$project/start.sh" ]]; then mv "$project/start.sh" "$backup/start.sh"; fi
mkdir -p "$project/scripts"
cp "$src/scripts/autonomous_control.py" "$src/scripts/keyboard_control.py" "$project/scripts/"
cp "$src/start.sh" "$project/start.sh"
chmod +x "$project/start.sh"
echo "Installed clean controller. Original files preserved in: $backup"
echo "Run: cd '$project' && bash start.sh"
