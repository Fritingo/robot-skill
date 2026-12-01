#!/usr/bin/env bash
# Install the robot-infra v2 plugin/skills. Usage:
#   bash install.sh [--target antigravity|claude|codex|all] [--dry-run]
set -euo pipefail

TARGET="antigravity"
DRY_RUN=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --target) TARGET="${2:?--target needs a value}"; shift 2 ;;
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help) sed -n '2,3p' "$0"; exit 0 ;;
    *) echo "unknown argument: $1" >&2; exit 2 ;;
  esac
done
case "$TARGET" in antigravity|claude|codex|all) ;; *) echo "invalid --target: $TARGET" >&2; exit 2 ;; esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLUGIN_SRC="$ROOT/plugins/robot-infra"
[[ -f "$PLUGIN_SRC/plugin.json" ]] || { echo "plugin not found: $PLUGIN_SRC" >&2; exit 1; }

copy_dir() {  # src dst
  echo "  $1 -> $2"
  [[ "$DRY_RUN" == "1" ]] && return 0
  rm -rf "$2"
  mkdir -p "$(dirname "$2")"
  cp -r "$1" "$2"
}

install_skills() {  # skills root
  for s in \
    robot-infra-orchestrator \
    blender-mcp-usd \
    isaac-sim-scene-sim \
    isaac-sim-autonomy-sdg \
    ros2-isaac-bridge-ops \
    robot-infra-troubleshooting
  do
    copy_dir "$PLUGIN_SRC/skills/$s" "$1/$s"
  done
}

[[ "$DRY_RUN" == "1" ]] && echo "[dry-run] nothing will be written"
if [[ "$TARGET" == "antigravity" || "$TARGET" == "all" ]]; then
  echo "Antigravity plugin:"
  copy_dir "$PLUGIN_SRC" "$HOME/.gemini/config/plugins/robot-infra"
  if [[ -d "$HOME/.gemini/config/plugins/robot-infra-ros-isaac" ]]; then
    echo "NOTE: Legacy plugin found at ~/.gemini/config/plugins/robot-infra-ros-isaac"
    echo "      You may remove it to avoid duplicate/stale skill definitions:"
    echo "      rm -rf ~/.gemini/config/plugins/robot-infra-ros-isaac"
  fi
fi
if [[ "$TARGET" == "claude" || "$TARGET" == "all" ]]; then
  echo "Claude Code skills:"; install_skills "$HOME/.claude/skills"
fi
if [[ "$TARGET" == "codex" || "$TARGET" == "all" ]]; then
  echo "Codex skills:"; install_skills "$HOME/.codex/skills"
fi
echo "done"
