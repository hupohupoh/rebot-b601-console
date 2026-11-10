#!/usr/bin/env bash
# Optional, explicit setup only. Never opens CAN or launches a motor controller.
set -euo pipefail
target="${1:-$HOME/rebot_control}"
python_bin="${2:-python3.11}"
sdk_commit=3524ebc5316985d6d74fe30269ae771fea715507
if [[ -e "$target" ]]; then
  printf 'Refusing existing destination: %s\nChoose a new empty destination.\n' "$target" >&2
  exit 2
fi
command -v git >/dev/null
command -v uv >/dev/null || { printf 'Install uv separately before running this optional setup.\n' >&2; exit 2; }
"$python_bin" -c 'import sys; assert (3,10) <= sys.version_info[:2] < (3,12), "SDK requires Python 3.10 or 3.11"'
mkdir -p -- "$target"
target="$(cd -- "$target" && pwd -P)"
git clone --no-checkout https://github.com/Seeed-Projects/reBotArm_control_py.git "$target/sdk"
git -C "$target/sdk" checkout --detach "$sdk_commit"
test "$(git -C "$target/sdk" rev-parse HEAD)" = "$sdk_commit"
# Respect the reviewed SDK lockfile; never use the existing LeRobot venv.
UV_CACHE_DIR="$target/cache" UV_PROJECT_ENVIRONMENT="$target/env" UV_PYTHON_DOWNLOADS=never \
  uv sync --frozen --no-dev --project "$target/sdk" --python "$python_bin"
UV_CACHE_DIR="$target/cache" uv pip check --python "$target/env/bin/python"
printf '\nCreated isolated SDK environment: %s/env\nPinned source: %s\n' "$target" "$sdk_commit"
printf 'No hardware was connected or enabled. Calibration and a verified feedback freshness adapter remain required.\n'
