#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source tools/env.sh
export MPLCONFIGDIR="$PWD/outputs/lazy_random_200_20261128/mpl_cache"
exec python -u baseline/view_comparison/lazy_random_200/run.py >> "$PWD/outputs/lazy_random_200_20261128/overnight.log" 2>&1
