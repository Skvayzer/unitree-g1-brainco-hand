#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ -n "${CONDA_EXE:-}" && -x "${CONDA_EXE}" ]]; then
  conda_bin="${CONDA_EXE}"
elif [[ -x "${HOME}/miniforge3/bin/conda" ]]; then
  conda_bin="${HOME}/miniforge3/bin/conda"
elif [[ -x "${HOME}/miniconda3/bin/conda" ]]; then
  conda_bin="${HOME}/miniconda3/bin/conda"
else
  echo "Conda was not found. Install Miniforge or Miniconda first." >&2
  exit 1
fi

cd "$repo_dir"
exec "$conda_bin" run --no-capture-output -n braincogui \
  python "$repo_dir/ui_client/ui_client.py"
