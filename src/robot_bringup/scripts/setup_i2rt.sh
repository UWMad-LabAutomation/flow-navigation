#!/usr/bin/env bash
# Copyright 2026 Zach Gaier
# Licensed under the Apache License, Version 2.0.
# Build in isolation. Never install the client's NumPy into the ROS interpreter.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="${FLOW_VENV_ROOT:-$(cd "$here/../../.." && pwd)/.venv}"
mkdir -p "$root/wheels"
root=$(realpath "$root")
touch "$root/COLCON_IGNORE"
unset PYTHONPATH PYTHONHOME
export PIP_DISABLE_PIP_VERSION_CHECK=1 PIP_CACHE_DIR="$root/pip-cache"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
pin=4d4c8e33324078a65211ec181ff93b54d2da5e93
src="$root/i2rt-src"
if [[ ! -e "$src" ]]; then
    git init -q "$src"
    git -C "$src" remote add origin https://github.com/i2rt-robotics/i2rt.git
    git -C "$src" sparse-checkout set --no-cone '/pyproject.toml' '/i2rt/**/*.py' \
        '/i2rt/**/*.xml' '/i2rt/**/*.yaml' '/i2rt/*.py' '/i2rt/**/linearbot*'
    git -C "$src" fetch --depth=1 --filter=blob:none origin "$pin"
    git -C "$src" switch --detach FETCH_HEAD
fi
if [[ $(git -C "$src" rev-parse HEAD) != "$pin" || -n $(git -C "$src" status --porcelain) ]]; then
    echo "Expected a clean i2rt checkout at $pin. Choose another FLOW_VENV_ROOT." >&2
    exit 1
fi
python3.12 -m venv "$root/i2rt"
python3.12 -m venv --system-site-packages "$root/swerve"
client="$root/i2rt/bin/python"
server="$root/swerve/bin/python"
# Exact sdist and digest recorded in i2rt's uv.lock. Use its PEP 517 build isolation.
url=https://files.pythonhosted.org/packages/4a/2a/d1c1639bf76699ab1c3c1281101372f2b749d0ad8aee4c19200947b92785
sha=71d003bf0ff9aa0031d4520b0290a5ffa6458149f5afce8be3ed6d6fba49ea64
wheel="$root/wheels/ruckig-0.19.4-cp312-cp312-linux_$(uname -m).whl"
if [[ ! -f "$wheel" ]]; then
    "$client" -m pip wheel --no-deps -w "$root/wheels" "$url/ruckig-0.19.4.tar.gz#sha256=$sha"
fi
"$client" -m pip install "$wheel" -r "$here/../client-requirements.txt"
printf '%s\n' "$src" > "$root/i2rt/lib/python3.12/site-packages/flow_client.pth"
"$client" -B -c 'from i2rt.flow_base.flow_base_client import FlowBaseClient'
"$server" -m pip install "$wheel" "$(grep '^portal==' "$here/../client-requirements.txt")"
"$server" -c 'import numpy, portal, ruckig; print("Server NumPy", numpy.__version__)'
if [[ ${1:-} == --test ]]; then
    "$client" -m pip install pytest pyyaml mujoco==3.8.1
    "$client" -B -m pytest -p no:cacheprovider -q "$src/i2rt/flow_base/tests"
fi
