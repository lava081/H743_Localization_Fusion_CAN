#!/usr/bin/env bash
set -euo pipefail
rust_project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
rust_repo_dir="$(cd -- "$rust_project_dir/.." && pwd)"
export RUSTUP_HOME="${RUSTUP_HOME:-$HOME/.rustup}"
export CARGO_HOME="${CARGO_HOME:-$HOME/.cargo}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$rust_repo_dir/build/rust-target}"
export PATH="$CARGO_HOME/bin:$PATH"
cd "$rust_project_dir"
python3 "$rust_project_dir/vendor/prepare_embassy.py"
# Keep firmware panic locations stable when the pinned dependency is external.
exec cargo --config "target.thumbv7em-none-eabihf.rustflags=[\"--remap-path-prefix=$rust_repo_dir/build/deps/embassy-stm32-0.6.0=vendor/embassy-stm32\"]" "$@"
