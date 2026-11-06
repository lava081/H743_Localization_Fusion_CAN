#!/usr/bin/env bash
set -euo pipefail
rust_project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
rust_repo_dir="$(cd -- "$rust_project_dir/../.." && pwd)"
export RUSTUP_HOME="$rust_repo_dir/.runtime/toolchains/rustup"
export CARGO_HOME="$rust_repo_dir/.runtime/toolchains/cargo"
export CARGO_TARGET_DIR="$rust_repo_dir/.runtime/build/h743-rust"
export PATH="$CARGO_HOME/bin:$PATH"
rust_release_requested=0
rust_previous_arg=""
for rust_cargo_arg in "$@"; do
    if [[ "$rust_cargo_arg" == "--release" || "$rust_cargo_arg" == "--profile=release" ||
          ( "$rust_previous_arg" == "--profile" && "$rust_cargo_arg" == "release" ) ]]; then
        rust_release_requested=1
    fi
    rust_previous_arg="$rust_cargo_arg"
done
if (( rust_release_requested )) && [[ -z "${WHEEL_PROFILE:-}" || -z "${WHEEL_PROFILE_SHA256:-}" ]]; then
    printf '%s\n' 'release requires explicit WHEEL_PROFILE and WHEEL_PROFILE_SHA256' >&2
    exit 2
fi
if [[ -z "${WHEEL_PROFILE:-}" ]]; then
    export WHEEL_PROFILE_HOST_DEFAULT=1
    export WHEEL_PROFILE="$rust_repo_dir/yinxicar-tree-support-main/deployment/hosts/sd9/profile.json"
    export WHEEL_PROFILE_SHA256="$(sha256sum -- "$WHEEL_PROFILE" | cut -d' ' -f1)"
else
    unset WHEEL_PROFILE_HOST_DEFAULT
fi
cd "$rust_project_dir"
exec "$CARGO_HOME/bin/cargo" "$@"
