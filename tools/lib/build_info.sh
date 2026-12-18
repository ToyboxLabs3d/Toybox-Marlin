#!/bin/bash
# Build-info helpers shared by tools/*.sh and .github/workflows/release.yml:
#   read_build_numbers     what build_numbers.h compiles in for an env (via the C preprocessor)
#   kv_get                 pull one value out of "key: value" output
#   last_build_tag / check_build_tag   build number vs. release tags in HEAD's history
#   write_build_info_file  the .info.txt that ships next to each release binary
# Sourced by common.sh; can also be run directly as a CLI (see build_info_main at the bottom).
#
# The sourcing common.sh must define:
#   BUILD_NUMBERS_H          path to the header with the per-env BUILD_NUMBER / VERSION_STRING blocks
#   build_env_define ENV     echoes the macro that selects ENV's block ("" for the #else block), or fails
#   build_model_for_env ENV  (optional) echoes a release/model name override for ENV
#
# Release tags are "<slug>-build-<N>" where slug is the model name with non [A-Za-z0-9._-] runs
# replaced by "-" (e.g. "Alpha 4" -> "Alpha-4-build-823").

# read_build_numbers <env> [header]
#   Runs the C preprocessor over the header with the env's macro defined, so the values are
#   exactly what the firmware compiles in. Prints "key: value" lines:
#   env, build_number, version, model, slug, tag.
read_build_numbers() {
    local env="$1" header="${2:-$BUILD_NUMBERS_H}" define abs out number version model slug
    define=$(build_env_define "$env") || return 1
    if [ ! -f "$header" ]; then
        err "read_build_numbers: no such file: $header"
        return 1
    fi
    abs="$(cd "$(dirname "$header")" && pwd)/$(basename "$header")"
    out=$(printf '#include "%s"\nTB_INFO_BN BUILD_NUMBER\nTB_INFO_VS VERSION_STRING\nTB_INFO_MN MODEL_UI_NAME\n' "$abs" \
          | "${CC:-cc}" -E -P ${define:+-D"$define"} -x c -) || {
        err "read_build_numbers: preprocessing $header for $env failed"
        return 1
    }
    number=$(printf '%s\n' "$out" | sed -n 's/^TB_INFO_BN *//p' | tr -d '() ')
    version=$(printf '%s\n' "$out" | sed -n 's/^TB_INFO_VS *//p' | sed 's/^ *"//; s/" *$//')
    model=$(printf '%s\n' "$out" | sed -n 's/^TB_INFO_MN *//p' | sed 's/^ *"//; s/" *$//')
    if ! [[ "$number" =~ ^-?[0-9]+$ ]]; then
        err "read_build_numbers: BUILD_NUMBER for $env in $header is not numeric: '${number}'"
        return 1
    fi
    if [ -z "$version" ] || [ "$version" = VERSION_STRING ]; then
        err "read_build_numbers: VERSION_STRING for $env in $header is missing"
        return 1
    fi
    [ "$model" = MODEL_UI_NAME ] && model="$env"  # header has no model name
    if declare -F build_model_for_env >/dev/null; then
        local override
        override=$(build_model_for_env "$env") && [ -n "$override" ] && model="$override"
    fi
    slug=$(printf '%s' "$model" | sed -E 's/[^A-Za-z0-9._-]+/-/g; s/^-+|-+$//g')
    printf 'env: %s\nbuild_number: %s\nversion: %s\nmodel: %s\nslug: %s\ntag: %s-build-%s\n' \
        "$env" "$number" "$version" "$model" "$slug" "$slug" "$number"
}

# kv_get <key>
#   Reads "key: value" lines (read_build_numbers output) on stdin and prints the value for key.
kv_get() {
    sed -n "s/^$1: //p"
}

# last_build_tag <slug>
#   Highest-numbered "<slug>-build-N" tag among HEAD's ancestors, i.e. the last release of this
#   model in the current history. Prints nothing if there is none.
last_build_tag() {
    git tag --merged HEAD --list "$1-build-*" 2>/dev/null \
        | awk -F'-build-' '$NF ~ /^[0-9]+$/ {print $NF, $0}' | sort -n | tail -n 1 | awk '{print $2}'
}

# check_build_tag <env> [--header FILE] [--publish] [--force]
#   Checks the header's BUILD_NUMBER for <env> against the model's release tags:
#     - BUILD_NUMBER below the last tag in HEAD's history        -> error
#     - --publish: the tag for BUILD_NUMBER must not exist yet    -> error (unless --force)
#     - tag for BUILD_NUMBER exists but outside HEAD's history    -> warning (number reused?)
#   Prints the tag for BUILD_NUMBER on success; diagnostics go to stderr.
check_build_tag() {
    local env="$1"; shift
    local header="" publish=0 force=0
    while [ $# -gt 0 ]; do
        case "$1" in
            --header) header="$2"; shift ;;
            --publish) publish=1 ;;
            --force) force=1 ;;
            *) err "check_build_tag: unknown option $1"; return 1 ;;
        esac
        shift
    done
    local info number slug tag last last_n
    info=$(read_build_numbers "$env" ${header:+"$header"}) || return 1
    number=$(kv_get build_number <<<"$info")
    slug=$(kv_get slug <<<"$info")
    tag=$(kv_get tag <<<"$info")
    last=$(last_build_tag "$slug")
    if [ -n "$last" ]; then
        last_n=${last##*-build-}
        if [ "$number" -lt "$last_n" ]; then
            err "$env: BUILD_NUMBER $number is behind the last release tag in this history ($last)"
            return 1
        fi
    fi
    if git rev-parse -q --verify "refs/tags/$tag" >/dev/null 2>&1; then
        if [ "$publish" -eq 1 ] && [ "$force" -eq 0 ]; then
            err "$env: tag $tag already exists; bump BUILD_NUMBER before releasing"
            return 1
        fi
        if git merge-base --is-ancestor "$tag" HEAD 2>/dev/null; then
            info "$env: build $number matches tag $tag" 1>&2
        else
            warn "$env: tag $tag exists but is not in HEAD's history (build number reused on another branch?)"
        fi
    elif [ "$publish" -eq 1 ]; then
        info "$env: build $number will be released as $tag (last in history: ${last:-none})" 1>&2
    else
        info "$env: build $number is not released yet (last in history: ${last:-none})" 1>&2
    fi
    echo "$tag"
}

# sha256_of <file>
sha256_of() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$1" | awk '{print $1}'
    else
        shasum -a 256 "$1" | awk '{print $1}'
    fi
}

# write_build_info_file <bin> <build_number> <version> ["key: value" ...]
#   Writes "key: value" metadata for a release binary (filename, build_number, version, sha256,
#   then any extra lines given) to "<bin without .bin>.info.txt". Prints the path written.
write_build_info_file() {
    local bin="$1" number="$2" version="$3" out="${1%.bin}.info.txt"
    shift 3
    if [ ! -f "$bin" ]; then
        err "write_build_info_file: no such file: $bin"
        return 1
    fi
    {
        printf 'filename: %s\nbuild_number: %s\nversion: %s\nsha256: %s\n' \
            "$(basename "$bin")" "$number" "$version" "$(sha256_of "$bin")"
        for extra in "$@"; do printf '%s\n' "$extra"; done
    } > "$out"
    echo "$out"
}


# ---- CLI ----
# Running this file directly prints the build_numbers.h values for an env as "key: value"
# lines, optionally checking them against the model's release tags:
#   tools/lib/build_info.sh <env>                       # env, build_number, version, model, slug, tag
#   tools/lib/build_info.sh <env> --check               # + verify against tags (CI build / local sanity)
#   tools/lib/build_info.sh <env> --check --publish     # verify as a release about to be tagged
#   tools/lib/build_info.sh <env> --check --publish --force
#   tools/lib/build_info.sh <env> --header /tmp/old_build_numbers.h
build_info_main() {
    set -euo pipefail
    cd "$(dirname "${BASH_SOURCE[0]}")/../.."
    # Only needs the C preprocessor and git; never PlatformIO.
    export DID_PRELUDE=1
    export PIO_ACTIVATE_PATH="${PIO_ACTIVATE_PATH:-/dev/null}"
    source ./tools/lib/common.sh

    if [ -z "${1:-}" ] || [[ "$1" == --* ]]; then
        err "usage: $0 <env> [--header FILE] [--check] [--publish] [--force]"
        return 1
    fi
    local env_name="$1" header="" check=0
    local check_args=()
    shift
    while [ $# -gt 0 ]; do
        case "$1" in
            --header) header="$2"; check_args+=(--header "$2"); shift ;;
            --check) check=1 ;;
            --publish|--force) check_args+=("$1") ;;
            *)
                err "unknown option: $1"
                return 1 ;;
        esac
        shift
    done

    read_build_numbers "$env_name" ${header:+"$header"}
    if [ "$check" -eq 1 ]; then
        check_build_tag "$env_name" ${check_args[@]+"${check_args[@]}"} >/dev/null
    fi
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    build_info_main "$@"
fi
