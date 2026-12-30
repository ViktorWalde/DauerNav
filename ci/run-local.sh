#!/usr/bin/env bash
#
# Runs DauerNav CI jobs inside the pinned Docker image (docker/Dockerfile, target `ci`).
# Serves as the single entry point for both local execution and GitHub Actions.
#
# Usage:
#   ./ci/run-local.sh quick         # static + build-test
#   ./ci/run-local.sh pr            # static + build-test + asan
#   ./ci/run-local.sh static        # single job
#   ./ci/run-local.sh asan          # core under ASan + UBSan
#
# Environment variables:
#   CI_IMAGE             overrides the image tag (default: dauernav-ci:<Dockerfile hash>)
#   CI_SKIP_IMAGE_BUILD  1 = require image to exist locally without rebuilding

set -euo pipefail

REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly REPOSITORY_ROOT

readonly ALL_JOBS=(static build-test asan)
readonly QUICK_JOBS=(static build-test)
readonly PR_JOBS=(static build-test asan)

log() { printf '\n== %s ==\n' "$*"; }
fail() {
  printf 'FAILED: %s\n' "$*" >&2
  exit 1
}

image_name() {
  if [[ -n "${CI_IMAGE:-}" ]]; then
    printf '%s' "$CI_IMAGE"
    return
  fi
  local digest
  digest=$(sha256sum "${REPOSITORY_ROOT}/docker/Dockerfile" | cut -c1-12)
  printf 'dauernav-ci:%s' "$digest"
}

IMAGE="$(image_name)"
readonly IMAGE

expand_jobs() {
  local arg
  for arg in "$@"; do
    case "$arg" in
      quick) printf '%s\n' "${QUICK_JOBS[@]}" ;;
      pr) printf '%s\n' "${PR_JOBS[@]}" ;;
      *) printf '%s\n' "$arg" ;;
    esac
  done
}

ensure_image() {
  if [[ "${CI_SKIP_IMAGE_BUILD:-0}" == "1" ]]; then
    docker image inspect "$IMAGE" >/dev/null 2>&1 ||
      fail "image '$IMAGE' does not exist and CI_SKIP_IMAGE_BUILD=1"
    return
  fi
  if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    log "building ${IMAGE} (target ci)"
    docker build --target ci --tag "$IMAGE" "${REPOSITORY_ROOT}/docker"
  fi
}

run_in_image() {
  local job="$1" script_path="$2"
  local out_dir="${REPOSITORY_ROOT}/build/ci-out/${job}"
  rm -rf "$out_dir"
  mkdir -p "$out_dir"

  docker run --rm --init \
    --name "dauernav-ci-${job}-$$" \
    --label dauernav-ci=1 \
    --oom-score-adj 500 \
    --user "$(id -u):$(id -g)" \
    --env HOME=/tmp \
    --env TZ=UTC \
    --env LC_ALL=C.UTF-8 \
    --env CI_OUT=/out \
    --volume "${REPOSITORY_ROOT}:/repo:ro" \
    --volume "${out_dir}:/out" \
    "$IMAGE" \
    bash -c "
      set -euo pipefail
      mkdir -p /tmp/work
      cd /tmp/work
      tar -C /repo \
        --exclude=./build \
        --exclude=./install \
        --exclude=./log \
        --exclude=./.git \
        -cf - . | tar -xf -
      bash ${script_path}
    "
}

run_job() {
  local job="$1"
  case "$job" in
    static) run_in_image static "ci/jobs/static.sh" ;;
    build-test) run_in_image build-test "ci/jobs/build-test.sh" ;;
    asan) run_in_image asan "ci/jobs/asan.sh" ;;
    *) fail "unknown job: ${job} (available: ${ALL_JOBS[*]})" ;;
  esac
}

main() {
  [[ $# -gt 0 ]] || set -- pr

  local jobs=() job
  mapfile -t jobs < <(expand_jobs "$@")

  for job in "${jobs[@]}"; do
    [[ " ${ALL_JOBS[*]} " == *" ${job} "* ]] ||
      fail "unknown job: ${job} (available: ${ALL_JOBS[*]})"
  done

  command -v docker >/dev/null 2>&1 || fail "docker not found in PATH"
  docker info >/dev/null 2>&1 ||
    fail "docker daemon did not respond; verify the daemon is running and your user has permission"

  ensure_image

  local started=$SECONDS
  for job in "${jobs[@]}"; do
    log "job ${job} (${IMAGE})"
    run_job "$job" || fail "$job"
  done

  log "all jobs passed: ${jobs[*]} ($((SECONDS - started))s)"
}

main "$@"
