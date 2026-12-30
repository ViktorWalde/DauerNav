#!/usr/bin/env bash
#
# Roda os jobs da CI do DauerNav dentro da imagem Docker fixada (docker/Dockerfile, target `ci`).
# Mesmo ponto de entrada no host local e no GitHub Actions.
#
# Uso:
#   ./ci/run-local.sh quick         # static + build-test
#   ./ci/run-local.sh pr            # static + build-test + asan
#   ./ci/run-local.sh static        # job avulso
#   ./ci/run-local.sh asan          # nucleo sob ASan + UBSan
#
# Variaveis:
#   CI_IMAGE             sobrescreve o nome da imagem (padrao: dauernav-ci:<hash do Dockerfile>)
#   CI_SKIP_IMAGE_BUILD  1 = exige que a imagem ja exista sem reconstruir

set -euo pipefail

REPOSITORY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
readonly REPOSITORY_ROOT

readonly ALL_JOBS=(static build-test asan)
readonly QUICK_JOBS=(static build-test)
readonly PR_JOBS=(static build-test asan)

log() { printf '\n== %s ==\n' "$*"; }
fail() {
  printf 'FALHOU: %s\n' "$*" >&2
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
      fail "imagem '$IMAGE' nao existe e CI_SKIP_IMAGE_BUILD=1"
    return
  fi
  if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    log "construindo ${IMAGE} (target ci)"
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
    *) fail "job desconhecido: ${job} (jobs: ${ALL_JOBS[*]})" ;;
  esac
}

main() {
  [[ $# -gt 0 ]] || set -- pr

  local jobs=() job
  mapfile -t jobs < <(expand_jobs "$@")

  for job in "${jobs[@]}"; do
    [[ " ${ALL_JOBS[*]} " == *" ${job} "* ]] ||
      fail "job desconhecido: ${job} (jobs: ${ALL_JOBS[*]})"
  done

  command -v docker >/dev/null 2>&1 || fail "docker nao encontrado no PATH"
  docker info >/dev/null 2>&1 ||
    fail "docker nao respondeu; verifique se o daemon esta ativo e seu usuario esta no grupo docker"

  ensure_image

  local started=$SECONDS
  for job in "${jobs[@]}"; do
    log "job ${job} (${IMAGE})"
    run_job "$job" || fail "$job"
  done

  log "todos os jobs passaram: ${jobs[*]} ($((SECONDS - started))s)"
}

main "$@"
