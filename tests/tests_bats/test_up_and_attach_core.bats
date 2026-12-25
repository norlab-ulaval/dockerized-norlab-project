#!/usr/bin/env bats
# =================================================================================================
# Unit tests for dna::up_and_attach running-service detection.
# =================================================================================================

bats_path=/usr/lib/bats
if [[ -d ${bats_path} ]]; then
  load "${bats_path}/bats-support/load"
  load "${bats_path}/bats-assert/load"
  load "${bats_path}/bats-file/load"
else
  echo "Bats helper libraries are unavailable at ${bats_path}"
  exit 1
fi

# The sourced file checks these dependencies immediately.
function dna::import_lib_and_dependencies() { :; }
function n2st::print_msg() { printf '%s\n' "$*"; }
function n2st::print_msg_error() { printf '%s\n' "$*"; }
function n2st::print_msg_warning() { printf '%s\n' "$*"; }
function n2st::set_is_teamcity_run_environment_variable() { :; }
function n2st::set_which_architecture_and_os() { :; }
function dna::configure_gpu_capabilities() {
  export NVIDIA_VISIBLE_DEVICES=void
  export NVIDIA_DRIVER_CAPABILITIES=utility
  export DN_DOCKER_RUNTIME=runc
  export DN_HOST_GPU_ARCHITECTURE=arm64
}
function defaults() { :; }
function xhost() { :; }
function dna::excute_compose() {
  if [[ " $* " == *" --docker-cmd ps "* ]]; then
    printf '%s' "${MOCK_PS_OUTPUT}"
  else
    printf 'dna::excute_compose called with: %s\n' "$*"
  fi
}

export SUPER_PROJECT_ROOT="${BATS_TEST_DIRNAME}"
source "${BATS_TEST_DIRNAME}/../../src/lib/core/execute/up_and_attach.bash"

setup_file() {
  export BATS_DOCKER_WORKDIR="$(cd "${BATS_TEST_DIRNAME}/../.." && pwd)"
  export DNA_ROOT="${BATS_DOCKER_WORKDIR}"
  export SUPER_PROJECT_ROOT="$(temp_make)"
}

setup() {
  export DN_CONTAINER_NAME=test-project
  export IMAGE_ARCH_AND_OS=darwin/arm64
  export IS_TEAMCITY_RUN=false
  export DNA_DEBUG=false
  export DN_SSH_SERVER_PORT=2222
  export MOCK_PS_OUTPUT="${DN_CONTAINER_NAME} project-develop running"
  export MSG_DIMMED_FORMAT=''
  export MSG_END_FORMAT=''
}

@test "running project service alone is attached through the attach entrypoint" {
  run dna::up_and_attach --no-up --service develop -- echo hello

  assert_success
  assert_output --partial "project-develop /dockerized-norlab/project/project-develop/dn_entrypoint.attach.bash echo hello"
}

@test "running project service is detected when another service is also running" {
  export MOCK_PS_OUTPUT="${DN_CONTAINER_NAME} project-develop running
database database running"

  run dna::up_and_attach --no-up --service develop -- echo hello

  assert_success
  assert_output --partial "project-develop /dockerized-norlab/project/project-develop/dn_entrypoint.attach.bash echo hello"
}

@test "running project service is detected when another service is listed first" {
  export MOCK_PS_OUTPUT="database database running
${DN_CONTAINER_NAME} project-develop running"

  run dna::up_and_attach --no-up --service develop -- echo hello

  assert_success
  assert_output --partial "project-develop /dockerized-norlab/project/project-develop/dn_entrypoint.attach.bash echo hello"
}

@test "no-up fails when only another service is running" {
  export MOCK_PS_OUTPUT="database database running"

  run dna::up_and_attach --no-up --service develop -- true

  assert_failure 1
  assert_output --partial "service is not running"
}

@test "no-up fails when the project service has exited" {
  export MOCK_PS_OUTPUT="${DN_CONTAINER_NAME} project-develop exited"

  run dna::up_and_attach --no-up --service develop -- true

  assert_failure 1
  assert_output --partial "service is not running"
}

@test "no-up fails when docker compose ps returns no services" {
  export MOCK_PS_OUTPUT=''

  run dna::up_and_attach --no-up --service develop -- true

  assert_failure 1
  assert_output --partial "service is not running"
}

@test "up treats the project service as already running alongside another service" {
  export MOCK_PS_OUTPUT="${DN_CONTAINER_NAME} project-develop running
database database running"

  run dna::up_and_attach --service develop -- echo hello

  assert_success
  assert_output --partial "Service project-develop is already running"
  assert_output --partial "project-develop /dockerized-norlab/project/project-develop/dn_entrypoint.attach.bash echo hello"
  refute_output --partial "--docker-cmd up"
}

@test "up starts the service and uses the init entrypoint when nothing is running" {
  export MOCK_PS_OUTPUT=''

  run dna::up_and_attach --service develop -- echo hello

  assert_success
  assert_output --partial "--docker-cmd up -- --detach --wait project-develop"
  assert_output --partial "project-develop /dockerized-norlab/project/project-develop/dn_entrypoint.init.bash echo hello"
}

@test "no-up does not accept a container name that only partially matches" {
  export MOCK_PS_OUTPUT="test-project-extra project-develop running
prefix-test-project project-develop running"

  run dna::up_and_attach --no-up --service develop -- true

  assert_failure 1
  assert_output --partial "service is not running"
}

@test "running-state matching treats container names as fixed strings" {
  export DN_CONTAINER_NAME='test[project]'
  export MOCK_PS_OUTPUT="${DN_CONTAINER_NAME} project-develop running"

  run dna::up_and_attach --no-up --service develop -- echo hello

  assert_success
  assert_output --partial "/dockerized-norlab/project/project-develop/dn_entrypoint.attach.bash echo hello"
}