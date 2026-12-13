#!/usr/bin/env bats
# =================================================================================================
# Usage in docker container
#   $ REPO_ROOT=$(pwd) && RUN_TESTS_IN_DIR='tests'
#   $ docker run -it --rm -v "$REPO_ROOT:/code" bats/bats:latest "$RUN_TESTS_IN_DIR"
#
#   Note: "/code" is the working directory in the bats official image
#
# bats-core ref:
#   - https://bats-core.readthedocs.io/en/stable/tutorial.html
#   - https://bats-core.readthedocs.io/en/stable/writing-tests.html
#
# Helper library:
#   - https://github.com/bats-core/bats-assert
#   - https://github.com/bats-core/bats-support
#   - https://github.com/bats-core/bats-file
#
# =================================================================================================

bats_path=/usr/lib/bats
error_prefix="[\033[1;31mN2ST ERROR\033[0m]"
if [[ -d ${bats_path} ]]; then
  # ....Bats-core recommended helper functions.....................................................
  load "${bats_path}/bats-support/load"
  load "${bats_path}/bats-assert/load"
  load "${bats_path}/bats-file/load"
  # ....N2ST library helper function...............................................................
  load "${SRC_CODE_PATH:?err}/${N2ST_BATS_TESTING_TOOLS_RELATIVE_PATH:?err}/bats_helper_functions"
  load "${SRC_CODE_PATH}/tests/tests_bats/bats_testing_tools/bats_helper_functions_local"
else
  echo -e "\n${error_prefix} $0 path to bats-core helper library unreachable at \"${bats_path}\"!"
  echo '(press any key to exit)'
  read -r -n 1
  exit 1
fi

# ====Tests file configuration=====================================================================

TESTED_FILE="down.bash"
TESTED_FILE_PATH="src/lib/core/execute"

# ....Setup........................................................................................
setup_file() {
  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR
  export SUPER_PROJECT_ROOT=$(temp_make)
}

setup() {
  export DNA_ROOT="${BATS_DOCKER_WORKDIR}"
  export DNA_GIT_REMOTE_URL="https://example.invalid"
  export IMAGE_ARCH_AND_OS="darwin/arm64"
  export MOCK_EXCUTE_COMPOSE_EXIT_CODE=0
  unset DN_DARWIN_HOSTNAME

  # Source the real down.bash (main block is skipped when sourced)
  source "${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}/${TESTED_FILE}"

  # ....Mock n2st and compose dependencies........................................................
  function n2st::print_msg() { :; }
  function n2st::set_which_architecture_and_os() { :; }
  function n2st::set_is_teamcity_run_environment_variable() { :; }
  function n2st::print_msg_error_and_exit() { echo "$1"; exit 1; }
  function dna::excute_compose() {
    echo "dna::excute_compose called with: $*"
    echo "COMPOSE_PROFILES=$(printenv COMPOSE_PROFILES || echo unset)"
    echo "DN_DARWIN_HOSTNAME=${DN_DARWIN_HOSTNAME:-unset}"
    echo "DN_DARWIN_HOSTNAME exported: $(printenv DN_DARWIN_HOSTNAME >/dev/null && echo true || echo false)"
    return "${MOCK_EXCUTE_COMPOSE_EXIT_CODE}"
  }
}

teardown() {
  :
}

# ====Tests========================================================================================

@test "dna::down_command uses the DNA core docker directory as compose path" {
  run dna::down_command
  assert_success
  assert_output --partial "--compose-path ${BATS_DOCKER_WORKDIR}/src/lib/core/docker"
}

@test "dna::down_command selects the darwin compose file on darwin/arm64" {
  export IMAGE_ARCH_AND_OS="darwin/arm64"
  run dna::down_command
  assert_success
  assert_output --partial "-f docker-compose.run.darwin.yaml"
}

@test "dna::down_command exports DN_DARWIN_HOSTNAME on darwin/arm64" {
  export IMAGE_ARCH_AND_OS="darwin/arm64"
  run dna::down_command
  assert_success
  assert_output --partial "DN_DARWIN_HOSTNAME=$(hostname -s)"
  assert_output --partial "DN_DARWIN_HOSTNAME exported: true"
}

@test "dna::down_command does not set DN_DARWIN_HOSTNAME on linux/x86" {
  export IMAGE_ARCH_AND_OS="linux/x86"
  run dna::down_command
  assert_success
  assert_output --partial "DN_DARWIN_HOSTNAME=unset"
}

@test "dna::down_command selects the linux-x86 compose file on linux/x86" {
  export IMAGE_ARCH_AND_OS="linux/x86"
  run dna::down_command
  assert_success
  assert_output --partial "-f docker-compose.run.linux-x86.yaml"
}

@test "dna::down_command enables the develop and deploy compose profiles for the down call only" {
  unset COMPOSE_PROFILES
  run dna::down_command
  assert_success
  assert_output --partial "COMPOSE_PROFILES=develop,deploy"

  dna::down_command >/dev/null
  assert_equal "${COMPOSE_PROFILES:-unset}" "unset"
}

@test "dna::down_command forwards docker compose down flags" {
  run dna::down_command --volumes --remove-orphans
  assert_success
  assert_output --partial "--docker-cmd down -- --volumes --remove-orphans"
}

@test "dna::down_command propagates dna::excute_compose exit code" {
  export MOCK_EXCUTE_COMPOSE_EXIT_CODE=3
  run dna::down_command
  assert_failure 3
}
