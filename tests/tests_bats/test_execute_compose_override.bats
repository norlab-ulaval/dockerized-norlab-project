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

TESTED_FILE="execute_compose.bash"
TESTED_FILE_PATH="src/lib/core/utils"

# ....Setup........................................................................................
setup_file() {
  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR
  export SUPER_PROJECT_ROOT=$(temp_make)
  export DNA_ROOT="${BATS_DOCKER_WORKDIR}"

  mkdir -p "${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/overrides"
  touch "${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/overrides/docker-compose.run.darwin.override.yaml"
}

setup() {
  # ....Mock n2st and docker dependencies.........................................................
  function n2st::print_msg() { :; }
  function n2st::print_msg_error() { echo "$1"; }
  function n2st::draw_horizontal_line_across_the_terminal_window() { :; }
  function docker() { echo "docker $*"; }

  # Source the real dependencies (main blocks are skipped when sourced)
  source "${BATS_DOCKER_WORKDIR}/src/lib/core/utils/load_super_project_config.bash" --no-execute
  source "${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}/${TESTED_FILE}"

  # Caller without any 'compose_file' variable, as in dna::down_command
  function caller_without_compose_file_variable() {
    dna::excute_compose --verbosity 0 \
      --compose-path "${DNA_ROOT}/src/lib/core/docker" \
      -f docker-compose.run.darwin.yaml \
      --docker-cmd down -- "$@"
  }
}

teardown() {
  :
}

# ====Tests========================================================================================

@test "dna::excute_compose applies the per-file override resolved from its own compose file variable" {
  unset compose_file
  run caller_without_compose_file_variable
  assert_success
  assert_output --partial "-f ${SUPER_PROJECT_ROOT}/.dockerized_norlab/configuration/overrides/docker-compose.run.darwin.override.yaml"
}
