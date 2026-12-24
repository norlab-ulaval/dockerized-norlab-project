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
#   - https://opensource.com/article/19/2/testing-bash-bats
#       ↳ https://github.com/dmlond/how_to_bats/blob/master/test/build.bats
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
  # ....Optional...................................................................................
  #load "${bats_path}/bats-detik/load" # <- Kubernetes support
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

TESTED_FILE="update_helper.bash"
TESTED_FILE_PATH="src/lib/core/utils"

# ....Setup........................................................................................
setup_file() {
  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR
  export MOCK_PROJECT_PATH="${BATS_DOCKER_WORKDIR}/utilities/tmp/dockerized-norlab-project-mock"

  local current_scheme_version
  current_scheme_version=$(grep "DNA_RELEASE_CONFIG_SCHEME_VERSION=" "${BATS_DOCKER_WORKDIR}/.env.dockerized-norlab-project" | cut -d'=' -f2)

  # Create temporary directory for tests
  export MOCK_DNA_DIR=$(temp_make)

  # Create mock functions directory in the temporary directory
  mkdir -p "${MOCK_DNA_DIR}/src/lib/core/utils/"

  # Create a mock import_dna_lib.bash that sets up the environment
  cat > "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" << 'EOF'
#!/bin/bash
# Mock import_dna_lib.bash

# ....Setup........................................................................................

# Set message formatting variables
export MSG_DIMMED_FORMAT=""
export MSG_END_FORMAT=""

# Set up environment variables
export DNA_SPLASH_NAME_FULL="Dockerized-NorLab (DN)"
export DNA_SPLASH_NAME_SMALL="Dockerized-NorLab"
export DNA_ROOT="REPLACE_WITH_MOCK_DNA_DIR"
export DNA_LIB_PATH="REPLACE_WITH_MOCK_DNA_DIR/src/lib"
export DNA_HUMAN_NAME="Dockerized-NorLab project application"
export DNA_VERSION="1.0.0"
export DNA_RELEASE_CONFIG_SCHEME_VERSION=REPLACE_WITH_SCHEME_VERSION
export N2ST_VERSION="2.0.0"
export NBS_VERSION="3.0.0"
export IMAGE_ARCH_AND_OS="linux/amd64"

# ....Mock dependencies loading test functions.....................................................
function dna::import_lib_and_dependencies() {
  return 0
}

# ....Mock ui.bash functions.......................................................................
function dna::command_help_menu() {
  echo "Mock dna::command_help_menu called with args: $*"
  return 0
}

function dna::unknown_option_msg() {
  echo "Mock dna::unknown_option_msg called with args: $*"
  return 1
}

# ....Load N2ST functions..........................................................................
source ${BATS_DOCKER_WORKDIR}/utilities/norlab-shell-script-tools/import_norlab_shell_script_tools_lib.bash || exit 1

# ....Mock N2ST functions..........................................................................
function n2st::print_msg_error_and_exit() {
  echo "Mock n2st::print_msg_error_and_exit called with args: $*" >&2
  exit 1
}

function n2st::print_msg() {
  echo "Mock n2st::print_msg: $*"
  return 0
}


# ....Mock git commands............................................................................
# Mock git allows tests to configure behavior via env vars:
#   DNA_TEST_DIRTY=1           -> make 'git diff --quiet' report a dirty working tree
#   DNA_TEST_CHECKOUT_FAIL=1   -> make 'git checkout <branch>' return non-zero
#   DNA_TEST_PULL_FAIL=1       -> make 'git pull ...' return non-zero
#   DNA_TEST_FETCH_FAIL=1      -> make 'git fetch ...' return non-zero
#   DNA_TEST_RESET_FAIL=1      -> make 'git reset --hard ...' return non-zero
#   DNA_TEST_SUBMODULE_FAIL=1  -> make 'git submodule ...' return non-zero
#   DNA_TEST_GIT_LOG=<path>    -> append each git subcommand to this file for assertions
function git() {
  if [[ -n "${DNA_TEST_GIT_LOG:-}" ]]; then
    echo "git $*" >> "${DNA_TEST_GIT_LOG}"
  fi
  case "$1" in
    "fetch")
      if [[ "${DNA_TEST_FETCH_FAIL:-0}" == "1" ]]; then
        echo "Mock git fetch failure" >&2
        return 1
      fi
      if [[ "$2" == "--tags" && "$3" == "origin" ]]; then
        echo "Mock git fetch --tags origin"
        return 0
      elif [[ "$2" == "--tags" && "$3" == "--prune" && "$4" == "origin" ]]; then
        echo "Mock git fetch --tags --prune origin ${5:-}"
        return 0
      elif [[ "$2" == "--all" && "$3" == "--tags" && "$4" == "origin" ]]; then
        echo "Mock git fetch --tags origin"
        return 0
      fi
      ;;
    "diff")
      # Support: 'git diff --quiet HEAD --' and 'git diff --cached --quiet'
      if [[ "${DNA_TEST_DIRTY:-0}" == "1" ]]; then
        return 1
      fi
      return 0
      ;;
    "status")
      echo "Mock git status $*"
      return 0
      ;;
    "reset")
      if [[ "${DNA_TEST_RESET_FAIL:-0}" == "1" ]]; then
        echo "Mock git reset failure" >&2
        return 1
      fi
      echo "Mock git reset $*"
      return 0
      ;;
    "clean")
      echo "Mock git clean $*"
      return 0
      ;;
    "submodule")
      if [[ "${DNA_TEST_SUBMODULE_FAIL:-0}" == "1" && "$2" == "update" ]]; then
        echo "error: insufficient permission for updating submodule" >&2
        return 1
      fi
      echo "Mock git submodule $*"
      return 0
      ;;
    "tag")
      if [[ "$2" == "-l" ]]; then
        if [[ "$3" == "--merged" && "$4" == "origin/main" ]]; then
          echo "v1.1.0"
          echo "v1.2.0"
          return 0
        elif [[ "$3" == "--merged" && "$4" == "origin/beta" ]]; then
          echo "v1.0.0-beta.1"
          echo "v1.1.0-beta.5"
          return 0
        else
          echo "v1.1.0"
          echo "v1.0.0"
          echo "v1.2.0"
          echo "v1.0.0-beta.1"
          echo "v1.1.0-beta.5"
          return 0
        fi
      fi
      ;;
    "checkout")
      if [[ "${DNA_TEST_CHECKOUT_FAIL:-0}" == "1" ]]; then
        echo "Mock git checkout failure: local changes would be overwritten" >&2
        return 1
      fi
      if [[ "$2" == "main" || "$2" == "beta" ]]; then
        echo "Mock git checkout $2"
        return 0
      fi
      ;;
    "pull")
      if [[ "${DNA_TEST_PULL_FAIL:-0}" == "1" ]]; then
        echo "Mock git pull failure: not possible to fast-forward, aborting" >&2
        return 1
      fi
      if [[ "$2" == "--recurse-submodules" ]]; then
        echo "Mock git pull $*"
        return 0
      elif [[ "$2" == "origin" ]]; then
        echo "Mock git pull origin"
        return 0
      fi
      ;;
    *)
      command git "$@"
      ;;
  esac
}
export -f git

# ....Export mock functions........................................................................
for func in $(compgen -A function | grep -e dna:: -e n2st::); do
  # shellcheck disable=SC2163
  export -f "${func}"
done

# ....Teardown.....................................................................................
# Print a message to indicate that the mock import_dna_lib.bash has been loaded
echo "[dna done] Mock import_dna_lib.bash and its librairies loaded"
EOF
  sed -i "s|REPLACE_WITH_MOCK_DNA_DIR|${MOCK_DNA_DIR}|g" "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash"
  sed -i "s/REPLACE_WITH_SCHEME_VERSION/${current_scheme_version}/" "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash"
}

setup() {
  # Create necessary directories in the temporary directory
  mkdir -p "${MOCK_DNA_DIR}/src/lib/commands"
  mkdir -p "${MOCK_DNA_DIR}/src/lib/core/utils"

  # Copy the update.bash file to the temporary directory
  cp "${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}/${TESTED_FILE}" "${MOCK_DNA_DIR}/src/lib/core/utils/"

  source "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" || exit 1
  source "${MOCK_DNA_DIR}/src/lib/core/utils/update_helper.bash" || exit 1

  # Change to the temporary directory
  cd "${MOCK_DNA_DIR}" || exit 1
  
  # Create mock .env file if needed
  echo "DNA_AUTO_UPDATE=false" > "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
}

# ....Teardown.....................................................................................
teardown() {
  bats_print_run_env_variable_on_error
  # Clean up environment variables
  rm -f "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
}

teardown_file() {
  # Clean up temporary directory
  temp_del "${MOCK_DNA_DIR}"
}

# ====Test cases===================================================================================

# Note: most fct are indirectly tested via 'test_update.bats' and 'test_dna.bats' for now
# (NICE TO HAVE) ToDo: implement missing unit-tests (ref task NMO-785)

function update_test_reset_install() {
  command git init -q "${DNA_ROOT}" >/dev/null 2>&1
  command git -C "${DNA_ROOT}" config --local --unset-all core.sharedRepository >/dev/null 2>&1 || true
  chmod 755 "${DNA_ROOT}"
}

@test "dna::update_is_shared_install › detects group-writable DNA_ROOT" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"

  run dna::update_is_shared_install

  assert_success
}

@test "dna::update_is_shared_install › rejects a private install without sharing config" {
  update_test_reset_install

  run dna::update_is_shared_install

  assert_equal 1 "${status}"
}

@test "dna::update_is_shared_install › detects repository sharing config" {
  update_test_reset_install
  command git -C "${DNA_ROOT}" config --local core.sharedRepository group

  run dna::update_is_shared_install

  assert_success
}

@test "dna::update_is_shared_install › treats non-sharing values case-insensitively" {
  update_test_reset_install

  for value in umask false no off 0 UMASK FALSE NO OFF; do
    command git -C "${DNA_ROOT}" config --local --unset-all core.sharedRepository >/dev/null 2>&1 || true
    printf '\n[core]\n\tsharedRepository = %s\n' "${value}" >> "${DNA_ROOT}/.git/config"
    run dna::update_is_shared_install
    assert_equal 1 "${status}"
  done
}

@test "dna::update_run_with_shared_permissions › leaves non-shared command unchanged" {
  update_test_reset_install
  unset GIT_CONFIG_COUNT GIT_CONFIG_KEY_0 GIT_CONFIG_VALUE_0
  local original_umask
  original_umask=$(umask)
  umask 0027

  run dna::update_run_with_shared_permissions bash -c 'printf "%s\n" "$(umask)" "${GIT_CONFIG_COUNT-unset}"'

  assert_success
  assert_output $'0027\nunset'
  umask "${original_umask}"
}

@test "dna::update_run_with_shared_permissions › enables sharing for group-writable install" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"
  unset GIT_CONFIG_COUNT GIT_CONFIG_KEY_0 GIT_CONFIG_VALUE_0
  local original_umask
  original_umask=$(umask)
  umask 0027

  run dna::update_run_with_shared_permissions bash -c 'printf "%s\n" "$(umask)" "${GIT_CONFIG_COUNT}" "${GIT_CONFIG_KEY_0}" "${GIT_CONFIG_VALUE_0}"'

  assert_success
  assert_output $'0007\n1\ncore.sharedRepository\ngroup'
  assert_equal "0027" "$(umask)"
  umask "${original_umask}"
}

@test "dna::update_run_with_shared_permissions › preserves repository sharing value" {
  update_test_reset_install
  command git -C "${DNA_ROOT}" config --local core.sharedRepository 0660

  run dna::update_run_with_shared_permissions bash -c 'printf "%s\n" "${GIT_CONFIG_VALUE_0}"'

  assert_success
  assert_output "0660"
}

@test "dna::update_run_with_shared_permissions › appends to existing Git config variables" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"
  export GIT_CONFIG_COUNT=1
  export GIT_CONFIG_KEY_0=user.name
  export GIT_CONFIG_VALUE_0=test-user

  run dna::update_run_with_shared_permissions bash -c 'printf "%s\n" "${GIT_CONFIG_COUNT}" "${GIT_CONFIG_KEY_0}" "${GIT_CONFIG_VALUE_0}" "${GIT_CONFIG_KEY_1}" "${GIT_CONFIG_VALUE_1}"'

  assert_success
  assert_output $'2\nuser.name\ntest-user\ncore.sharedRepository\ngroup'
  unset GIT_CONFIG_COUNT GIT_CONFIG_KEY_0 GIT_CONFIG_VALUE_0
}

@test "dna::update_run_with_shared_permissions › treats a non-numeric config count as zero" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"
  export GIT_CONFIG_COUNT=invalid

  run dna::update_run_with_shared_permissions bash -c 'printf "%s\n" "${GIT_CONFIG_COUNT}" "${GIT_CONFIG_KEY_0}" "${GIT_CONFIG_VALUE_0}"'

  assert_success
  assert_output $'1\ncore.sharedRepository\ngroup'
  unset GIT_CONFIG_COUNT
}

@test "dna::update_run_with_shared_permissions › returns command status in both install modes" {
  update_test_reset_install
  run dna::update_run_with_shared_permissions bash -c 'exit 37'
  assert_equal 37 "${status}"

  chmod 775 "${DNA_ROOT}"
  run dna::update_run_with_shared_permissions bash -c 'exit 37'
  assert_equal 37 "${status}"
}

@test "dna::update_print_permission_hint › uses DNA_ROOT group ID for shared repairs" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"
  local dna_root_group
  dna_root_group=$(ls -ldn "${DNA_ROOT}" | awk '{print $4}')

  run dna::update_print_permission_hint "error: insufficient permission for adding an object to repository database"

  assert_success
  assert_output --partial "sudo chgrp -R ${dna_root_group}"
  assert_output --partial "sudo chmod -R g+rwX"
  assert_output --partial "sudo git -C ${DNA_ROOT} config core.sharedRepository group"
  refute_output --partial "norlabserveradmin"
}

@test "dna::update_print_permission_hint › preserves configured sharing value in repair command" {
  update_test_reset_install
  command git -C "${DNA_ROOT}" config --local core.sharedRepository 0660

  run dna::update_print_permission_hint "error: insufficient permission for adding an object to repository database"

  assert_success
  assert_output --partial "config core.sharedRepository 0660"
}

@test "dna::update_print_permission_hint › gives private install ownership guidance only" {
  update_test_reset_install

  run dna::update_print_permission_hint "error: insufficient permission for adding an object to repository database"

  assert_success
  assert_output --partial "current user owns"
  assert_output --partial "documentation/command/update.md"
  refute_output --partial "chgrp"
  refute_output --partial "g+rwX"
  refute_output --partial "core.sharedRepository"
}

@test "dna::update_print_permission_hint › matches capitalized local Git permission errors" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"

  run dna::update_print_permission_hint "Unable to create '/opt/dna/.git/index.lock': Permission denied"

  assert_success
  assert_output --partial "DNA repository permissions may prevent shared Git access"
}

@test "dna::update_print_permission_hint › suppresses remote authentication errors" {
  update_test_reset_install

  run dna::update_print_permission_hint "git@github.com: Permission denied (publickey)."

  assert_success
  assert_output ""

  run dna::update_print_permission_hint "fatal: Could not read from remote repository."

  assert_success
  assert_output ""
}

@test "dna::update_print_permission_hint › ignores unrelated errors" {
  update_test_reset_install

  run dna::update_print_permission_hint "fatal: the remote end hung up unexpectedly"

  assert_success
  assert_output ""
}

@test "dna::update_perform_update › shows permission hint when submodule update fails" {
  update_test_reset_install
  chmod 775 "${DNA_ROOT}"
  export DNA_TEST_DIRTY=1
  export DNA_TEST_SUBMODULE_FAIL=1

  run dna::update_perform_update

  assert_failure
  assert_output --partial "Failed to re-sync DNA submodules after recovery"
  assert_output --partial "insufficient permission for updating submodule"
  assert_output --partial "sudo chgrp -R"

  unset DNA_TEST_DIRTY DNA_TEST_SUBMODULE_FAIL
}

@test "dna::update_is_remote_newer function › expect correct version comparison" {
  # Test case: Test simplified version comparison function directly

  # Signature: dna::update_is_remote_newer "local-v" "remote-v"

  echo "Test equal versions - should return failure (not newer)" # >&3
  run dna::update_is_remote_newer '1.0.0' '1.0.0'
  assert_failure  # Function returns 1 (failure) when versions are equal

  echo "Test remote version newer - should return success" # >&3
  run dna::update_is_remote_newer '1.0.0' '1.1.0'
  assert_success  # Function returns 0 (success) when remote is newer

  echo "Test beta remote version equal - should return failure (not newer)" # >&3
  run dna::update_is_remote_newer '1.0.0-beta.21' '1.0.0-beta.21'
  assert_failure  # Function returns 1 (failure) when local is newer

  echo "Test beta remote version newer - should return success" # >&3
  run dna::update_is_remote_newer '1.0.0-beta.21' '1.0.0-beta.29'
  assert_success  # Function returns 0 (success) when remote is newer

  echo "Test local beta and main remote version newer - should return success" # >&3
  run dna::update_is_remote_newer '1.0.0-beta.21' '1.0.1'
  assert_success  # Function returns 0 (success) when remote is newer
}

@test "dna::update_get_auto_update_setting function › expect correct setting retrieval" {
  # Test case: Test auto-update setting retrieval

  # Case auto update set to true
  echo "DNA_AUTO_UPDATE=true" > "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_setting
  assert_success
  assert_output "true"

  # Case auto update set to false
  echo "DNA_AUTO_UPDATE=false" > "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_setting
  assert_success
  assert_output "false"

  # Case dotenv file does not exist
  rm -f "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_setting
  assert_success
  assert_output "false"
}

@test "dna::update_get_auto_update_prerelease_setting function › expect correct setting retrieval" {
  # Test case: Test include pre-release setting retrieval

  # Case include pre-release set to true
  echo "DNA_INCLUDE_PRERELEASE=true" > "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_prerelease_setting
  assert_success
  assert_output "true"

  # Case include pre-release set to false
  echo "DNA_INCLUDE_PRERELEASE=false" > "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_prerelease_setting
  assert_success
  assert_output "false"

  # Case dotenv file does not exist
  rm -f "${MOCK_DNA_DIR}/.env.dockerized-norlab-project.local"
  run dna::update_get_auto_update_prerelease_setting
  assert_success
  assert_output "false"
}

@test "dna::should_run_daily_update › expect update or no-update status" {
  # Test case 1: File does not exist
  assert_file_not_exist "/tmp/.dna_last_update_check"

  run dna::should_run_daily_update

  # Should succeed
  assert_success

  # Test case 2: File does exist and date is older than today
  echo "0000-00-00" > "/tmp/.dna_last_update_check"
  run dna::should_run_daily_update

  # Should succeed
  assert_success


  # Test case 3: File does exist and date today
  date +%Y-%m-%d > "/tmp/.dna_last_update_check"
  run dna::should_run_daily_update

  # Should succeed
  assert_failure

  # Teardown
  #cat "/tmp/.dna_last_update_check" >&3
  rm -f "/tmp/.dna_last_update_check"
}

@test "dna::update_perform_update › happy path (clean tree, checkout+pull succeed)" {
  # Pre-condition: clean tree, no forced failures
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update "beta"
  assert_success
  assert_output --partial "DNA successfully updated to latest version from 'beta' branch"

  # Non-destructive path: fetch + checkout + pull must have been invoked,
  # and the self-healing recovery (reset --hard) must NOT have been triggered.
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git fetch --tags --prune origin beta"
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git checkout beta"
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git pull --recurse-submodules --ff-only origin beta"
  run grep -c "git reset --hard" "${DNA_TEST_GIT_LOG}"
  assert_output "0"

  unset DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › dirty working tree triggers self-healing recovery" {
  export DNA_TEST_DIRTY=1
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update "beta"
  assert_success
  assert_output --partial "uncommitted local changes"
  assert_output --partial "Attempting self-healing recovery"
  assert_output --partial "DNA successfully updated to latest version from 'beta' branch"

  # Recovery path must reset + clean + re-sync submodules
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git reset --hard origin/beta"
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git clean -fd"
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git submodule sync --recursive"
  assert_file_contains "${DNA_TEST_GIT_LOG}" "git submodule update --init --recursive"

  unset DNA_TEST_DIRTY DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › diverged branch (pull --ff-only fails) triggers self-healing recovery" {
  export DNA_TEST_PULL_FAIL=1
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update "beta"
  assert_success
  assert_output --partial "git pull --ff-only from 'beta' failed"
  assert_output --partial "Attempting self-healing recovery"
  # Underlying git diagnostic must be surfaced
  assert_output --partial "not possible to fast-forward"
  assert_output --partial "DNA successfully updated to latest version from 'beta' branch"

  assert_file_contains "${DNA_TEST_GIT_LOG}" "git reset --hard origin/beta"

  unset DNA_TEST_PULL_FAIL DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › checkout failure triggers self-healing recovery" {
  export DNA_TEST_CHECKOUT_FAIL=1
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update "beta"
  assert_success
  assert_output --partial "git checkout 'beta' failed"
  assert_output --partial "local changes would be overwritten"
  assert_output --partial "Attempting self-healing recovery"
  assert_output --partial "DNA successfully updated to latest version from 'beta' branch"

  assert_file_contains "${DNA_TEST_GIT_LOG}" "git reset --hard origin/beta"

  unset DNA_TEST_CHECKOUT_FAIL DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › fetch failure aborts without mutating the repo" {
  export DNA_TEST_FETCH_FAIL=1
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update "beta"
  assert_failure
  assert_output --partial "Failed to fetch from origin for branch: beta"
  assert_output --partial "Mock git fetch failure"

  # No mutation must have happened
  run grep -c "git checkout\|git reset --hard\|git pull" "${DNA_TEST_GIT_LOG}"
  assert_output "0"

  unset DNA_TEST_FETCH_FAIL DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › failed branch determination aborts before update fetch" {
  export DNA_TEST_FETCH_FAIL=1
  export DNA_TEST_GIT_LOG="${MOCK_DNA_DIR}/git_calls.log"
  : > "${DNA_TEST_GIT_LOG}"

  run dna::update_perform_update
  assert_failure
  assert_output --partial "Failed to fetch remote branches and tags from origin"
  assert_output --partial "Mock git fetch failure"
  refute_output --partial "Updating DNA repository to latest release from '' branch"

  assert_file_contains "${DNA_TEST_GIT_LOG}" "git fetch --tags origin"
  run grep -c "git fetch --tags --prune origin" "${DNA_TEST_GIT_LOG}"
  assert_output "0"

  unset DNA_TEST_FETCH_FAIL DNA_TEST_GIT_LOG
}

@test "dna::update_perform_update › reset failure during recovery is reported" {
  export DNA_TEST_DIRTY=1
  export DNA_TEST_RESET_FAIL=1

  run dna::update_perform_update "beta"
  assert_failure
  assert_output --partial "Failed to hard-reset DNA repository to 'origin/beta'"
  assert_output --partial "Mock git reset failure"

  unset DNA_TEST_DIRTY DNA_TEST_RESET_FAIL
}

@test "dna::update_timestamp › expect /tmp/.dna_last_update_check to be updated" {
  # Test case 1: File does not exist
  assert_file_not_exist "/tmp/.dna_last_update_check"

  run dna::update_timestamp

  # Should succeed
  assert_success

  assert_file_exist "/tmp/.dna_last_update_check"
  assert_file_contains "/tmp/.dna_last_update_check" "$(date +%Y-%m-%d)"

  # Test case 2: File does exist and is overriden
  echo "0000-00-00" > "/tmp/.dna_last_update_check"
  run dna::update_timestamp

  # Should succeed
  assert_success

  assert_file_exist "/tmp/.dna_last_update_check"
  assert_file_contains "/tmp/.dna_last_update_check" "$(date +%Y-%m-%d)"

  # Teardown
  #cat "/tmp/.dna_last_update_check" >&3
  rm -f "/tmp/.dna_last_update_check"
}
