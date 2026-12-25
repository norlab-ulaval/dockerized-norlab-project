#!/usr/bin/env bats
# =================================================================================================
# Unit-tests of the 'dna skills' command (src/lib/commands/skills.bash).
#
# Permanent test suite. Introduced by step 2 of the Add DNA Agent Skill `.junie` plan
# (`add-dna-agent-skill.md`).
# Use the real skill content (src/lib/skills/), the real file_tools.bash and the real rsync.
#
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

TESTED_FILE="skills.bash"
TESTED_FILE_PATH="src/lib/commands"

# ....Setup........................................................................................
setup_file() {
  apt-get update && \
      apt-get install --yes rsync

  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR

  # Create temporary directory for tests
  export MOCK_DNA_DIR=$(temp_make)

  # Create mock functions directory in the temporary directory
  mkdir -p "${MOCK_DNA_DIR}/src/lib/core/utils/"

  # Copy the real skill files
  cp -r "${BATS_DOCKER_WORKDIR}/src/lib/skills" "${MOCK_DNA_DIR}/src/lib/"

  # Copy the real file tools
  cp "${BATS_DOCKER_WORKDIR}/src/lib/core/utils/file_tools.bash" "${MOCK_DNA_DIR}/src/lib/core/utils/"

  # Create a mock import_dna_lib.bash that sets up the environment
  cat > "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" << 'EOF'
#!/bin/bash
# Mock import_dna_lib.bash

# ....Setup........................................................................................

# Set message formatting variables
export MSG_DIMMED_FORMAT=""
export MSG_END_FORMAT=""

# Set up environment variables
export DNA_ROOT="${MOCK_DNA_DIR}"
export DNA_LIB_PATH="${MOCK_DNA_DIR}/src/lib"

# ....Mock dependencies loading test functions.....................................................
function dna::import_lib_and_dependencies() {
  return 0
}

# ....Mock N2ST functions..........................................................................
function n2st::print_msg() {
  echo -e "Mock n2st::print_msg called with args: $*"
  return 0
}

function n2st::print_msg_done() {
  echo -e "Mock n2st::print_msg_done called with args: $*"
  return 0
}

function n2st::print_msg_error() {
  echo -e "Mock n2st::print_msg_error called with args: $*"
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

# ....Source real file tools.......................................................................
source "${DNA_LIB_PATH}/core/utils/file_tools.bash"

# ....Export mock functions........................................................................
for func in $(compgen -A function | grep -e dna:: -e n2st::); do
  # shellcheck disable=SC2163
  export -f "${func}"
done

# ....Teardown.....................................................................................
# Print a message to indicate that the mock import_dna_lib.bash has been loaded
echo "[dna done] Mock import_dna_lib.bash and its librairies loaded"
EOF
}

setup() {
  # Create necessary directories in the temporary directory
  mkdir -p "${MOCK_DNA_DIR}/src/lib/commands"

  # Copy the skills.bash file to the temporary directory
  cp "${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}/${TESTED_FILE}" "${MOCK_DNA_DIR}/src/lib/commands/"

  source "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" || exit 1

  export SKILLS_CMD_FILE="${MOCK_DNA_DIR}/src/lib/commands/${TESTED_FILE}"

  # A temporary git repository as cwd (the super project)
  export TEST_REPO=$(temp_make)
  git init --quiet "${TEST_REPO}"

  # A temporary home directory, only passed on the 'run' line of the tests that need it
  export TEST_HOME=$(temp_make)

  # A temporary directory outside any git repository
  export TEST_NO_REPO=$(temp_make)

  cd "${TEST_REPO}" || exit 1
}

# ....Teardown.....................................................................................
teardown() {
  bats_print_run_env_variable_on_error
  cd "${BATS_DOCKER_WORKDIR}" || exit 1
  temp_del "${TEST_REPO}"
  temp_del "${TEST_HOME}"
  temp_del "${TEST_NO_REPO}"
}

teardown_file() {
  # Clean up temporary directory
  temp_del "${MOCK_DNA_DIR}"
}

# ....Helper functions.............................................................................

# Assert that the skill is fully installed in the directory given as argument
function helper::assert_skill_installed() {
  local skill_path="$1"
  assert_dir_exist "${skill_path}"
  assert_file_exist "${skill_path}/SKILL.md"
  assert_dir_exist "${skill_path}/references"
  assert_file_exist "${skill_path}/references/commands.md"
  run diff --recursive "${MOCK_DNA_DIR}/src/lib/skills/dna" "${skill_path}"
  assert_success
}

# Assert that nothing was written in cwd (git internal directory excepted)
function helper::assert_cwd_untouched() {
  run bash -c "ls -A | grep -v -x -e '.git' -e '.dockerignore'"
  assert_output ""
}

# ====Test cases==================================================================================

# ....Preset destinations at repo level............................................................
@test "dna::skills_command with no arguments › expect skill installed in ./.agents/skills/dna" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_success
  assert_output --partial "Mock n2st::print_msg_done called with args: DNA agent skill installed in ${TEST_REPO}/.agents/skills/dna"
  helper::assert_skill_installed "${TEST_REPO}/.agents/skills/dna"
}

@test "dna::skills_command --destination=claude › expect skill installed in ./.claude/skills/dna" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=claude"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/.claude/skills/dna"
  assert_not_exist "${TEST_REPO}/.agents"
}

@test "dna::skills_command --destination=junie › expect skill installed in ./.junie/skills/dna" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=junie"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/.junie/skills/dna"
  assert_not_exist "${TEST_REPO}/.agents"
}

@test "dna::skills_command --install-level=repo --destination=agents › expect same as default" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=repo --destination=agents"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/.agents/skills/dna"
}

@test "dna::skills_command at repo level in a git worktree (.git is a file) › expect success" {
  rm -rf "${TEST_REPO}/.git"
  echo "gitdir: /some/where/.git/worktrees/mock" > "${TEST_REPO}/.git"

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/.agents/skills/dna"
}

@test "dna::skills_command at repo level › expect commit hint and no file staged in git" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_success
  assert_output --partial "Mock n2st::print_msg called with args: Commit .agents/skills/dna/"

  # Nothing is staged
  run git -C "${TEST_REPO}" diff --cached --name-only
  assert_success
  assert_output ""

  # The installed skill is untracked
  run git -C "${TEST_REPO}" status --porcelain
  assert_output --partial "?? .agents/"
}

@test "dna::skills_command at repo level › expect installed files and directories mode 644 and 755" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
  assert_success

  run stat -c '%a' "${TEST_REPO}/.agents/skills/dna/SKILL.md"
  assert_output "644"
  run stat -c '%a' "${TEST_REPO}/.agents/skills/dna/references"
  assert_output "755"
}

# ....Preset destinations at global level..........................................................
@test "dna::skills_command --install-level=global › expect skill installed in ~/.agents/skills/dna" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=global"

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_HOME}/.agents/skills/dna"
  helper::assert_skill_installed "${TEST_HOME}/.agents/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --install-level=global --destination=claude › expect skill installed in ~/.claude/skills/dna" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=global --destination=claude"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/.claude/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --install-level=global --destination=junie › expect skill installed in ~/.junie/skills/dna" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=global --destination=junie"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/.junie/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command with space-separated options › expect same as the '=' form" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level global --destination claude"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/.claude/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --install-level=global outside a git repository › expect success and no hints" {
  cd "${TEST_NO_REPO}" || exit 1
  touch .dockerignore

  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=global"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/.agents/skills/dna"
  refute_output --partial "Commit"
  refute_output --partial ".dockerignore"
}

# ....Path destination.............................................................................
@test "dna::skills_command --destination=<absolute path> › expect skill installed in <path>/dna" {
  cd "${TEST_NO_REPO}" || exit 1

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=${TEST_HOME}/custom/skills"

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_HOME}/custom/skills/dna"
  helper::assert_skill_installed "${TEST_HOME}/custom/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --destination <absolute path> (space-separated) › expect skill installed in <path>/dna" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination ${TEST_HOME}/custom/skills/"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/custom/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --destination=./custom/skills › expect path resolved against cwd" {
  cd "${TEST_NO_REPO}" || exit 1

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=./custom/skills"

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_NO_REPO}/custom/skills/dna"
  helper::assert_skill_installed "${TEST_NO_REPO}/custom/skills/dna"
}

@test "dna::skills_command --destination=custom/skills › expect path resolved against cwd" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=custom/skills"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/custom/skills/dna"
}

@test "dna::skills_command --destination=. › expect skill installed in ./dna" {
  cd "${TEST_NO_REPO}" || exit 1

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=."

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_NO_REPO}/dna"
  helper::assert_skill_installed "${TEST_NO_REPO}/dna"
}

@test "dna::skills_command --destination=./agents › expect read as a path, not as the preset" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=./agents"

  assert_success
  helper::assert_skill_installed "${TEST_REPO}/agents/dna"
  assert_not_exist "${TEST_REPO}/.agents"
}

@test "dna::skills_command --destination=~/custom/skills › expect tilde expanded by the command" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command '--destination=~/custom/skills'"

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_HOME}/custom/skills/dna"
  helper::assert_skill_installed "${TEST_HOME}/custom/skills/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --destination='~' › expect skill installed in ~/dna" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination '~'"

  assert_success
  helper::assert_skill_installed "${TEST_HOME}/dna"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --destination=<path> with a .dockerignore in cwd › expect no commit hint and no .dockerignore hint" {
  touch .dockerignore

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=${TEST_HOME}/custom/skills"

  assert_success
  assert_output --partial "DNA agent skill installed in ${TEST_HOME}/custom/skills/dna"
  refute_output --partial "Commit"
  refute_output --partial ".dockerignore"
}

@test "dna::skills_command --destination=<path> with --install-level › expect error and nothing written" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=repo --destination=${TEST_HOME}/custom/skills"
  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args:"
  assert_output --partial "can't be combined"
  assert_not_exist "${TEST_HOME}/custom"

  # Other order, other level
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=${TEST_HOME}/custom/skills --install-level=global"
  assert_failure
  assert_output --partial "can't be combined"
  assert_not_exist "${TEST_HOME}/custom"

  # Space-separated form
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination ./custom/skills --install-level global"
  assert_failure
  assert_output --partial "can't be combined"
  helper::assert_cwd_untouched
}

@test "dna::skills_command --destination=<path> whose dna directory is a symlink › expect error and link target untouched" {
  mkdir -p "${TEST_HOME}/link_target" "${TEST_HOME}/custom/skills"
  echo "keep me" > "${TEST_HOME}/link_target/precious.txt"
  ln -s "${TEST_HOME}/link_target" "${TEST_HOME}/custom/skills/dna"

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=${TEST_HOME}/custom/skills"

  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args:"
  assert_output --partial "is a symlink"
  assert_symlink_to "${TEST_HOME}/link_target" "${TEST_HOME}/custom/skills/dna"
  assert_file_exist "${TEST_HOME}/link_target/precious.txt"
  assert_file_not_exist "${TEST_HOME}/link_target/SKILL.md"
}

# ....Update in place..............................................................................
@test "dna::skills_command executed twice › expect stale file removed, sibling skill untouched and no .old backup" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
  assert_success

  # A stale file in the installed skill, a local edit and a sibling skill
  echo "stale" > "${TEST_REPO}/.agents/skills/dna/references/stale.md"
  echo "local edit" >> "${TEST_REPO}/.agents/skills/dna/SKILL.md"
  mkdir -p "${TEST_REPO}/.agents/skills/sibling"
  echo "sibling" > "${TEST_REPO}/.agents/skills/sibling/SKILL.md"

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
  assert_success

  assert_file_not_exist "${TEST_REPO}/.agents/skills/dna/references/stale.md"
  helper::assert_skill_installed "${TEST_REPO}/.agents/skills/dna"
  assert_file_exist "${TEST_REPO}/.agents/skills/sibling/SKILL.md"
  run cat "${TEST_REPO}/.agents/skills/sibling/SKILL.md"
  assert_output "sibling"

  run find "${TEST_REPO}/.agents" -name "*.old"
  assert_output ""
}

# ....Symlink guard................................................................................
@test "dna::skills_command with target dna skill directory being a symlink › expect error and link target untouched" {
  mkdir -p "${TEST_HOME}/link_target" "${TEST_REPO}/.agents/skills"
  echo "keep me" > "${TEST_HOME}/link_target/precious.txt"
  ln -s "${TEST_HOME}/link_target" "${TEST_REPO}/.agents/skills/dna"

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args:"
  assert_output --partial "is a symlink"
  assert_symlink_to "${TEST_HOME}/link_target" "${TEST_REPO}/.agents/skills/dna"
  assert_file_exist "${TEST_HOME}/link_target/precious.txt"
  assert_file_not_exist "${TEST_HOME}/link_target/SKILL.md"
}

# ....Dockerignore hint............................................................................
@test "dna::skills_command at repo level with a .dockerignore lacking the entry › expect hint" {
  echo "/.junie/" > .dockerignore

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_success
  assert_output --partial "Consider adding /.agents/ to your .dockerignore file"
}

@test "dna::skills_command at repo level with a .dockerignore listing the entry › expect no hint" {
  echo "/.junie/" > .dockerignore

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=junie"
  assert_success
  refute_output --partial "Consider adding"

  # Other accepted forms of the entry
  local each_entry
  for each_entry in ".agents" ".agents/" "/.agents" "**/.agents/" ".agents/**"; do
    echo "${each_entry}" > .dockerignore
    run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
    assert_success
    refute_output --partial "Consider adding"
  done
}

@test "dna::skills_command at repo level without .dockerignore › expect no hint" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"

  assert_success
  refute_output --partial "Consider adding"
  assert_file_not_exist "${TEST_REPO}/.dockerignore"
}

# ....Help.........................................................................................
@test "dna::skills_command with --help › expect help menu" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --help"

  assert_success
  assert_output --partial "Mock dna::command_help_menu called with args:"
  assert_output --partial "--install-level"
  assert_output --partial "--destination"
  helper::assert_cwd_untouched
}

@test "dna::skills_command with -h › expect help menu" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command -h"

  assert_success
  assert_output --partial "Mock dna::command_help_menu called with args:"
  helper::assert_cwd_untouched
}

# ....Invalid usage................................................................................
@test "dna::skills_command with unknown option › expect error" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --unknown-option"

  assert_failure
  assert_output --partial "Mock dna::unknown_option_msg called with args: skills --unknown-option"
  helper::assert_cwd_untouched
}

@test "dna::skills_command with invalid --install-level value › expect error and nothing written" {
  run env HOME="${TEST_HOME}" bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level=user"

  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args: Invalid --install-level value 'user'"
  helper::assert_cwd_untouched
  run ls -A "${TEST_HOME}"
  assert_output ""
}

@test "dna::skills_command with a bare word --destination value that is not a preset › expect error and nothing written" {
  local each_value
  for each_value in "claud" "skills" "agent"; do
    run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=${each_value}"
    assert_failure
    assert_output --partial "Mock n2st::print_msg_error called with args: Invalid --destination value '${each_value}'"
    assert_output --partial "--destination=./${each_value}"
    helper::assert_cwd_untouched
  done
}

@test "dna::skills_command with an empty --destination value › expect error and nothing written" {
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination="
  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args: Invalid --destination value ''"
  helper::assert_cwd_untouched

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination ''"
  assert_failure
  assert_output --partial "Invalid --destination value ''"
  helper::assert_cwd_untouched
}

@test "dna::skills_command with --install-level as last argument with no value › expect error, termination and nothing written" {
  run timeout 10s bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level"

  assert_failure 1
  assert_output --partial "Mock n2st::print_msg_error called with args: The --install-level option requires a value"
  helper::assert_cwd_untouched
}

@test "dna::skills_command with --destination as last argument with no value › expect error, termination and nothing written" {
  run timeout 10s bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --install-level global --destination"

  assert_failure 1
  assert_output --partial "Mock n2st::print_msg_error called with args: The --destination option requires a value"
  helper::assert_cwd_untouched
}

@test "dna::skills_command at repo level outside a git repository root › expect error and nothing written" {
  cd "${TEST_NO_REPO}" || exit 1

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args: Cwd is not at repository root"
  helper::assert_cwd_untouched

  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command --destination=claude"
  assert_failure
  helper::assert_cwd_untouched

  # A sub-directory of a git repository is not the repository root
  mkdir "${TEST_REPO}/sub_dir" && cd "${TEST_REPO}/sub_dir" || exit 1
  run bash -c "source ${SKILLS_CMD_FILE} && dna::skills_command"
  assert_failure
  helper::assert_cwd_untouched
}

@test "dna::skills_command with the skill source directory missing › expect error and nothing written" {
  run bash -c "source ${SKILLS_CMD_FILE} && DNA_LIB_PATH=${TEST_NO_REPO} dna::skills_command"

  assert_failure
  assert_output --partial "Mock n2st::print_msg_error called with args: The DNA skill source directory is unreachable"
  helper::assert_cwd_untouched
}
