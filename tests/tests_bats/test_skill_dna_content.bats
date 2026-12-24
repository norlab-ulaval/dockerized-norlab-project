#!/usr/bin/env bats
# =================================================================================================
# Structural checks of the 'dna' agent skill content shipped in src/lib/skills/dna/.
#
# Permanent test suite. Introduced by step 1 of the Add DNA Agent Skill `.junie` plan
# (`add-dna-agent-skill.md`).
# Guard the skill frontmatter, size, reference links and its coverage of the dna commands.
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

TESTED_FILE="SKILL.md"
TESTED_FILE_PATH="src/lib/skills/dna"

# ....Setup........................................................................................
setup_file() {
  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR
  export SKILL_DIR="${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}"
  export SKILL_FILE="${SKILL_DIR}/${TESTED_FILE}"
  export DNA_ENTRYPOINT_FILE="${BATS_DOCKER_WORKDIR}/src/bin/dna"
  export DNA_COMMAND_DOC_DIR="${BATS_DOCKER_WORKDIR}/documentation/command"
}

setup() {
  cd "${BATS_DOCKER_WORKDIR}" || exit 1
}

# ....Teardown.....................................................................................
teardown() {
  bats_print_run_env_variable_on_error
}

# ....Helper functions.............................................................................

# Print the frontmatter lines of SKILL.md, without the '---' delimiters
function helper::skill_frontmatter() {
  awk 'NR==1 && $0!="---" {exit 1} NR>1 && $0=="---" {exit 0} NR>1 {print}' "${SKILL_FILE}"
}

# Print the value of a frontmatter field
function helper::skill_frontmatter_value() {
  local field="$1"
  helper::skill_frontmatter | grep "^${field}:" | sed "s/^${field}:[[:space:]]*//"
}

# Print the commands listed in the 'Commands:' section of the dna entrypoint help text
function helper::dna_help_commands() {
  awk '/^# Commands:/ {in_section=1; next} in_section && /^#[[:space:]]*$/ {exit} in_section {print $2}' "${DNA_ENTRYPOINT_FILE}"
}

# ====Test cases==================================================================================

@test "dna skill › SKILL.md exists and starts with a frontmatter block" {
  assert_file_exist "${SKILL_FILE}"

  run head -n 1 "${SKILL_FILE}"
  assert_success
  assert_output "---"

  run helper::skill_frontmatter
  assert_success
  refute_output ""
}

@test "dna skill › frontmatter contains exactly 'name' and 'description'" {
  run bash -c "$(declare -f helper::skill_frontmatter); helper::skill_frontmatter | grep -o '^[A-Za-z_-]*:' | sort | tr '\n' ' '"
  assert_success
  assert_output "description: name: "

  # Every frontmatter line is a field (no multi-line value, no extra content)
  run bash -c "$(declare -f helper::skill_frontmatter); helper::skill_frontmatter | grep -c -v -e '^name:' -e '^description:'"
  assert_output "0"
}

@test "dna skill › frontmatter name is 'dna' and matches the skill directory name" {
  run helper::skill_frontmatter_value "name"
  assert_success
  assert_output "dna"
  assert_equal "$(basename "${SKILL_DIR}")" "${output}"
}

@test "dna skill › frontmatter description is non-empty and at most 1024 characters" {
  run helper::skill_frontmatter_value "description"
  assert_success
  refute_output ""
  assert [ "${#output}" -le 1024 ]
}

@test "dna skill › SKILL.md is under 500 lines" {
  local line_count
  line_count=$(wc -l < "${SKILL_FILE}")
  assert [ "${line_count}" -lt 500 ]
}

@test "dna skill › every reference linked from SKILL.md exists" {
  local linked_references
  linked_references=$(grep -o '(references/[^)#]*)' "${SKILL_FILE}" | tr -d '()' | sort -u)
  assert [ -n "${linked_references}" ]

  local each_reference
  for each_reference in ${linked_references}; do
    assert_file_exist "${SKILL_DIR}/${each_reference}"
  done
}

@test "dna skill › every file in references/ is linked from SKILL.md" {
  assert_dir_exist "${SKILL_DIR}/references"

  local each_file
  for each_file in "${SKILL_DIR}"/references/*; do
    run grep -F "(references/$(basename "${each_file}"))" "${SKILL_FILE}"
    assert_success
  done
}

@test "dna skill › references are one level deep (no sub-directory)" {
  run find "${SKILL_DIR}/references" -mindepth 1 -type d
  assert_success
  assert_output ""
}

@test "dna skill › reference files over 100 lines have a table of contents" {
  local each_file
  for each_file in "${SKILL_DIR}"/references/*.md; do
    if [[ $(wc -l < "${each_file}") -gt 100 ]]; then
      run grep -x "## Contents" "${each_file}"
      assert_success
    fi
  done
}

@test "dna skill › every command of the dna help text is in references/commands.md" {
  local dna_commands
  dna_commands=$(helper::dna_help_commands)
  assert [ -n "${dna_commands}" ]

  # Sanity check of the help text parsing
  run echo "${dna_commands}"
  assert_line "init"
  assert_line "exec"
  assert_line "help"

  local each_command
  for each_command in ${dna_commands}; do
    run grep -x "## ${each_command}" "${SKILL_DIR}/references/commands.md"
    assert_success
  done
}

@test "dna skill › every command of the dna help text has a documentation command page" {
  local each_command
  for each_command in $(helper::dna_help_commands); do
    # 'help' is documented in documentation/dna.md, it has no dedicated command page
    if [[ "${each_command}" != "help" ]]; then
      assert_file_exist "${DNA_COMMAND_DOC_DIR}/${each_command}.md"
    fi
  done
}

@test "dna skill › references/commands.md documents the 'dna skills' command and its options" {
  run grep -x "## skills" "${SKILL_DIR}/references/commands.md"
  assert_success

  run cat "${SKILL_DIR}/references/commands.md"
  assert_output --partial "--install-level"
  assert_output --partial "--destination"
}

@test "dna skill › SKILL.md states the non-interactive rules" {
  run cat "${SKILL_FILE}"
  assert_success
  assert_output --partial "dna up --no-attach"
  assert_output --partial "dna attach"
  assert_output --partial "--no-TTY"
}

@test "dna skill › troubleshooting reference covers the config scheme patch prompt" {
  run cat "${SKILL_DIR}/references/troubleshooting.md"
  assert_success
  assert_output --partial "[y/N/a]"
}

@test "dna skill › no operator-specific content" {
  run grep -r -e "REMOTE_ASSET_ACTIVE" -e "rlrc" "${SKILL_DIR}"
  assert_failure
  assert_output ""
}
