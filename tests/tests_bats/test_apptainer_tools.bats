#!/usr/bin/env bats
# =================================================================================================
# Unit tests for apptainer_tools.bash
#
# Test cases:
# - dna::check_apptainer_profile_env_file validation
# - dna::generate_apptainer_build_sif_script (dna_tar_to_apptainer_sif_converter.sh) generation
# - dna::generate_hpc_server_config_script (dna_hpc_server_config.bash) generation
# - dna::get_apptainer_slurm_exec_flags output
# - dna::generate_apptainer_run_script generation
# - dna::print_apptainer_exec_command output
#
# Note: These tests run on all platforms including macOS (no apptainer binary required).
#       All functions only GENERATE scripts/commands — they never execute apptainer locally.
#
# =================================================================================================
bats_require_minimum_version 1.5.0
bats_path=/usr/lib/bats
error_prefix="[\033[1;31mN2ST ERROR\033[0m]"
if [[ -d ${bats_path} ]]; then
  load "${bats_path}/bats-support/load"
  load "${bats_path}/bats-assert/load"
  load "${bats_path}/bats-file/load"
  load "${SRC_CODE_PATH:?err}/${N2ST_BATS_TESTING_TOOLS_RELATIVE_PATH:?err}/bats_helper_functions"
  load "${SRC_CODE_PATH}/tests/tests_bats/bats_testing_tools/bats_helper_functions_local"
else
  echo -e "\n${error_prefix} $0 path to bats-core helper library unreachable at \"${bats_path}\"!"
  echo '(press any key to exit)'
  read -r -n 1
  exit 1
fi
# ====Tests file configuration=====================================================================
TESTED_FILE="apptainer_tools.bash"
TESTED_FILE_PATH="src/lib/core/utils"
# ....Setup........................................................................................
setup_file() {
  BATS_DOCKER_WORKDIR=$(pwd) && export BATS_DOCKER_WORKDIR
  export MOCK_DNA_DIR=$(temp_make)

  mkdir -p "${MOCK_DNA_DIR}/src/lib/core/utils/"

  cat > "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" << 'EOF'
#!/bin/bash
export MSG_DIMMED_FORMAT=""
export MSG_END_FORMAT=""
export MSG_LINE_CHAR_BUILDER_LVL1="-"
export DNA_ROOT="${MOCK_DNA_DIR}"
export DNA_LIB_PATH="${MOCK_DNA_DIR}/src/lib"
export SUPER_PROJECT_ROOT="${MOCK_PROJECT_ROOT}"
export DN_PROJECT_IMAGE_NAME="test-project"
export PROJECT_TAG="l4t-r36.4.0"
export DN_PROJECT_HUB="norlabulaval"
export DN_PROJECT_GIT_NAME="test-project"

function dna::import_lib_and_dependencies() { return 0; }
function n2st::print_msg() { echo "MSG: $*"; return 0; }
function n2st::print_msg_error() { echo "ERROR: $*" >&2; return 0; }
function n2st::print_msg_done() { echo "DONE: $*"; return 0; }
function n2st::print_msg_warning() { echo "WARNING: $*"; return 0; }
function n2st::draw_horizontal_line_across_the_terminal_window() { echo "---"; return 0; }

for func in $(compgen -A function | grep -e dna:: -e n2st::); do
  export -f "${func}"
done
echo "[dna done] Mock import_dna_lib.bash loaded"
EOF

  export MOCK_PROJECT_ROOT="${MOCK_DNA_DIR}/mock_project"
  mkdir -p "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile"
  echo "DN_PROJECT_PATH=/ros2_ws/src/test-project" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.valeria"
}

setup() {
  mkdir -p "${MOCK_DNA_DIR}/src/lib/core/utils"
  cp "${BATS_DOCKER_WORKDIR}/${TESTED_FILE_PATH}/${TESTED_FILE}" \
    "${MOCK_DNA_DIR}/src/lib/core/utils/"
  source "${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash" || exit 1
  export SUPER_PROJECT_ROOT="${MOCK_PROJECT_ROOT}"
  export DN_PROJECT_IMAGE_NAME="test-project"
  export PROJECT_TAG="l4t-r36.4.0"
  cd "${MOCK_DNA_DIR}" || exit 1
}

teardown() {
  bats_print_run_env_variable_on_error
}

teardown_file() {
  temp_del "${MOCK_DNA_DIR}"
}

# ====Tests: dna::check_apptainer_profile_env_file================================================

@test "dna::check_apptainer_profile_env_file with existing profile › expect success" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::check_apptainer_profile_env_file 'valeria'
  "
  assert_success
}

@test "dna::check_apptainer_profile_env_file with missing profile › expect failure" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::check_apptainer_profile_env_file 'nonexistent_profile'
  "
  assert_failure
  assert_output --partial "not found"
}

# ====Tests: dna::apptainer_target_suffix========================================================

@test "dna::apptainer_target_suffix › replaces underscores with hyphens" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::apptainer_target_suffix 'compute_canada'
  "
  assert_success
  # Note: sourcing the mock import_dna_lib.bash emits a banner line on stdout, so assert the
  # specific normalized suffix line rather than the whole output.
  assert_line "compute-canada"
}

@test "dna::apptainer_target_suffix › leaves single-word profile unchanged" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::apptainer_target_suffix 'valeria'
  "
  assert_success
  # Note: sourcing the mock import_dna_lib.bash emits a banner line on stdout, so assert the
  # specific normalized suffix line rather than the whole output.
  assert_line "valeria"
}

# ====Tests: dna::generate_apptainer_build_sif_script=============================================

@test "dna::generate_apptainer_build_sif_script › creates dna_tar_to_apptainer_sif_converter.sh" {
  local output_dir
  output_dir=$(mktemp -d)

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "
  assert_success
  assert_file_exists "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh contains apptainer build command" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial "apptainer build"
  assert_output --partial "docker-archive:"
  # Conditional compression: --mksquashfs-args is applied only when apptainer >= 1.4.0
  assert_output --partial "--mksquashfs-args"
  # Compression is tunable via APPTAINER_BUILD_COMPRESS (default 'default' = apptainer's own)
  assert_output --partial "APPTAINER_BUILD_COMPRESS:-default"
  # Version check logic must be present
  assert_output --partial "_APPTAINER_VERSION"
  assert_output --partial "_APPTAINER_MAJOR"
  assert_output --partial "_APPTAINER_MINOR"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh is executable" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  assert_file_executable "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › contains the baked-in '.git' content guard" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial "Content guard"
  assert_output --partial "_dna_validate_sif_baked_git"
  assert_output --partial 'git rev-parse --verify HEAD'
  assert_output --partial '/ros2_ws/src/*/.git'
  assert_output --partial "missing/incomplete baked-in '.git'"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › injects SUPER_PROJECT_GIT_DIRNAME and re-validates after move" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # The specific super-project repo dir name is embedded so the guard checks THAT '.git'
  assert_output --partial 'SUPER_PROJECT_GIT_DIRNAME="my-super-project"'
  # The guard runs on the staging SIF AND is re-run on the final SIF after the mv
  assert_output --partial '_dna_validate_sif_baked_git "${SIF_TMP}"'
  assert_output --partial '_dna_validate_sif_baked_git "${SIF_FILE}"'
  assert_output --partial "Post-move validation FAILED"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › sibling-repo guard is non-fatal (warn only), super-project repo is the hard requirement" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # Sibling repos are warned about, not treated as fatal.
  assert_output --partial "SIBLING_WARN incomplete baked repo (non-fatal)"
  # 'rc=1' (the hard failure) is set exactly once — only for the specific super-project repo.
  run bash -c "grep -c 'rc=1' '${output_dir}/dna_tar_to_apptainer_sif_converter.sh'"
  assert_output "1"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › guard neutralizes git safe.directory and reports exec failures" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # A SIF is owned by root while the runtime uid is the user: without safe.directory git refuses a
  # perfectly complete repo ("dubious ownership") and the guard false-fails on a VALID SIF.
  assert_output --partial 'safe.directory="*"'
  # An 'apptainer exec' failure must NOT be reported as a missing '.git'.
  assert_output --partial "DNA_GUARD_RAN"
  assert_output --partial "container RUNTIME failure, NOT proof that the '.git' is missing"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › warns at generation time when SUPER_PROJECT_REPO_NAME is empty" {
  local output_dir
  output_dir=$(mktemp -d)

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    unset SUPER_PROJECT_REPO_NAME
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "
  assert_success
  assert_output --partial "SUPER_PROJECT_REPO_NAME is empty"
  # The guard still degrades to an empty dirname (not the specific repo).
  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_output --partial 'SUPER_PROJECT_GIT_DIRNAME=""'

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › generated script is executable and writable by all (mode 777)" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  # Use stat (mode bits) rather than 'test -w': bats runs as root, which bypasses permission bits.
  # Keep it writable by all: a restrictive mode breaks rsync/scp of the artifact to an HPC server
  # where the user name/uid differs.
  run stat -c '%a' "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output "777"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › regeneration overwrites an existing script" {
  local output_dir
  output_dir=$(mktemp -d)

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script 'a.tar' 'a.sif' '${output_dir}'
    dna::generate_apptainer_build_sif_script 'a.tar' 'a.sif' '${output_dir}'
  "
  assert_success

  rm -rf "${output_dir}"
}

# ====Tests: dna::get_apptainer_slurm_exec_flags==================================================

@test "dna::get_apptainer_slurm_exec_flags › output contains --nv flag" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--nv"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --bind flags" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--bind"
  assert_output --partial "artifact/"
  assert_output --partial "data/external_data/"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains src/ and utilities/ bind mounts" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  # Use literal substrings — DN_PROJECT_PATH is a runtime variable expanded by the generated script
  assert_output --partial "/src/:ro"
  assert_output --partial "/utilities/:ro"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --env GIT_DIR" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--env GIT_DIR="
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --env-file with profile" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--env-file"
  assert_output --partial ".env.valeria"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --writable-tmpfs" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--writable-tmpfs"
}

@test "dna::get_apptainer_slurm_exec_flags › output does NOT contain X11 bind mount" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  refute_output --partial ".X11-unix"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --no-eval flag" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--no-eval"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --cleanenv flag" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--cleanenv"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains --no-home flag" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--no-home"
}

@test "dna::get_apptainer_slurm_exec_flags › --nv flag is always unconditionally included" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--nv"
}

@test "dna::get_apptainer_slurm_exec_flags › APPTAINER_ENABLE_GPU env var is ignored (--nv always included)" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export APPTAINER_ENABLE_GPU=false
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  # --nv is unconditional; APPTAINER_ENABLE_GPU is no longer used
  assert_output --partial "--nv"
}

@test "dna::get_apptainer_slurm_exec_flags › output contains dynamic SLURM --env vars" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'test-sjob'
  "
  assert_success
  assert_output --partial "--env CUDA_VISIBLE_DEVICES="
  assert_output --partial "--env SLURM_JOB_ID="
  assert_output --partial "--env SLURM_TMPDIR="
  assert_output --partial "--env SLURM_JOB_NAME="
  assert_output --partial "--env SLURM_NODELIST="
}

@test "dna::get_apptainer_slurm_exec_flags › output contains DN_CONTAINER_NAME with sjob name" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::get_apptainer_slurm_exec_flags 'valeria' 'artifact/apptainer/test-project-slurm.sif' 'my-sjob'
  "
  assert_success
  assert_output --partial "--env DN_CONTAINER_NAME="
  assert_output --partial "my-sjob"
}

# ====Tests: dna::generate_apptainer_run_script===================================================

@test "dna::generate_apptainer_run_script › creates run script file" {
  local output_dir
  output_dir=$(mktemp -d)

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_IMAGE_NAME='test-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_run_script \
      'NMO-001' \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      '${output_dir}' \
      'launcher/train.py' '--epochs=10'
  "
  assert_success
  assert_file_exists "${output_dir}/run_apptainer_NMO-001.sh"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_run_script › generated script contains apptainer exec" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_IMAGE_NAME='test-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_run_script \
      'NMO-001' \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      '${output_dir}' \
      'launcher/train.py' '--epochs=10'
  "

  run grep "apptainer exec" "${output_dir}/run_apptainer_NMO-001.sh"
  assert_success

  run grep "dn_entrypoint.init.bash" "${output_dir}/run_apptainer_NMO-001.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_run_script › generated script contains python args" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_IMAGE_NAME='test-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_run_script \
      'NMO-001' \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      '${output_dir}' \
      'launcher/train.py' '--epochs=10'
  "

  run grep "launcher/train.py" "${output_dir}/run_apptainer_NMO-001.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_run_script › generated script is executable" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_IMAGE_NAME='test-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_run_script \
      'NMO-001' \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      '${output_dir}' \
      'launcher/train.py'
  "

  assert_file_executable "${output_dir}/run_apptainer_NMO-001.sh"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_run_script › generated script contains Apptainer version warning" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_IMAGE_NAME='test-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_run_script \
      'NMO-001' \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      '${output_dir}' \
      'launcher/train.py'
  "

  run grep "Apptainer >= 1.1.0" "${output_dir}/run_apptainer_NMO-001.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh contains Apptainer version warning" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run grep "Apptainer >= 1.1.0" "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh keeps (does NOT delete) tar archive after SIF conversion" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # The source tar must be KEPT (not auto-deleted) after a successful conversion.
  assert_output --partial "Source tar archive kept (not deleted)"
  # There must be NO active (non-comment) 'rm -f "${TAR_FILE}"' cleanup line.
  run grep -E '^[[:space:]]*rm -f "\$\{TAR_FILE\}"' "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_failure

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh contains --source-tar argument parsing" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm-valeria.sif' \
      '${output_dir}'
  "

  run grep "\-\-source-tar" "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh outputs SIF to \${SCRATCH}/sif" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm-valeria.sif' \
      '${output_dir}'
  "

  # The generated script builds the SIF into the shared scratch SIF cache (${SCRATCH}/sif/)
  run grep 'SIF_DIR="${SCRATCH}/sif"' "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh fails when \$SCRATCH is not set" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm-valeria.sif' \
      '${output_dir}'
  "

  run env -u SCRATCH bash "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_failure
  assert_output --partial "\$SCRATCH is not set"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › selects loadable Apptainer modules before apptainer build" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # Try modules loadable in the active hierarchy before spider-only versions.
  assert_output --partial 'module load "${_APPTAINER_CANDIDATE}"'
  assert_output --partial "module -t avail apptainer"
  assert_output --partial "module spider apptainer"
  assert_output --partial "APPTAINER_STDENV_FALLBACKS"

  rm -rf "${output_dir}"
}

@test "shared Apptainer module loader selects a loadable version ahead of spider-only versions" {
  local loader_file
  loader_file=$(mktemp)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_module_loader_snippet > '${loader_file}'
  "

  run env APPTAINER_LOADER_FILE="${loader_file}" bash -c '
    set -e
    module() {
      case "$1:$2:$3" in
        -t:avail:apptainer) printf "apptainer/1.4.5\\n" ;;
        spider:apptainer:) printf "apptainer/1.5.4\\napptainer/1.4.5\\n" ;;
        load:apptainer/1.5.4:) return 1 ;;
        load:apptainer/1.4.5:) APPTAINER_MOCK_LOADED=1; return 0 ;;
        unload:*) return 0 ;;
        *) return 1 ;;
      esac
    }
    command() {
      if [[ "$1" == "-v" && "$2" == "apptainer" ]]; then
        [[ "${APPTAINER_MOCK_LOADED:-0}" == "1" ]] || return 1
        printf "/mock/bin/apptainer\\n"
      else
        builtin command "$@"
      fi
    }
    apptainer() { printf "apptainer version 1.4.5\\n"; }
    source "${APPTAINER_LOADER_FILE}"
  '
  assert_success
  assert_output --partial "Loaded Apptainer Lmod module 'apptainer/1.4.5'"

  rm -f "${loader_file}"
}

@test "shared Apptainer module loader exits with hints when no module can load" {
  local loader_file
  loader_file=$(mktemp)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_module_loader_snippet > '${loader_file}'
  "

  run env APPTAINER_LOADER_FILE="${loader_file}" bash -c '
    set -e
    module() {
      case "$1:$2:$3" in
        -t:avail:apptainer) printf "apptainer/1.5.4\\n" ;;
        spider:apptainer:) printf "apptainer/1.5.4\\n" ;;
        unload:*) return 0 ;;
        *) return 1 ;;
      esac
    }
    command() {
      if [[ "$1" == "-v" && "$2" == "apptainer" ]]; then return 1; fi
      builtin command "$@"
    }
    source "${APPTAINER_LOADER_FILE}"
  '
  assert_failure
  assert_output --partial "Unable to find or load Apptainer"
  assert_output --partial "APPTAINER_MODULE=apptainer/<version>"
  assert_output --partial "APPTAINER_STDENV_FALLBACKS"

  rm -f "${loader_file}"
}

@test "generated Apptainer scripts contain the shared loader and pass bash syntax checks" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script 'test-project.tar' 'test-project.sif' '${output_dir}'
    dna::generate_registry_to_apptainer_sif_script 'norlabulaval/test-project:latest' 'test-project.sif' '${output_dir}'
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  for script in \
    "${output_dir}/dna_tar_to_apptainer_sif_converter.sh" \
    "${output_dir}/dna_registry_to_apptainer_sif_converter.sh" \
    "${output_dir}/dna_hpc_server_config.bash"; do
    run bash -n "${script}"
    assert_success
    run grep -F "_apptainer_try_module_candidates" "${script}"
    assert_success
  done

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh preserves tar archive and exits on apptainer build failure" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  # The generated script must exit on apptainer build failure without deleting the tar
  run grep "Apptainer build failed.*preserved" "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial "TAR_FILE"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh uses SLURM_TMPDIR-aware mktemp for cache config" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}' \
      'valeria'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial "APPTAINER_CACHEDIR"
  assert_output --partial "APPTAINER_TMPDIR"
  # Generic SLURM_TMPDIR-aware mechanism: works on all HPC servers
  assert_output --partial "SLURM_TMPDIR"
  assert_output --partial "mktemp -d"
  # val-utils.sh / val-mktemp-dir must NOT be present (removed in favour of generic mechanism)
  refute_output --partial "source /etc/profile.d/val-utils.sh"
  refute_output --partial "val-mktemp-dir"

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh contains --help flag support" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial "--help"
  assert_output --partial "-h)"
  # Must use DOCUMENTATION_BUFFER pattern (portable, matches dna::documentation_buffer_to_help_parser)
  assert_output --partial "DOCUMENTATION_BUFFER"
  assert_output --partial 'sed'

  rm -rf "${output_dir}"
}

@test "dna::generate_apptainer_build_sif_script › --help flag on generated script produces usage output" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run bash "${output_dir}/dna_tar_to_apptainer_sif_converter.sh" --help
  assert_success
  assert_output --partial "Usage"
  assert_output --partial "--source-tar"

  rm -rf "${output_dir}"
}

# ====Tests: dna::print_apptainer_exec_command====================================================

@test "dna::print_apptainer_exec_command › output starts with apptainer exec" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_exec_command \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      'test-sjob' \
      'launcher/train.py'
  "
  assert_success
  assert_output --partial "apptainer exec"
  assert_output --partial "dn_entrypoint.init.bash"
}

@test "dna::print_apptainer_exec_command › includes --no-mount cwd (prevents host CWD masking baked-in .git)" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_exec_command \
      'compute_canada' \
      'artifact/apptainer/test-project-slurm.sif' \
      'test-sjob' \
      'launcher/train.py'
  "
  assert_success
  # Apptainer auto-binds the current working directory; without --no-mount cwd the host super-project
  # root (which has no baked-in .git on the HPC server) masks the image's .git and breaks DN/N2ST.
  assert_output --partial "--no-mount cwd"
}

@test "dna::print_apptainer_exec_command › output contains python args" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_exec_command \
      'valeria' \
      'artifact/apptainer/test-project-slurm.sif' \
      'test-sjob' \
      'launcher/train.py'
  "
  assert_success
  assert_output --partial "launcher/train.py"
}

@test "dna::print_apptainer_exec_command with compute_canada profile › contains .env.compute_canada" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::print_apptainer_exec_command \
      'compute_canada' \
      'artifact/apptainer/test-project-slurm.sif' \
      'test-sjob' \
      'launcher/train.py'
  "
  assert_success
  assert_output --partial ".env.compute_canada"
}

# ====Tests: dna::load_apptainer_profile_env======================================================

@test "dna::load_apptainer_profile_env with valid DN_PROJECT_USER › exports DN_PROJECT_USER" {
  # Write a profile env file with a valid DN_PROJECT_USER
  echo "DN_PROJECT_USER=hpc_testuser" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.testprofile"

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'testprofile'
    echo \"DN_PROJECT_USER=\${DN_PROJECT_USER}\"
  "
  assert_success
  assert_output --partial "DN_PROJECT_USER=hpc_testuser"
}

@test "dna::load_apptainer_profile_env with placeholder DN_PROJECT_USER › expect failure" {
  echo "DN_PROJECT_USER=PLACEHOLDER_HPC_USERNAME" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.testprofile"

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'testprofile'
  "
  assert_failure
  assert_output --partial "DN_PROJECT_USER is not configured"
}

@test "dna::load_apptainer_profile_env with empty DN_PROJECT_USER › expect failure" {
  echo "DN_PROJECT_USER=" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.testprofile"

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'testprofile'
  "
  assert_failure
  assert_output --partial "DN_PROJECT_USER is not configured"
}

@test "dna::load_apptainer_profile_env with missing profile file › expect failure" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'nonexistent'
  "
  assert_failure
  assert_output --partial "not found"
}

@test "dna::load_apptainer_profile_env › overrides previously set DN_PROJECT_USER" {
  echo "DN_PROJECT_USER=hpc_jdoe" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.testprofile"

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    export DN_PROJECT_USER='local_mac_user'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'testprofile'
    echo \"DN_PROJECT_USER=\${DN_PROJECT_USER}\"
  "
  assert_success
  assert_output --partial "DN_PROJECT_USER=hpc_jdoe"
}

@test "dna::load_apptainer_profile_env with no DN_PROJECT_USER in profile › expect failure" {
  # Profile that does not set DN_PROJECT_USER at all
  echo "DN_HOST=linux/x86" \
    > "${MOCK_PROJECT_ROOT}/.dockerized_norlab/configuration/hpc_server_profile/.env.testprofile"

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    unset DN_PROJECT_USER
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::load_apptainer_profile_env 'testprofile'
  "
  assert_failure
  assert_output --partial "DN_PROJECT_USER is not configured"
}

# ====Tests: dna::squash_docker_image=============================================================

# Helper: standard mock docker for the new inspect+export+import+tag squash pipeline
_SQUASH_MOCK_DOCKER='
function docker() {
  case "$1" in
    inspect)
      case "$2" in
        --format={{json\ .Config.Env}})
          echo "[\"ROS_DISTRO=humble\",\"WORKDIR=/app\"]" ;;
        --format={{json\ .Config.Entrypoint}})
          echo "[\"/entrypoints/dn_entrypoint.init.bash\"]" ;;
        --format={{json\ .Config.Cmd}})
          echo "[\"/bin/bash\"]" ;;
        --format={{.Config.WorkingDir}})
          echo "/dockerized-norlab/project/src" ;;
        --format={{.Config.User}})
          echo "ros" ;;
        --format={{json\ .Config.Labels}})
          echo "{\"org.opencontainers.image.authors\":\"test\"}" ;;
        *) echo "mock-inspect" ;;
      esac
      return 0 ;;
    create) echo "mock-container-id-abc123"; return 0 ;;
    export) dd if=/dev/zero bs=1 count=1 2>/dev/null; return 0 ;;
    import) echo "sha256:mockimportedimagesha"; return 0 ;;
    tag)   echo "Mock docker tag: $*"; return 0 ;;
    rm)    echo "Mock docker rm: $*"; return 0 ;;
    rmi)   return 0 ;;
    *)     echo "Mock docker: $*"; return 0 ;;
  esac
}
export -f docker
'

@test "dna::squash_docker_image with valid image › expect success and calls docker inspect/create/export/import/tag" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    ${_SQUASH_MOCK_DOCKER}
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_success
  assert_output --partial "Squashing Docker image"
  assert_output --partial "squashed successfully"
}

@test "dna::squash_docker_image › metadata preserved in docker import --change flags" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    ${_SQUASH_MOCK_DOCKER}
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    # DNA_DEBUG=true prints the --change flags to stdout so we can assert their contents
    DNA_DEBUG=true dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_success
  assert_output --partial "ENV ROS_DISTRO="
  assert_output --partial "WORKDIR /dockerized-norlab/project/src"
  assert_output --partial "USER ros"
  assert_output --partial "ENTRYPOINT ["
  assert_output --partial "CMD ["
  assert_output --partial "LABEL org.opencontainers"
}

@test "dna::squash_docker_image › null ENTRYPOINT and CMD are omitted from --change flags" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format={{json\ .Config.Env}})       echo '[]' ;;
            --format={{json\ .Config.Entrypoint}}) echo 'null' ;;
            --format={{json\ .Config.Cmd}})        echo 'null' ;;
            --format={{.Config.WorkingDir}})       echo '' ;;
            --format={{.Config.User}})             echo '' ;;
            --format={{json\ .Config.Labels}})     echo '{}' ;;
            *) echo 'mock-inspect' ;;
          esac
          return 0 ;;
        create) echo 'mock-container-id'; return 0 ;;
        export) dd if=/dev/zero bs=1 count=1 2>/dev/null; return 0 ;;
        import) echo 'sha256:mockimportedimagesha'; return 0 ;;
        tag) return 0 ;;
        rm|rmi) return 0 ;;
        *) return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    # DNA_DEBUG=true prints the --change flags to stdout so we can assert their contents
    DNA_DEBUG=true dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_success
  # The --change flags for null/empty metadata should NOT be present
  refute_output --partial "ENTRYPOINT ["
  refute_output --partial "CMD ["
  refute_output --partial "LABEL "
  refute_output --partial "WORKDIR /"
  refute_output --partial "USER "
}

@test "dna::squash_docker_image › docker inspect failure causes function to return error" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          echo 'ERROR: No such image' >&2
          return 1 ;;
        *)
          echo \"Mock docker: \$*\"
          return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_failure
  assert_output --partial "Failed to inspect image"
}

@test "dna::squash_docker_image › docker create failure causes function to return error" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format={{json\ .Config.Env}}) echo '[]' ;;
            *) echo 'null' ;;
          esac
          return 0 ;;
        create)
          echo 'ERROR: No such image' >&2
          return 1 ;;
        *)
          echo \"Mock docker: \$*\"
          return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_failure
  assert_output --partial "Failed to create temporary container"
}

@test "dna::squash_docker_image › docker export failure causes function to return error and cleans up container" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format={{json\ .Config.Env}}) echo '[]' ;;
            *) echo 'null' ;;
          esac
          return 0 ;;
        create)
          echo 'mock-container-id-abc123'
          return 0 ;;
        export)
          echo 'ERROR: export failed' >&2
          return 1 ;;
        rm)
          echo \"Mock docker rm: \$*\"
          return 0 ;;
        *)
          echo \"Mock docker: \$*\"
          return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_failure
  assert_output --partial "Failed to export container filesystem"
}

@test "dna::squash_docker_image › docker import failure causes function to return error and cleans up tmp" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format={{json\ .Config.Env}}) echo '[]' ;;
            *) echo 'null' ;;
          esac
          return 0 ;;
        create)
          echo 'mock-container-id-abc123'
          return 0 ;;
        export) dd if=/dev/zero bs=1 count=1 2>/dev/null; return 0 ;;
        import)
          echo 'ERROR: import failed' >&2
          return 1 ;;
        rm|rmi) return 0 ;;
        *)
          echo \"Mock docker: \$*\"
          return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_failure
  assert_output --partial "Failed to import squashed image"
}

@test "dna::squash_docker_image › docker tag failure causes function to return error" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    ${_SQUASH_MOCK_DOCKER}

    function docker() {
      case \"\$1\" in
        inspect)
          case \"\$2\" in
            --format={{json\ .Config.Env}}) echo '[]' ;;
            *) echo 'null' ;;
          esac
          return 0 ;;
        create) echo 'mock-container-id-abc123'; return 0 ;;
        export) dd if=/dev/zero bs=1 count=1 2>/dev/null; return 0 ;;
        import) echo 'sha256:mockimportedimagesha'; return 0 ;;
        rm)     echo \"Mock docker rm: \$*\"; return 0 ;;
        tag)
          echo 'ERROR: tag failed' >&2
          return 1 ;;
        rmi)    return 0 ;;
        *)      echo \"Mock docker: \$*\"; return 0 ;;
      esac
    }
    export -f docker

    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image 'norlabulaval/test-project-slurm:l4t-r36.4.0'
  "
  assert_failure
  assert_output --partial "Failed to re-tag squashed image"
}

@test "dna::squash_docker_image › missing image argument causes error" {
  run -127 bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::squash_docker_image
  "
}

# ====dna::generate_registry_to_apptainer_sif_script tests=========================================

@test "dna::generate_registry_to_apptainer_sif_script › creates dna_registry_to_apptainer_sif_converter.sh" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    test -f \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script is executable" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    test -x \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
}

@test "dna::generate_registry_to_apptainer_sif_script › contains the baked-in '.git' content guard" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' 'test-project-slurm.sif' \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial "Content guard"
  assert_output --partial "_dna_validate_sif_baked_git"
  assert_output --partial 'git rev-parse --verify HEAD'
  assert_output --partial "missing/incomplete baked-in '.git'"
}

@test "dna::generate_registry_to_apptainer_sif_script › detects Alliance/Compute Canada login node via CC_CLUSTER" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' 'test-project-slurm.sif' \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'CC_CLUSTER'
  assert_output --partial 'Alliance Canada login node'
  assert_output --partial '--save'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script is executable and writable by all (mode 777)" {
  local output_dir
  output_dir=$(mktemp -d)
  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' 'test-project-slurm.sif' '${output_dir}'
  "
  run stat -c '%a' "${output_dir}/dna_registry_to_apptainer_sif_converter.sh"
  assert_success
  assert_output "777"
  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script contains IMAGE_REF" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'IMAGE_REF="norlabulaval/test-project-slurm:l4t-r36.4.0"'
  assert_output --partial 'SIF_FILENAME="test-project-slurm.sif"'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script contains apptainer build command" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'apptainer build'
  refute_output --partial 'apptainer build --disable-cache'
  assert_output --partial 'docker://${IMAGE_REF}'
  # Conditional compression: --mksquashfs-args is applied only when apptainer >= 1.4.0
  assert_output --partial '--mksquashfs-args'
  # Compression is tunable via APPTAINER_BUILD_COMPRESS (default 'default' = apptainer's own)
  assert_output --partial 'APPTAINER_BUILD_COMPRESS:-default'
  # Version check logic must be present
  assert_output --partial '_APPTAINER_VERSION'
  assert_output --partial '_APPTAINER_MAJOR'
  assert_output --partial '_APPTAINER_MINOR'
}

@test "dna::generate_apptainer_build_sif_script › converts in two phases (sandbox then pack), never fused" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  # Phase 1: extract to a sandbox. Phase 2: pack the sandbox into the SIF.
  assert_output --partial 'apptainer build --sandbox "${_SANDBOX_DIR}" "docker-archive:${TAR_FILE}"'
  assert_output --partial '"${SIF_TMP}" \'
  assert_output --partial '"${_SANDBOX_DIR}"'
  # The sandbox rootfs is validated BEFORE packing (cheap plain-filesystem check).
  assert_output --partial 'Sandbox validation passed'
  # The FUSED conversion (the one that silently drops the baked-in '.git') must NOT be generated.
  run grep -E 'apptainer build .*"\$\{SIF_TMP\}" *\\?$' -A1 "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  refute_output --partial 'docker-archive:${TAR_FILE}'

  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › converts in two phases (sandbox then pack)" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_registry_to_apptainer_sif_script \
      'my-hub/test-project-slurm:tag' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_registry_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial 'apptainer build --sandbox'
  assert_output --partial 'Stage 1/2'
  assert_output --partial 'Stage 2/2'
  assert_output --partial 'Sandbox validation passed'

  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › is turn-key: --force/--image/--tag, persistent cache, heartbeat, watchdog" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_registry_to_apptainer_sif_script \
      'my-hub/test-project-slurm:tag' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_registry_to_apptainer_sif_converter.sh"
  assert_success
  # Options absorbed from the (now retired) super-project prestage helper.
  assert_output --partial 'FORCE_REBUILD'
  assert_output --partial 'OVERRIDE_IMAGE'
  assert_output --partial 'OVERRIDE_TAG'
  assert_output --partial '--login-node-only'
  # Persistent OCI blob cache so a --force rebuild does not re-download the layers.
  assert_output --partial 'APPTAINER_PRESTAGE_CACHEDIR'
  # Non-interactive registry credentials.
  assert_output --partial 'APPTAINER_DOCKER_USERNAME'
  assert_output --partial 'APPTAINER_DOCKER_PASSWORD'
  # Progress heartbeat + stall detection and the SLURM-time-aware watchdog.
  assert_output --partial '_dna_heartbeat_start'
  assert_output --partial 'APPTAINER_BUILD_STALL_SEC'
  assert_output --partial '_dna_timeout_args'

  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › fetches on the login node then packs inside salloc" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_REPO_NAME='my-super-project'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_registry_to_apptainer_sif_script \
      'my-hub/test-project-slurm:tag' 'test-project-slurm.sif' '${output_dir}'
  "

  run cat "${output_dir}/dna_registry_to_apptainer_sif_converter.sh"
  assert_success
  # STAGE 2 is handed to a compute node via a self re-exec marked by DNA_SIF_STAGE2_SANDBOX.
  assert_output --partial 'DNA_SIF_STAGE2_SANDBOX'
  assert_output --partial 'exec salloc'
  # The sandbox lives on the SHARED filesystem so the compute node can read it.
  assert_output --partial '_SANDBOX_ROOT'

  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script contains --docker-login flag support" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \\
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \\
      'test-project-slurm.sif' \\
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial '--docker-login'
  assert_output --partial 'USE_DOCKER_LOGIN'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script outputs SIF to \${SCRATCH}/sif" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0-valeria' \
      'test-project-slurm-valeria.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'SIF_DIR="${SCRATCH}/sif"'
}

@test "dna::generate_registry_to_apptainer_sif_script › registry fetch stays on the login node, packing goes to salloc" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0-valeria' \
      'test-project-slurm-valeria.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  # The docker:// registry FETCH needs internet, so stage 1 always runs where the script is
  # started (the login node); only the network-free PACK stage is re-exec'd into salloc.
  assert_output --partial 'Stage 1/2: fetching and extracting'
  assert_output --partial 'exec salloc'
  # Opting out of the allocation must be possible (unscheduled clusters, permissive login nodes).
  assert_output --partial 'APPTAINER_BUILD_NO_SALLOC'
  assert_output --partial 'LOGIN_NODE_ONLY'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script uses SLURM_TMPDIR-aware mktemp for cache config" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\" \
      'valeria'
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'APPTAINER_CACHEDIR'
  assert_output --partial 'APPTAINER_TMPDIR'
  # Generic SLURM_TMPDIR-aware mechanism: works on all HPC servers
  assert_output --partial 'SLURM_TMPDIR'
  assert_output --partial 'mktemp -d'
  # val-utils.sh / val-mktemp-dir must NOT be present (removed in favour of generic mechanism)
  refute_output --partial 'source /etc/profile.d/val-utils.sh'
  refute_output --partial 'val-mktemp-dir'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script contains --help flag support" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial '--help'
  assert_output --partial '-h)'
  # Must use DOCUMENTATION_BUFFER pattern (portable, matches dna::documentation_buffer_to_help_parser)
  assert_output --partial 'DOCUMENTATION_BUFFER'
  assert_output --partial 'sed'
}

@test "dna::generate_registry_to_apptainer_sif_script › --help flag on generated script produces usage output" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    bash \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\" --help
  "
  assert_success
  assert_output --partial 'Usage'
  assert_output --partial '--docker-login'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script selects loadable Apptainer modules" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'module load "${_APPTAINER_CANDIDATE}"'
  assert_output --partial 'module -t avail apptainer'
  assert_output --partial 'module spider apptainer'
  assert_output --partial 'APPTAINER_STDENV_FALLBACKS'
}

@test "dna::generate_registry_to_apptainer_sif_script › httpproxy only loads inside a SLURM job (never on the login node)" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  # Isolated compute nodes (e.g. Alliance Canada / compute_canada) need the httpproxy module for
  # outbound internet, but loading it on the login node routes docker.io through the proxy and
  # returns 'Forbidden'. The fetch normally runs on the login node, and the packing stage needs no
  # network at all, so the httpproxy load MUST be gated behind an in-SLURM-job guard.
  assert_output --partial 'module spider httpproxy'
  assert_output --partial 'module load httpproxy'
  assert_output --partial 'APPTAINER_BUILD_NO_HTTPPROXY'
  # Guarded by both the stage (never for the network-free pack) and the SLURM_JOB_ID check.
  assert_output --partial 'if [[ "${_DNA_STAGE}" != "pack" ]] && [[ -n "${SLURM_JOB_ID:-}" ]] \'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script contains error message on build failure" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'Stage 1/2 FAILED: could not fetch/extract image'
  assert_output --partial 'Stage 2/2 FAILED: could not pack the sandbox'
  assert_output --partial '--docker-login'
}

@test "dna::generate_registry_to_apptainer_sif_script › generated script uses APPTAINER_TMPDIR staging before moving SIF to destination" {
  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    export SUPER_PROJECT_ROOT='${MOCK_PROJECT_ROOT}'
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    output_dir=\$(mktemp -d)
    dna::generate_registry_to_apptainer_sif_script \
      'norlabulaval/test-project-slurm:l4t-r36.4.0' \
      'test-project-slurm.sif' \
      \"\${output_dir}\"
    cat \"\${output_dir}/dna_registry_to_apptainer_sif_converter.sh\"
  "
  assert_success
  assert_output --partial 'SIF_STAGING_DIR'
  assert_output --partial 'SIF_TMP'
  assert_output --partial 'APPTAINER_TMPDIR'
  assert_output --partial 'mv "${SIF_TMP}" "${SIF_FILE}"'
}

@test "dna::generate_apptainer_build_sif_script › dna_tar_to_apptainer_sif_converter.sh uses APPTAINER_TMPDIR staging before moving SIF to destination" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_apptainer_build_sif_script \
      'test-project-slurm.l4t-r36.4.0.tar' \
      'test-project-slurm.sif' \
      '${output_dir}'
  "

  run cat "${output_dir}/dna_tar_to_apptainer_sif_converter.sh"
  assert_success
  assert_output --partial 'SIF_STAGING_DIR'
  assert_output --partial 'APPTAINER_TMPDIR'
  assert_output --partial 'mv "${SIF_TMP}" "${SIF_FILE}"'

  rm -rf "${output_dir}"
}

@test "dna::generate_registry_to_apptainer_sif_script › missing image_ref argument causes error" {
  run -127 bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_registry_to_apptainer_sif_script
  "
}

# ====Tests: dna::generate_hpc_server_config_script===============================================

@test "dna::generate_hpc_server_config_script › creates dna_hpc_server_config.bash" {
  local output_dir
  output_dir=$(mktemp -d)

  run bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "
  assert_success
  assert_file_exists "${output_dir}/dna_hpc_server_config.bash"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › embeds artifact/apptainer/README.md generation" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial "artifact/apptainer/README.md"
  assert_output --partial "AUTO-GENERATED DIRECTORY"
  assert_output --partial "README_EOF"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script is executable and writable by all (mode 777)" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run stat -c '%a' "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output "777"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script has a bash shebang" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run head -1 "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial "#!/bin/bash"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script contains directory structure setup" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial "artifact/apptainer"
  assert_output --partial "artifact/optuna_storage"
  assert_output --partial "artifact/slurm_jobs_logs"
  assert_output --partial "artifact/tensorboard_tmp"
  assert_output --partial "data/external_data"
  assert_output --partial "data/repository_data"
  assert_output --partial "data/shared_data"
  assert_output --partial "slurm_jobs"
  # src/ and utilities/ must be present: they are bind-mounted at apptainer exec time for fast iteration
  assert_output --partial '"src"'
  assert_output --partial '"utilities"'
  assert_output --partial "mkdir -p"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script selects loadable Apptainer modules" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial 'module load "${_APPTAINER_CANDIDATE}"'
  assert_output --partial "module -t avail apptainer"
  assert_output --partial "module spider apptainer"
  assert_output --partial "APPTAINER_STDENV_FALLBACKS"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script contains apptainer registry login with --username and docker://docker.io" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  # New pattern: apptainer registry login --username <username> docker://docker.io
  assert_output --partial "apptainer registry login"
  assert_output --partial "--username"
  assert_output --partial "docker://docker.io"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script does NOT contain val-utils.sh sourcing (generic SLURM_TMPDIR mechanism used instead)" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}' 'valeria'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  # val-utils.sh removed: generic SLURM_TMPDIR mechanism is used on all HPC servers
  refute_output --partial "source /etc/profile.d/val-utils.sh"
  refute_output --partial "val-mktemp-dir"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script contains --help flag support" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial "--help"
  assert_output --partial "-h)"
  # Must use DOCUMENTATION_BUFFER pattern (portable, matches dna::documentation_buffer_to_help_parser)
  assert_output --partial "DOCUMENTATION_BUFFER"
  assert_output --partial 'sed'

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › --help flag on generated script produces usage output" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run bash "${output_dir}/dna_hpc_server_config.bash" --help
  assert_success
  assert_output --partial "Usage"
  assert_output --partial "--target-dir"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script contains --target-dir argument parsing" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run cat "${output_dir}/dna_hpc_server_config.bash"
  assert_success
  assert_output --partial "--target-dir"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › generated script fails when --target-dir is provided without argument" {
  local output_dir
  output_dir=$(mktemp -d)

  bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script '${output_dir}'
  "

  run bash "${output_dir}/dna_hpc_server_config.bash" --target-dir 2>&1
  assert_failure
  assert_output --partial "--target-dir requires a path argument"

  rm -rf "${output_dir}"
}

@test "dna::generate_hpc_server_config_script › missing output_dir argument causes error" {
  run -127 bash -c "
    source ${MOCK_DNA_DIR}/src/lib/core/utils/import_dna_lib.bash
    source ${MOCK_DNA_DIR}/src/lib/core/utils/apptainer_tools.bash
    dna::generate_hpc_server_config_script
  "
}

