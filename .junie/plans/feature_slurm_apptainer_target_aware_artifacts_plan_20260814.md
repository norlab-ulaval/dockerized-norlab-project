# Implementation Plan — Target-aware SLURM Apptainer artifacts

- **Task type:** feature / bugfix
- **Date:** 2026-08-14
- **Status:** IMPLEMENTED (operator decisions incorporated) — YouTrack NMO-836
- **Author:** Junie

## 1. Problem

DNA's SLURM Apptainer pipeline produces artifacts (Docker image tag, `.sif`, `.tar`, and the
generated converter/config scripts) whose names/locations **do not encode the target platform**
(`mamba` / `valeria` / `compute_canada`). Building/pushing for one target therefore overwrites
the artifacts previously produced for another (e.g. `valeria` clobbers `compute_canada`).

## 2. Operator decisions (authoritative)

1. **Adopt the IMPROVED script layout**: the generated SIF is built into `${SCRATCH}/sif/` on the
   HPC server (drop the `--target-dir` option; require `$SCRATCH`), plus the robustness upgrades
   (salloc re-exec, SLURM-account auto-detect, arch guard, tunable squashfs compression,
   `--source-tar`).
2. **Target suffix format = least error prone** → normalize the profile by replacing `_` with `-`
   (e.g. `compute_canada` → `compute-canada`). One central helper is the single source of truth so
   the writer (converter) and the readers (SLURM templates / run script) can never drift.
3. **Consolidate DNA-generated artifacts** for a target under `artifact/apptainer/<target>/`
   (uses the raw profile name, matching `.env.<profile>`). Local files keep fixed names; the
   per-target directory provides separation.

### Resulting naming scheme

| Artifact | Location / name |
| --- | --- |
| Docker image tag (slurm) | `${DN_PROJECT_HUB}/${DN_PROJECT_IMAGE_NAME}-slurm:${PROJECT_TAG}-<suffix>` |
| Local `.tar` + converter/config scripts | `artifact/apptainer/<profile>/…` (fixed names) |
| SIF on HPC (shared `${SCRATCH}/sif/`) | `${DN_PROJECT_IMAGE_NAME}-slurm-<suffix>.sif` |

Where `<suffix> = dna::apptainer_target_suffix(<profile>)` (hyphenated) and `<profile>` is the raw
profile name. The SIF **must** carry the suffix because `${SCRATCH}/sif/` is shared across targets;
the local `.tar`/scripts rely on the per-target directory instead.
**Regular (non-slurm) image/tar naming is untouched.**

## 3. Affected files

### 3.1 Core generation — `src/lib/core/utils/apptainer_tools.bash`
- **Add** `dna::apptainer_target_suffix <profile>` → echoes hyphenated suffix.
- **Rewrite** `dna::generate_apptainer_build_sif_script` to emit the IMPROVED tar→SIF script:
  `$SCRATCH` validation, output to `${SCRATCH}/sif/${SIF_FILENAME}`, `--source-tar=<path>`,
  architecture guard (`APPTAINER_ALLOW_ARCH_MISMATCH`), salloc re-exec with account auto-detect,
  `APPTAINER_TMPDIR/CACHEDIR` scratch staging + `mv`, tunable `--mksquashfs-args`
  (`APPTAINER_BUILD_COMPRESS`, default `none`) guarded by apptainer ≥ 1.4.0, tar deletion on
  success. Drop `--target-dir`. `SIF_FILENAME` is injected from the (already target-suffixed)
  `sif_name` argument.
- **Rewrite** `dna::generate_registry_to_apptainer_sif_script` to emit the IMPROVED registry→SIF
  script (same layout/robustness; keep `--docker-login`; drop `--target-dir`).
- **Update** `dna::generate_hpc_server_config_script` to also ensure `${SCRATCH}/sif` exists (the new
  SIF home) while keeping the existing super-project directory bootstrap.
- Update the function header docs + the file-level `Globals` comment accordingly.

### 3.2 Callers — `src/lib/commands/build.bash`
- Compute `local target_suffix; target_suffix="$(dna::apptainer_target_suffix "${apptainer_profile}")"`.
- `apptainer_save_dir="${SUPER_PROJECT_ROOT}/artifact/apptainer/${apptainer_profile}"` (per-target).
- `image_name="${DN_PROJECT_HUB}/${DN_PROJECT_IMAGE_NAME}-slurm:${PROJECT_TAG}-${target_suffix}"`.
- `sif_name="${DN_PROJECT_IMAGE_NAME}-slurm-${target_suffix}.sif"`.
- `.tar` fixed name inside the target dir.
- Apply to **both** the `--gs-only` block (~L371–404) and the main apptainer block (~L515–607),
  including the "Next steps" hint text (paths now contain `<profile>/`).

### 3.3 Callers — `src/lib/commands/save.bash` (slurm + `--apptainer` only)
- Apply the `-slurm:…-<suffix>` tag and `-slurm-<suffix>.sif` name (L156, L192); the `.tar` name may
  stay as-is (save writes to a unique timestamped dir). Non-`--apptainer` path stays unchanged.

### 3.4 Run-script generation — `src/lib/core/execute/run.slurm.apptainer.bash`
- `default_sif_path="${SCRATCH}/sif/${DN_PROJECT_IMAGE_NAME}-slurm-<suffix>.sif"` (L151).
- `output_dir`/`apptainer_save_dir` → `artifact/apptainer/<profile>` (L150/158).
- Update the "Next steps" hint referencing the converter script path.

### 3.5 SLURM job templates (×3, per target)
`src/lib/template/slurm_jobs/template/slurm_job.DNA_SJOB_NAME.apptainer.<target>.bash`
- L99/97/102: `SIF_PATH="${SIF_PATH:-${SCRATCH}/sif/PLACEHOLDER_DN_PROJECT_IMAGE_NAME-slurm-<target>.sif}"`
  (hardcode `<target>` per file). Keep the `${SIF_PATH:-…}` override hook.
- Update the "[hint] Build it with …" line and the transfer/build comment blocks to reference
  `artifact/apptainer/<target>/dna_*_to_apptainer_sif_converter.sh`.

### 3.6 Config-scheme patch (REQUIRED by repo guideline)
Modifying the super-project SLURM templates changes already-initialized super projects, so:
- Bump `DNA_RELEASE_CONFIG_SCHEME_VERSION` `6 → 7` in `.env.dockerized-norlab-project`.
- Add `src/lib/core/patches/config_scheme_6to7.bash` (modeled on `config_scheme_5to6.bash`):
  replace the 3 apptainer templates wholesale via `dna::patch_replace_file` and re-apply the
  `PLACEHOLDER_DN_PROJECT_IMAGE_NAME` substitution. (Non-apptainer templates unchanged → not
  touched.)

### 3.7 Tests
- `tests/tests_bats/test_apptainer_tools.bats` — new SIF/script names, `${SCRATCH}/sif` output,
  new content markers (salloc re-exec, arch guard, `APPTAINER_BUILD_COMPRESS`, `--source-tar`),
  remove `--target-dir` expectations.
- `tests/tests_bats/test_save_apptainer.bats` — target-suffixed tag/sif.
- `tests/tests_bats/test_build.bats` — regenerated-message / path assertions.
- `tests/tests_dryrun_and_tests_scripts/dryrun_apptainer_command_generation.bash` — export `SCRATCH`,
  updated filenames/paths, new content checks.
- `tests/tests_containerized_apptainer/container_test_scripts/test_pipeline_tar_to_sif.bash` — export
  `SCRATCH`, look for SIF under `${SCRATCH}/sif/`, set `APPTAINER_ALLOW_ARCH_MISMATCH=1` if the mock
  tar arch differs, `APPTAINER_BUILD_NO_SALLOC=1`.
- **Add** `tests/tests_bats/test_config_scheme_6to7.bats` (modeled on `test_config_scheme_5to6.bats`).
- Sanity-check `tests/tests_containerized_apptainer/container_test_scripts/test_slurm_job_template.bash`
  and `tests/setup_mock.bash` for the new SIF path.

### 3.8 Documentation
- `documentation/command/apptainer.md`, `save.md`, `build.md` — update artifact paths/names and the
  HPC build/transfer steps.

## 4. Verification strategy
- `bash tests/run_bats_core_test_in_n2st.bash` (focus: apptainer_tools, save_apptainer, build,
  config_scheme_6to7).
- `bash tests/run_all_dryrun_and_tests_script.bash` (dry-run apptainer generation).
- `shellcheck` the modified/added shell files.
- Manual assertion: two different targets yield non-colliding image tags, SIF names, and per-target
  artifact directories.

## 5. Risks / edge cases
- **SIF-path drift** between converter output and template/run lookup → mitigated by the single
  suffix helper + hardcoded per-target templates that mirror the exact formula.
- **`$SCRATCH` now mandatory** in generated scripts and templates → tests must export it; documented
  as a prerequisite (already true on HPC).
- **Arch guard** may block the containerized mock test on a mismatched arch → use
  `APPTAINER_ALLOW_ARCH_MISMATCH=1` there.
- **Patch idempotency** → `dna::patch_replace_file` + re-substitution is safe to re-run (mirrors
  5to6).
- **`--gs-only` regen** must land in the per-target dir so it matches a prior `--save`/`--push`.

## 6. Out of scope
- Regular (non-slurm) image/tar/tag naming.
- Changing the apptainer exec flags / bind mounts.

## 7. Open items for confirmation
- OK to introduce the **v6→v7 config-scheme patch** (required because super-project templates
  change)? 
- Confirm the **local artifact directory** should use the raw profile name (`compute_canada`) while
  the **tag/SIF** use the hyphenated suffix (`compute-canada`). (This is the least-error-prone split:
  no transform for the directory, tag-safe hyphen for the registry/SIF.)
