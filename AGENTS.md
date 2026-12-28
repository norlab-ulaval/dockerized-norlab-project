# dockerized-norlab-project (DNA)

## Description

_Dockerized-NorLab project application (DNA)_ is the user side companion of the
[Dockerized-NorLab (DN)](https://github.com/norlab-ulaval/dockerized-norlab/tree/main) image
builder. It provides a containerized workflow tailor-made for robotic research. DNA manages the
DN container lifecycle, providing functionality for robotic software development, deployment,
testing, continuous integration, slurm job experimentation and release publishing.

## Layout

- `documentation/` contains the DNA application documentation.
- `src/` contains repository source code.
- `src/bin/dna` is the DNA application entrypoint.
- `src/lib/` contains library files.
- `src/lib/skills/dna/` is the `dna` agent skill, installed by `dna skills`.
- `tests/` contains tests files.
- `tests/tests_bats/` contains N2ST bats framework files that are mainly used for unit-testing.
- `tests/tests_dryrun_and_tests_scripts/` contains integration tests.
- `utilities/` contains external libraries such as N2ST and NBS.
- `utilities/tmp/dockerized-norlab-project-mock` is used for cloning a fresh copy of a mock
  super project from https://github.com/norlab-ulaval/dockerized-norlab-project-mock.git on
  test execution.
- `.junie/plans/` contains the plans and `.junie/ai_artifact/reports/` the reports. Older
  references to `.junie/active_plans/`, `.junie/ai_artifact/plans/` or
  `.junie/ai_ignored/archive_plans/` now mean `.junie/plans/`; the file names did not change.

## Terminology

- **DNA**: _Dockerized-NorLab project application_, i.e. the current repository.
- **DN**: _Dockerized-NorLab_, the image builder.
- **N2ST**: the `norlab-shell-script-tools` library.
- **NBS**: the `norlab-build-system` library.
- **Super project**: a repository that installs and uses DNA, also called the user side.
  `dockerized-norlab-project-mock` is a mock of one.

## Branches and commits

- Bleeding edge: `dev`
- Release: `main`
- Pre-release: `beta`
- Create a branch only when the user asks for one. Branch from the bleeding-edge branch.
- Name a branch `<type>-<short-description>-<ISSUE-ID>`, where `<type>` is a Conventional Commits
  type, e.g. `feat-add-skills-install-support-NMO-839`.
- Never commit to a release, pre-release or bleeding-edge branch; send changes there through a
  pull request.
- Commit only when the user asks. Use a Conventional Commits message with `[ISSUE-ID]` in the
  subject.
- `CHANGELOG.md` and `version.txt` are generated from commit messages by `semantic-release`; do
  not edit them. For a breaking change, use `!` in the commit subject and include a
  `BREAKING CHANGE:` footer with the migration note.

## YouTrack

- Project key: `NMO`
- Execution-start state: `In Progress`
- Review state: `To Review`

Use these state names exactly and verify that they are permitted by the YouTrack field schema.

## How to run tests

```shell
# All unit tests (bats, in a Docker container)
bash tests/run_bats_core_test_in_n2st.bash
# One bats file
bash tests/run_bats_core_test_in_n2st.bash tests/tests_bats/<test file>.bats
# All dry-run and integration tests
bash tests/run_all_dryrun_and_tests_script.bash
# All dry-run and integration tests, including the long tests
bash tests/run_all_dryrun_and_tests_script_long_test.bash
```

## Creating a config scheme patch

When a change to DNA requires an update of the super project configuration, e.g. a new required
directory or a new template file:

1. Increment `DNA_RELEASE_CONFIG_SCHEME_VERSION` in `.env.dockerized-norlab-project`.
2. Create a script named `config_scheme_<FROM>to<TO>.bash` in `src/lib/core/patches/`, based on
   `src/lib/core/patches/config_scheme_patch_template.bash`.
3. Add the missing resources with the helper functions of `patch_helper.bash`:
    - `dna::patch_add_file_if_missing <template_source> <target_dest> <description>`
    - `dna::patch_add_directory_if_missing <template_source> <target_dest> <description>`
    - `dna::patch_add_content_if_missing <target_file> <search_string> <content_to_add> <description>`
    - `dna::patch_modify_content <target_file> <search_pattern> <replace_pattern> <description>`

`template_source` is relative to `src/lib/template/`. `target_dest` and `target_file` are relative
to the super project root. Refer to `documentation/project_initialization_and_configuration.md`
for more details.
