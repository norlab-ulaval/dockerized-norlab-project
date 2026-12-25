# DNA commands

Options of every `dna` command, taken from the `--help` output. Run `dna COMMAND --help` when an
option is missing here.

## Contents

- [init](#init)
- [build](#build)
- [up](#up)
- [down](#down)
- [attach](#attach)
- [exec](#exec)
- [run](#run)
- [project](#project)
- [save](#save)
- [load](#load)
- [config](#config)
- [version](#version)
- [update](#update)
- [skills](#skills)
- [help](#help)

## init

`dna init [--help]`

- Initializes a DNA project: creates `.dockerized_norlab/` and the project directories.
- Must run at the root of a git repository.
- Interactive: asks `Execute? [y/N]`, and a second confirmation when `.dockerized_norlab/`
  already exists (existing files are kept with the suffix `.old`).

## build

`dna build [OPTIONS] [SERVICE] [-- <any-docker-argument>]`

| Option | Effect |
|---|---|
| `--multiarch` | Build for multiple architectures |
| `--rmab` | Re-create the local docker buildx multiarch builder |
| `--online-build` | Build sequentially, pushing and pulling intermediate images from Docker Hub (needs authentication) |
| `--save DIRPATH` | Save the built image to a directory (`develop`, `deploy` or `slurm`) |
| `--push` | Push the image to Docker Hub (`deploy` or `slurm`, needs authentication) |
| `--apptainer <profile>` | HPC Apptainer workflow, `slurm` only, combined with `--save` or `--push` |
| `--squash` | Collapse the image layers into one (needs `python3` on the host) |
| `--gs-only` | With `--apptainer`: regenerate the HPC converter script only, no build |

| SERVICE | Builds |
|---|---|
| `develop` | develop images |
| `deploy` | deploy images |
| `ci-tests` | CI tests images |
| `slurm` | slurm images |
| `release` | release images |
| `core` | core images |

- Without SERVICE, all services are built for the host architecture.
- Builds offline from the local image store by default.

## up

`dna up [OPTIONS] [SERVICE] [-- COMMAND [ARGS...]]`

| Option | Effect |
|---|---|
| `--no-attach` | Start the container without attaching. Not compatible with the execute options; a COMMAND is not executed |
| `-e, --env stringArray` | Set container environment variables |
| `-w, --workdir string` | Override the working directory |
| `-T, --no-TTY` | Disable pseudo-TTY allocation |
| `--detach` | Execute COMMAND in the background |
| `--dry-run` | Requires `--detach` |

- SERVICE: `develop` (default) or `deploy`.
- Without `--no-attach` and without COMMAND, attaches to an interactive `bash`. Agents use
  `dna up --no-attach`.
- The container keeps running in the background after the command returns.

## down

`dna down [OPTIONS] [<any-docker-compose-down-flags>]`

| Option | Effect |
|---|---|
| `--slurm` | Stop the project slurm containers |

## attach

`dna attach [OPTIONS] [SERVICE]`

- SERVICE: `develop` (default) or `deploy`.
- Opens an interactive shell in the running container. For humans only.

## exec

`dna exec [OPTIONS] [SERVICE] [--] COMMAND [ARGS...]`

| Option | Effect |
|---|---|
| `-e, --env stringArray` | Set container environment variables |
| `-w, --workdir string` | Override the working directory |
| `-T, --no-TTY` | Disable pseudo-TTY allocation |
| `--detach` | Execute COMMAND in the background |
| `--dry-run` | Requires `--detach` |

- SERVICE: `develop` (default) or `deploy`.
- The container must be running.
- Options go before SERVICE and COMMAND. `-e` and `-w` take a space-separated value.
- Without COMMAND, opens an interactive `bash`. For humans only.

## run

`dna run [OPTIONS] SERVICE`

| Form | Use |
|---|---|
| `dna run [OPTIONS] develop\|deploy [--] [COMMAND [ARGS...]]` | Run a command in a new, uniquely named container |
| `dna run [OPTIONS] ci-tests [COMMAND [ARG...]]` | Run the CI tests container (after `dna build ci-tests`) |
| `dna run [OPTIONS] slurm <sjob-id> [--] <python-cmd-args>` | Run a SLURM job container |
| `dna run [OPTIONS] slurm <sjob-id> --generate-apptainer <profile> [--] <python-cmd-args>` | Generate an Apptainer run script, nothing is executed |

| Option | Effect |
|---|---|
| `-e, --env stringArray` | Set container environment variables |
| `-w, --workdir string` | Override the working directory |
| `-T, --no-TTY` | Disable pseudo-TTY allocation |
| `-v, --volume stringArray` | Bind mount a volume |
| `--detach` | Execute COMMAND in the background (`develop`, `deploy`) |
| `--dry-run` | Requires `--detach` (`develop`, `deploy`) |
| `--help-develop`, `--help-deploy`, `--help-slurm`, `--help-slurm-apptainer`, `--help-ci-tests` | Service-specific help |

- SERVICE is required.
- Can run while the project container is up.
- `develop` or `deploy` without COMMAND opens an interactive shell. For humans only.
- SLURM options: see [slurm-apptainer.md](slurm-apptainer.md).

## project

`dna project [validate|sanity|init_secrets|dotenv] [OPTIONS]`

| Subcommand | Effect |
|---|---|
| `validate` | Validate the `.dockerized_norlab` configuration: compose config with interpolation, then build and run in dry-run mode for each service |
| `validate --slurm ["<slurm/job/dir/path>"]` | Validate the slurm configuration only (default directory `slurm_jobs/`) |
| `validate --include-multiarch` | Include multi-architecture image validation |
| `sanity` | Check that the required components and dependencies are installed |
| `init_secrets` | Generate `secrets/dna_ssh_password.txt` if missing; `--override` regenerates it |
| `dotenv` | Show the consolidated and interpolated dotenv files |

## save

`dna save [OPTIONS] DIRPATH SERVICE`

| Option | Effect |
|---|---|
| `--apptainer <profile>` | `slurm` only: also generate the tar-to-SIF converter script and Apptainer metadata |
| `--squash` | Squash the image before saving (needs `python3` on the host) |

- SERVICE: `develop`, `deploy` or `slurm`.
- Output directory: `DIRPATH/dna-save-<SERVICE>-<REPO_NAME>-<timestamp>`.
- Details: [offline-save-load.md](offline-save-load.md).

## load

`dna load [OPTIONS] [SAVE_DIR_PATH]`

- SAVE_DIR_PATH is a `dna-save-<SERVICE>-<REPO_NAME>-<timestamp>` directory. Without it, the
  current directory is used.
- Details: [offline-save-load.md](offline-save-load.md).

## config

`dna config [OPTIONS] MODE [--] [DOCKER_CONFIG_FLAGS|DOCKER_BAKE_FLAGS]`

| Option | Effect |
|---|---|
| `--bake` | Use `docker buildx bake` instead of `docker compose config` |
| `--compose-to-bake` | Print the compose file converted to bake format |
| `-q, --quiet` | Print the docker command output only |

| MODE | Shows |
|---|---|
| `build-core`, `build-core-ma` | Core build config, native or multi-architecture |
| `build`, `build-ma` | All build config, native or multi-architecture |
| `dev [platform]` | Development mode |
| `deploy [platform]` | Deployment mode |
| `ci-tests` | CI tests mode |
| `slurm` | SLURM mode |
| `release [platform]` | Release mode |

Platforms: `darwin`, `linux`, `jetson`.

## version

`dna version [OPTIONS]`

| Option | Effect |
|---|---|
| `--short, -s` | Version number only |
| `--all, -a` | Detailed version information |
| `--config-scheme, -c` | Config scheme version only |

## update

`dna update [OPTIONS]`

| Option | Effect |
|---|---|
| `-y, --yes` | Update without confirmation |
| `--status` | Show update information and exit |
| `--toggle-auto` | Enable or disable the daily auto-update |
| `--include-prerelease` | Consider both main and beta branches |

- Without `--yes`, asks for confirmation when an update is available.
- Updating DNA is the user's decision. Do not run `dna update --yes` unasked.

## skills

`dna skills [OPTIONS]`

Installs this skill where AI agents look for skills.

| Option | Values | Default |
|---|---|---|
| `--install-level=<level>` | `repo` (current repository), `global` (home directory) | `repo` |
| `--destination=<dest>` | `agents`, `claude`, `junie`, or a path to a skills directory | `agents` |

- Installs to `<base>/.<destination>/skills/dna/`, or to `<path>/dna/` for a path.
- A path must contain a `/` and cannot be combined with `--install-level`.
- `repo` level must run at the root of a git repository.
- Running it again updates the installed skill in place.

## help

`dna help` shows the command list. `dna COMMAND --help` shows the help of a command.
