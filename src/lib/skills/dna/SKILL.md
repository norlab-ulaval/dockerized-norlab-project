---
name: dna
description: Operates the Dockerized-NorLab project application (DNA) command line to initialize, build, start, stop and run commands in a project's Docker container. Use when the repository contains a .dockerized_norlab directory, when the user mentions dna commands, or when code or tests must run inside the project container.
---

# DNA command line

DNA (Dockerized-NorLab project application) manages the Docker container of a project, called
the super project. The `dna` command is installed on the host and is run from the super project
root, the directory that contains `.dockerized_norlab/`.

## Rules

1. Run Python, tests and project tooling inside the container with `dna exec` or `dna run`.
   Never use the host interpreter: the host lacks the project dependencies (e.g., ROS2).
2. Run `dna` from the super project root.
3. Never run a command that opens an interactive shell; it blocks until a human types `exit`:
    - Start containers with `dna up --no-attach`. Plain `dna up` attaches to a shell.
    - `dna attach`, and `dna exec` or `dna run develop` without a command, are for humans only.
      Tell the user to run them instead.
4. `dna init`, `dna update` and the config scheme patch can ask for confirmation. See
   [references/troubleshooting.md](references/troubleshooting.md) before running them.

## Check the project

```bash
ls -d .dockerized_norlab    # present: the repository is a DNA project
dna version                 # DNA is installed on the host
dna project validate        # configuration is valid (slow: dry-runs every service)
dna project sanity          # required files and dependencies are present
dna project dotenv          # consolidated environment variables
```

If `.dockerized_norlab/` is missing, the repository is not initialized. `dna init` must run at
the root of a git repository and asks for confirmation, so ask the user to run it.

## Core workflow

```bash
dna build develop           # build the develop image (after a requirement change)
dna up --no-attach          # start the develop container in the background
dna exec -- <command>       # run a command in the running container
dna down                    # stop the container
```

Without a service argument, `dna build` builds every service; `dna up`, `dna exec` and
`dna attach` use `develop`.

## Run commands in the container

`dna exec [OPTIONS] [SERVICE] [--] COMMAND [ARGS...]` runs in the running container.

```bash
# Run a script
dna exec -- bash -c 'cd $DN_PROJECT_PATH/src && python your_script.py'

# Run the tests
dna exec -- bash -c 'cd $DN_PROJECT_PATH/src && python -m pytest --rootdir $DN_PROJECT_PATH/tests $DN_PROJECT_PATH/tests'

# Set the working directory and an environment variable
dna exec -w /tmp -e MY_VAR=1 -- pwd
```

- The container must be running. Otherwise `dna exec` fails with "service is not running": run
  `dna up --no-attach` first, or use `dna run`.
- Put options before the service and the command. The first unrecognized token starts the
  command.
- `-w` and `-e` take a space-separated value. `--workdir=/path` is read as the command and fails.
- Use single quotes around `bash -c '...'` so that `$DN_PROJECT_PATH` expands in the container.
- The exit code of the command is returned.
- ROS is already sourced in the container; do not source `/opt/ros/*/setup.bash`.

`dna run [OPTIONS] develop [--] COMMAND [ARGS...]` starts a new, uniquely named container, runs
the command and removes the container. It works whether or not the project container is up, and
is slower than `dna exec`.

```bash
dna run develop -- bash -c 'cd $DN_PROJECT_PATH/src && python -m pytest $DN_PROJECT_PATH/tests'
```

`-T` / `--no-TTY` disables pseudo-TTY allocation for `dna exec` and `dna run`. It is not required
when no terminal is attached: both commands were checked to run and return the command exit code
with and without it (Docker Compose v5). Add `-T` if the output contains terminal control
characters or if Docker reports "the input device is not a TTY".

## Configuration basics

Configuration lives in `.dockerized_norlab/configuration/`:

| File | Purpose |
|---|---|
| `.env.dna` | DNA and DN settings (container name, alias prefix, ...) |
| `.env` | Project environment variables |
| `.env.local` | Local overrides, not committed |
| `build_stage/shell.requirements-dna.bash` | Shell-installed dependencies |
| `build_stage/python.requirements-dna.txt` | Python dependencies |
| `build_stage/Dockerfile.project-core-user` | Custom Docker build steps |
| `entrypoints/` | Callback scripts run at container init and attach |

- After changing a requirement file or the Dockerfile:
  `dna build develop && dna down && dna up --no-attach`.
- After changing an entrypoint: `dna down && dna up --no-attach`.
- In `develop`, `src/` and `tests/` are mounted, so code edits are visible without a rebuild.

## References

Read the file that matches the task:

- [references/commands.md](references/commands.md): options of every `dna` command.
- [references/configuration.md](references/configuration.md): dotenv precedence, requirements,
  entrypoints, compose overrides, directory mount table.
- [references/build-modes.md](references/build-modes.md): `deploy`, `ci-tests` and `release`
  modes.
- [references/slurm-apptainer.md](references/slurm-apptainer.md): SLURM jobs and the Apptainer
  workflow for HPC servers.
- [references/remote-development.md](references/remote-development.md): running `dna` on a remote
  host through `ssh`.
- [references/offline-save-load.md](references/offline-save-load.md): `dna save` and `dna load`
  for hosts without internet.
- [references/troubleshooting.md](references/troubleshooting.md): prompts that block an agent,
  the config scheme patch, common failures.
