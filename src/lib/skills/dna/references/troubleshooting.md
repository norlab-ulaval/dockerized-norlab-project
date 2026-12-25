# Troubleshooting

## Prompts that block an agent

An agent has no terminal to type in. These commands wait for input:

| Command | Prompt | What to do |
|---|---|---|
| `dna up` without `--no-attach` | Interactive shell | Use `dna up --no-attach` |
| `dna attach` | Interactive shell | Ask the user to run it |
| `dna exec` or `dna run develop` without a command | Interactive shell | Always give a command |
| `dna init` | `Execute? [y/N]` | Ask the user to run it |
| `dna update` | `[y/N]` when an update is available | Ask the user; `--yes` skips the prompt |
| Any `dna` command in a project with an outdated config scheme | `[y/N/a]` per missing resource | See the next section |

If a `dna` command produces no output for a long time, suspect a prompt before retrying.

## Config scheme patch prompt

Every `dna` command except `help`, `version` and `update`, run in a directory that contains
`.dockerized_norlab/`, compares the project `DNA_CONFIG_SCHEME_VERSION` (in
`.dockerized_norlab/.env.<project-name>`) with the version DNA expects. When the project is
older, DNA prints

```text
Super project configuration scheme (v<N>) is outdated (target v<M>).
```

and, for each missing file, directory or content update, asks `[y/N/a]`: `y` adds it, `N` skips
it, `a` accepts all remaining ones.

- The patch changes tracked files of the project. Do not answer for the user. Report the message
  and ask the user to run `dna project sanity` in a terminal and answer the prompts.
- Check without triggering the patch:

    ```bash
    dna version --config-scheme                       # version DNA expects
    grep DNA_CONFIG_SCHEME_VERSION .dockerized_norlab/.env.*
    ```

## Common failures

| Symptom | Cause and fix |
|---|---|
| `dna: command not found` | DNA is not installed on this host, or the shell was not restarted after installation. Report it to the user |
| "service is not running" on `dna exec` | Start the container with `dna up --no-attach`, or use `dna run` |
| `exec: --: invalid option` | An option was written `--workdir=/path` or `--env=X=1`. Use `-w /path` and `-e X=1` |
| "Service is either unknown or not specified" on `dna run` | `dna run` needs a service: `dna run develop -- <command>` |
| "Only one SERVICE can be specified" | The command itself starts with `develop` or `deploy`. Put `--` before the command |
| Environment variable missing in the container | Check precedence and syntax (no spaces around `=`) with `dna project dotenv`, then restart the container |
| New dependency missing in the container | Requirement files are applied at build time: `dna build develop && dna down && dna up --no-attach` |
| Port already in use | Set `DN_SSH_SERVER_PORT` or `DN_GDB_SERVER_PORT` in `.dockerized_norlab/configuration/.env.local` |
| Files created in the container have the wrong owner | `DN_PROJECT_USER` must match the host user: compare `id -un` with `dna project dotenv \| grep -e DN_PROJECT_USER -e DN_PROJECT_UID -e DN_PROJECT_GID` |
| Build fails on a dependency | Check connectivity, package names in the requirement files, and the base image |
| "Be advised, you are currently offline, skipping auto-update" | Informational. See [offline-save-load.md](offline-save-load.md) |
| Code change not visible in the container | Only `develop` mounts `src/` and `tests/`; other modes need a rebuild |

## Diagnose

```bash
dna version --all           # DNA version, config scheme, host architecture
dna project sanity          # required files and dependencies
dna project validate        # dry-run of every service
dna project dotenv          # consolidated environment
dna config dev              # merged compose configuration of the develop mode
docker ps                   # running containers
```
