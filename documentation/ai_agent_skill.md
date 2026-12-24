# AI Agent Skill

Guide to installing and using the `dna` agent skill, which teaches AI coding agents how to use DNA in your project.

## Table of Contents

- [Overview](#overview)
- [What The Skill Provides](#what-the-skill-provides)
- [Quick Start](#quick-start)
- [Which Agent Reads Which Directory](#which-agent-reads-which-directory)
- [Installation Per Tool](#installation-per-tool)
- [Using The Skill](#using-the-skill)
- [Updating And Removing](#updating-and-removing)
- [Notes](#notes)
- [Troubleshooting](#troubleshooting)

## Overview

An agent skill is a directory holding a `SKILL.md` file and optional reference files. An AI coding agent reads the skill description at the start of a session and loads the rest only when a task calls for it.

DNA ships one skill, named `dna`. Without it, an agent working in a DNA project tends to run Python and tests with the host interpreter, where the project dependencies are missing, or to start commands that wait for keyboard input. With it, the agent knows to build and start the container and to run code inside it.

The skill is installed with the [`dna skills`](command/skills.md) command. It is optional: nothing in DNA depends on it.

## What The Skill Provides

The main file, `SKILL.md`, covers the everyday workflow:

- Checking that a repository is a DNA project and that its configuration is valid
- `dna build`, `dna up`, `dna down`, `dna exec` and `dna run`
- The rule that Python, tests and project tooling run inside the container, never on the host
- The rules for running without a terminal: `dna up --no-attach`, and leaving `dna attach` to you
- The `dna exec` argument rules: options before the command, `-w` and `-e` with a space-separated value, a running container required
- Configuration basics: dotenv files, requirement files, entrypoints, and when to rebuild or restart

Reference files are loaded by the agent only when the task needs them:

| Reference | Topic |
|-----------|-------|
| `commands.md` | Options of every `dna` command |
| `configuration.md` | Dotenv precedence, requirements, entrypoints, compose overrides, directory mount table |
| `build-modes.md` | Deploy, ci-tests and release modes |
| `slurm-apptainer.md` | SLURM jobs and the Apptainer workflow for HPC servers |
| `remote-development.md` | Running `dna` on a remote host through `ssh` |
| `offline-save-load.md` | `dna save` and `dna load` for hosts without internet |
| `troubleshooting.md` | Prompts that block an agent, the configuration scheme patch, common failures |

## Quick Start

```bash
# From the root of your project repository
cd /path/to/your/project
dna skills

# Share the skill with your team
git add .agents/skills/dna
git commit -m "build: add dna agent skill"
```

This installs the skill in `.agents/skills/dna/`, the project skills directory read by both Junie and Air in JetBrains IDEs. Start a new agent session to use it.

## Which Agent Reads Which Directory

| Install target | Command | Junie (CLI, in Air, in IDEs) | Air in JetBrains IDEs, other agents | Claude Agent |
|----------------|---------|------------------------------|-------------------------------------|--------------|
| `repo` + `agents` | `dna skills` | Yes, in a trusted project | Yes, it is the shared project skills directory | In Air in JetBrains IDEs only, through the shared directory |
| `repo` + `claude` | `dna skills --destination=claude` | No, Junie only offers to import it | Claude Agent only | Yes |
| `repo` + `junie` | `dna skills --destination=junie` | Yes | Not listed | No |
| `global` + `agents` | `dna skills --install-level=global` | Yes | Not scanned by default; can be added in `Manage Skill Directories` | Not listed |
| `global` + `claude` | `dna skills --install-level=global --destination=claude` | No | Scanned by default, Claude Agent only | Yes, also outside the IDE |
| `global` + `junie` | `dna skills --install-level=global --destination=junie` | Yes | Not listed | No |

The default, `repo` + `agents`, is the one target read by both Junie and Air in JetBrains IDEs, and it can be committed with the project.

## Installation Per Tool

### Junie (CLI, In Air And In IDEs)

```bash
dna skills
```

- Junie reads `.agents/skills/` in a trusted project.
- To keep the skill for Junie only, use `dna skills --destination=junie`, which installs in `.junie/skills/dna/`.
- A project skill in `.junie/skills/dna` takes precedence over a user skill of the same name in `~/.junie/skills/dna`.

### Air In JetBrains IDEs

```bash
dna skills
```

- The skill appears as a project skill on the `AI | Skills` settings page.
- A newly installed skill applies to the next session.

### Claude Code

```bash
dna skills --destination=claude
```

- Outside JetBrains tools, Claude Code reads `.claude/skills/`, not `.agents/skills/`.
- For all your projects, use `dna skills --install-level=global --destination=claude`.

### Other Agents And Tools

For an agent or a tool whose skills directory is not one of the presets, give the directory path:

```bash
dna skills --destination=/path/to/the/tool/skills
```

The skill is installed in `/path/to/the/tool/skills/dna/`. This is also the route for the standalone Air desktop app, whose skills directories are not covered by a preset yet; dedicated support is a future improvement.

The per-IDE skill storage of JetBrains IDEs is managed from the `AI | Skills` settings page and is not a `dna skills` target.

## Using The Skill

### Automatic Selection

Agents select the skill by themselves when the task matches its description: the repository contains a `.dockerized_norlab/` directory, you mention `dna` commands, or code or tests must run in the project container. No action is needed beyond installing it.

### In Junie

| Action | Command |
|--------|---------|
| List the skills and re-scan the skill directories | `/skills` |
| Enable or disable the skill | `/skills dna enable`, `/skills dna disable` |
| Invoke the skill explicitly | `/dna` |
| Mention the skill in a prompt | `$dna` |

### In Air In JetBrains IDEs

- The skill is picked automatically when its description matches the request.
- It can be attached to a request by hand.
- It is managed on the `AI | Skills` settings page.

### Optional Pointer In AGENTS.md

Guidelines such as `AGENTS.md` are sent with every prompt, while a skill is loaded on demand. If you want to make sure the agent thinks of the skill, add a single line to your project `AGENTS.md`, and nothing more:

```markdown
This is a DNA project: use the `dna` skill to build, start and run code in the project container.
```

## Updating And Removing

### Updating

Run the same `dna skills` command again, e.g., after a DNA update. The installed skill is replaced in place and takes effect in the next agent session. At `repo` level, commit the change.

The installed copy is overwritten on update, so don't edit it. To change the skill, edit its source in the DNA repository (`src/lib/skills/dna/`).

### Removing

There is no uninstall command. Delete the installed `dna` skill directory:

```bash
rm -r .agents/skills/dna
```

## Notes

### Prefer The Repo Level

The `repo` level is recommended: the skill is versioned with the project, your teammates get it, and it is the level read by Air in JetBrains IDEs. For a `global` install, prefer `--destination=claude` or `--destination=junie` according to your agent, since `~/.agents/skills` is not scanned by Air in JetBrains IDEs unless you add it in `Manage Skill Directories`.

### Docker Build Context

The deploy, ci-tests and slurm images copy the whole repository. A skill installed at `repo` level ends up in those images unless its directory is listed in the repository `.dockerignore` file. The file created by `dna init` excludes `/.junie/` but not `.agents/` or `.claude/`. Add the entry that matches your destination:

```
/.agents/
/.claude/
```

`dna skills` prints a hint when a `.dockerignore` file exists and lacks the entry.

### Configuration Scheme Patch Prompt

Like every `dna` command executed in a DNA project, `dna skills` first checks the project configuration scheme version. If the project is outdated, DNA asks `[y/N/a]` for each missing resource before installing the skill. See [Configuration Scheme Patching](project_initialization_and_configuration.md#configuration-scheme-patching).

The skill tells agents about this prompt too: an agent that meets it reports it to you instead of answering.

### Slash Command Name Clash In Junie

An enabled skill becomes the `/dna` slash command in Junie. A custom command stored in `.junie/commands/dna.md` would compete with it; rename one of the two.

## Troubleshooting

### The Agent Does Not See The Skill

**Solutions**:
1. **Start a new session**: skills are loaded at the start of a session. In Junie, `/skills` re-scans the skill directories.
2. **Check the directory**: compare the install path printed by `dna skills` with the [table above](#which-agent-reads-which-directory).
3. **Trust the project**: Junie reads `.agents/skills/` only in a trusted project.
4. **Check that the skill is enabled**: `/skills` in Junie, the `AI | Skills` settings page in JetBrains IDEs.

### Claude Code Does Not See The Skill

**Cause**: The default destination is `.agents/skills/`, which Claude Code does not read outside JetBrains tools.

**Solution**:
```bash
dna skills --destination=claude
```

### The Agent Still Uses The Host Python

**Solutions**:
1. **Check that the skill is loaded**: ask the agent which skills it has, or invoke it explicitly with `/dna` in Junie.
2. **Add the pointer** described in [Optional Pointer In AGENTS.md](#optional-pointer-in-agentsmd).

### The Skill Is Outdated

**Cause**: The installed copy is a snapshot taken when `dna skills` was executed.

**Solution**: Run `dna skills` again and commit the result.

## See Also

- [dna skills](command/skills.md) - Command reference
- [Command Reference](dna.md) - All `dna` commands
- [Project Initialization & Configuration](project_initialization_and_configuration.md) - Project setup and configuration
- [IDE Integration](ide_integration.md) - Development environment setup

## Navigation

- [← Back to Main README](../README.md)
- [Command Reference](dna.md)
- [Installation Guide](install.md)
- [IDE Integration](ide_integration.md)
