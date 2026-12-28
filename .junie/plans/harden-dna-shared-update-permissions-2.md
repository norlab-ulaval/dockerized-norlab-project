---
sessionId: session-261223-153920-1wf5
---

# Requirements

### Overview & Goals
The previous change made every DNA update run with group-writable permissions. That is right for the shared TeamCity install but unsafe on single-user installs (for example macOS, where users share the `staff` group). This plan makes group sharing apply only to installs that are actually shared, and makes the repair hint accurate and safe to follow on any machine.

Your server repair (`chmod -R g+rwX`, setgid on directories, `core.sharedRepository group`) means the TeamCity install is detected as shared by both checks below, so its behaviour stays as it is now.

This version folds in the four review changes and the three smaller points; they are marked **(review)** below.

### Scope
**In scope**
- Turn on group sharing during an update only when the DNA install is shared.
- Stop forcing `umask 0002`; only lift the group restriction and keep the rest of the caller's umask.
- Keep an administrator's explicit `core.sharedRepository` value instead of overriding it with `group`. **(review)**
- Read the group for the repair hint from the DNA folder instead of hardcoding `norlabserveradmin`.
- Show the repair hint for real Git permission errors whatever their letter case, and not for SSH authentication errors. **(review)**
- Show the hint on the submodule failure path too. **(review)**
- Don't suggest group sharing commands in the hint on a non-shared install; point to the documentation instead. **(review)**
- Bats tests for all of the above, and a "Shared installation" section in `documentation/command/update.md`.

**Out of scope**
- A `flock` around the update for two agents updating at once.
- The shared `/tmp/.dna_last_update_check` timestamp file.
- Setting `UMask=0002` in the TeamCity agent systemd unit (a server change, still recommended and mentioned in the documentation).

### Functional Requirements
1. An install counts as shared when either is true:
   - `core.sharedRepository` is set in the DNA repository to a sharing value, meaning anything other than empty, `umask`, `false`, `no`, `off` or `0` (compared case-insensitively); **(review: `no` and `off` added)**
   - the `DNA_ROOT` directory is group-writable.
2. On a shared install, update Git commands run with the group bits removed from the current umask. The "other" bits are never loosened (`0022` becomes `0002`, `0027` becomes `0007`, `0077` becomes `0007`).
3. On a shared install, update Git commands run with `core.sharedRepository` set to the sharing value found in the DNA repository, or to `group` when none is set. The value is always passed, so the submodule repositories under `.git/modules/` get it too. **(review)**
4. On a non-shared install, update commands run with the caller's umask and Git config untouched.
5. The permission hint is printed for local filesystem permission errors, matched case-insensitively, including Git's `Unable to create '...index.lock': Permission denied`. **(review)**
6. The hint is not printed for SSH or remote authentication failures.
7. On a shared install, the hint prints the repair command with the numeric group ID that owns `DNA_ROOT`, and with the sharing value from requirement 3. **(review: numeric ID, so group names with spaces work)**
8. On a non-shared install, the hint prints no `chgrp`, `g+rwX` or `core.sharedRepository` commands. It asks to check that the current user owns `DNA_ROOT` and points to the "Shared installation" section of `documentation/command/update.md` for multi-user servers. **(review)**
9. A failing `git submodule sync` or `git submodule update` during the update also prints the hint. **(review)**
10. The hint is only printed, never executed.

# Technical Design

### Current Implementation
- `src/lib/core/utils/update_helper.bash`
  - `dna::update_run_with_shared_permissions` always sets `umask 0002` and injects `core.sharedRepository=group` through `GIT_CONFIG_COUNT/KEY/VALUE` in a subshell.
  - `dna::update_print_permission_hint` matches `insufficient permission|Permission denied|unable to create|failed to write object` case-sensitively and prints a command containing `chgrp -R norlabserveradmin`.
  - `dna::update_perform_update` calls the hint on the fetch and hard-reset failures, but not on the `git submodule sync/update` failure.
- `src/lib/commands/update.bash` calls the wrapper around `dna::update_fetch_remote_latest_version` and `dna::update_perform_update` (four call sites). No change is needed there.
- The `git` mocks in the two bats files are functions keyed on `$1` that fall through to real `git` for unknown subcommands. The mock DNA folder is not a Git repository.

### Key Decisions
- **Sharing is detected, not configured.** There is no new env variable; the install's own state (Git config or directory mode) decides. An admin who already made the install shared gets sharing, and nobody else does.
- **The repository's own sharing value wins over `group`.** The injected value overrides the repository config, so always injecting `group` would silently change an admin's `0660` or `all`, and would loosen `0640`. The wrapper passes the value it read, and uses `group` only when the install is shared by directory mode alone.
- **The value is always injected on a shared install, never skipped.** The submodule repositories under `.git/modules/` don't carry the setting (the server repair set only the top-level one), and Git passes the `GIT_CONFIG_*` variables down to submodule commands.
- **Clear all group bits of the umask (`& ~0070`), not only group-write.** Clearing only the write bit turns a `0077` umask into `0057`, which gives files the group can write but not read. The "other" bits stay untouched.
- **Use `ls -ldn` to read mode and group.** `stat` flags differ between GNU and BSD/macOS. `ls -ldn` gives the mode in field 1 and the numeric group ID in field 4 on both, and a numeric ID can't contain spaces. `chgrp` accepts a numeric ID.
- **The hint depends on the install type.** Advising a single-user install to become group-writable would recreate the risk through the output. The documentation link gives a multi-user admin a way forward without printing those commands.

### Proposed Changes
Code changes are in `src/lib/core/utils/update_helper.bash`.
- Add `dna::update_get_shared_repository_value`. It reads `git -C "${DNA_ROOT}" config --get core.sharedRepository 2>/dev/null`, treats any failure as empty, and prints the value only when it is a sharing value (requirement 1).
- Add `dna::update_is_shared_install`. It succeeds when the function above prints a value or when the mode string from `ls -ldn "${DNA_ROOT}"` has `w` in the group position.
- Change `dna::update_run_with_shared_permissions`:
  - not shared: run `"$@"` directly and return its status;
  - shared: in the existing subshell, compute the new umask from the current one, then export the Git config variables with the value from `dna::update_get_shared_repository_value`, defaulting to `group`.
- Change `dna::update_print_permission_hint`:
  - return without output when the text contains `Permission denied (publickey` or `Could not read from remote repository`;
  - match case-insensitively (lowercase the text with `tr`, which also works on macOS bash 3.2) against: `insufficient permission`, `failed to write object`, `unable to create .*permission denied`, `cannot (open|create|lock) .*permission denied`, `unable to unlink`;
  - shared install: print the existing command with the numeric group ID and the sharing value; if the group ID can't be read, print `<group>` as a placeholder;
  - non-shared install: print the ownership-check line and the documentation pointer.
- Change `dna::update_perform_update`: on the `git submodule sync/update` failure, call `dna::update_print_permission_hint` with the captured Git output, as the fetch and reset paths do. If that path doesn't capture output today, capture it into `git_output` and print it first.
- Add a "Shared installation" section to `documentation/command/update.md`:
  - how sharing is detected;
  - the one-time admin setup commands;
  - that submodule repositories are covered by the update itself;
  - the advice to run CI agents with `UMask=0002`;
  - one sentence stating that any member of the owning group can change code the other users run.

### Data Models / Contracts
| Function | Contract |
|---|---|
| `dna::update_get_shared_repository_value` | Reads `DNA_ROOT`; prints the repository's `core.sharedRepository` value if it enables sharing, otherwise prints nothing. Always returns 0. |
| `dna::update_is_shared_install` | Reads `DNA_ROOT`; returns 0 if the install is shared between users, 1 otherwise. |
| `dna::update_run_with_shared_permissions <command> [args...]` | Runs the command and returns its status; applies group sharing only when `dna::update_is_shared_install` succeeds. |
| `dna::update_print_permission_hint "<git output>"` | Prints remediation to stderr for local permission errors; always returns 0. |

Umask computation:
```bash
umask "$(printf '%04o' "$(( 8#$(umask) & ~8#0070 ))")"
```

### Risks
- **Bats `git` mocks.** `git -C ... config` falls through to real `git`, and the mock DNA folder is not a repository, so detection returns "not shared" in the existing tests. The tests that need a config value run `command git init` in the mock folder and set the value there.
- **Ubuntu user-private groups.** A personal install with umask `0002` has a group-writable `DNA_ROOT` and is detected as shared. This is harmless: the group contains only that user, and the resulting permissions match what their umask already gives.
- **Sharing removed by hand on the server.** If someone later removes both the group-write bit on `DNA_ROOT` and the Git config, the original failure returns. The hint's documentation pointer and the new section cover this.
- **Numeric group ID in the hint.** It is less readable than a name, but it is exact and safe to paste.

# Testing

### Validation Approach
Run the two bats files through `tests/run_bats_core_test_in_n2st.bash` (docker), as in the previous round, plus `bash -n` on the changed scripts. All existing tests (25 in `test_update.bats`, 14 in `test_update_helper.bats`) must still pass, apart from the two that are replaced below.

### Test Changes
All in `tests/tests_bats/test_update_helper.bats`. Tests that need a repository config run `command git init` in the mock DNA folder first.

**`dna::update_is_shared_install`**
- `DNA_ROOT` mode `755` and no config: returns 1.
- `DNA_ROOT` mode `775`: returns 0.
- mode `755` with config value `group`: returns 0.
- mode `755` with config value `umask`, `false`, `no`, `off` or `0`: returns 1.

**`dna::update_run_with_shared_permissions`**
- non-shared: umask unchanged inside the command and `GIT_CONFIG_COUNT` unset.
- shared by mode only, umask `0027`: inner umask `0007`, injected value `group`, outer umask restored. This replaces the current test that expects `0002` unconditionally.
- shared with config value `0660`: injected value is `0660`, not `group`.
- shared with an existing `GIT_CONFIG_COUNT=1`: the new key is added at index 1 and the count becomes 2.
- the wrapped command's exit status is returned in both modes.

**`dna::update_print_permission_hint`**
- shared: output contains `chgrp -R <numeric group ID of DNA_ROOT>` and does not contain `norlabserveradmin`. This replaces the current assertion.
- shared with config value `0660`: the printed `git config` command uses `0660`.
- non-shared: output contains no `chgrp`, `g+rwX` or `core.sharedRepository`, and contains `documentation/command/update.md`.
- `Unable to create '/opt/dna/.git/index.lock': Permission denied` (capital `U`): hint printed.
- `git@github.com: Permission denied (publickey).`: no output.
- unrelated error text: no output, status 0.

**`dna::update_perform_update`**
- submodule update failing with a permission error: the hint is printed and the function fails. A `DNA_TEST_SUBMODULE_FAIL` switch is added to the `git` mock, following the existing `DNA_TEST_FETCH_FAIL` and `DNA_TEST_RESET_FAIL` switches.

### Edge Cases
- `DNA_ROOT` path with spaces stays quoted in the hint through `printf %q`.
- A non-numeric `GIT_CONFIG_COUNT` is still treated as 0.
- `DNA_ROOT` that is not a Git repository: the config read fails quietly and only the directory mode decides.

# Delivery Steps

### ✓ Step 1: Apply group sharing only on shared installs
DNA update commands use group-writable permissions only when the install is detected as shared, keep the admin's own sharing value, and never loosen the "other" umask bits.

- Add `dna::update_get_shared_repository_value` to `src/lib/core/utils/update_helper.bash`; non-sharing values are empty, `umask`, `false`, `no`, `off` and `0`, compared case-insensitively.
- Add `dna::update_is_shared_install` (sharing value present, or group-writable `DNA_ROOT` read with `ls -ldn`).
- Change `dna::update_run_with_shared_permissions` to run the command untouched on non-shared installs.
- On shared installs, replace the forced `umask 0002` with the current umask minus its group bits.
- On shared installs, inject the repository's sharing value, or `group` when none is set; always inject so submodule repositories are covered.
- Add the detection and wrapper tests to `tests/tests_bats/test_update_helper.bats`, using `command git init` in the mock DNA folder where a config value is needed; replace the test that expects `0002` unconditionally.
- Run both bats files and confirm the existing tests still pass.

### ✓ Step 2: Make the permission hint portable and accurate
The repair hint appears for real local permission errors on every failing update path, names the real group of the DNA folder, and does not advise group sharing on single-user installs.

- In `dna::update_print_permission_hint`, match case-insensitively against the narrowed list of local filesystem errors, and skip SSH or remote authentication failures.
- Read the numeric group ID of `DNA_ROOT` with `ls -ldn` and remove the hardcoded `norlabserveradmin`; fall back to `<group>` if it can't be read.
- Print the repository's sharing value (default `group`) in the suggested `git config` command.
- On a non-shared install, print the ownership-check line and a pointer to the "Shared installation" section of `documentation/command/update.md` instead of the sharing commands.
- In `dna::update_perform_update`, call the hint on the `git submodule sync/update` failure, capturing the Git output if it isn't captured yet.
- Add a `DNA_TEST_SUBMODULE_FAIL` switch to the `git` mock and the hint tests (shared, custom value, non-shared, capital `Unable to create`, SSH error, unrelated error, submodule failure) in `tests/tests_bats/test_update_helper.bats`.
- Run both bats files and `bash -n` on the changed scripts.

### ✓ Step 3: Document shared installations
`documentation/command/update.md` explains how a multi-user DNA install works and how an administrator sets one up.

- Add a "Shared installation" section describing how sharing is detected (Git config value or group-writable DNA folder).
- Give the one-time admin setup commands and note that the update itself covers the submodule repositories.
- Recommend running CI agents with `UMask=0002` to guard against writes made outside DNA's update.
- State that any member of the owning group can change code the other users run.
- Check that the section title matches the pointer printed by the non-shared hint.