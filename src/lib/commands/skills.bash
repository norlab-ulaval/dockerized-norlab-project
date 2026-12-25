#!/bin/bash
# lib/commands/skills.bash
#
# Permanent DNA command. Introduced by step 2 of the Add DNA Agent Skill `.junie` plan
# (`add-dna-agent-skill.md`).
# Install the 'dna' agent skill shipped in lib/skills/dna/ where AI coding agents look for skills.

DOCUMENTATION_BUFFER_SKILLS=$( cat <<'EOF'
# =================================================================================================
# Install the DNA agent skill for AI coding agents
#
# Usage:
#   $ dna skills [OPTIONS]
#
# Options:
#   --install-level=<level>   Where to install: 'repo' (cwd repository) or 'global' (home directory)
#                             (default: repo)
#   --destination=<dest>      Preset skill directory 'agents', 'claude' or 'junie', or a path to
#                             a skills directory (installed as <path>/dna/). A path must contain
#                             a '/' and cannot be combined with --install-level
#                             (default: agents)
#   --help, -h                Show this help message
#
# Install path:
#   repo level                ./.<dest>/skills/dna/   (must be executed at a git repository root)
#   global level              ~/.<dest>/skills/dna/
#   path destination          <path>/dna/
#
# Notes:
#   - Running the command again updates the installed skill in place.
#   - The installed copy is overwritten on update, don't edit it.
#   - Files are not staged in git, commit the installed skill to share it with your team.
#
# =================================================================================================
EOF
)

# ::::Pre-condition::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::
dna_error_prefix="\033[1;31m[dna error]\033[0m"
test -n "$( declare -f dna::import_lib_and_dependencies )" || { echo -e "${dna_error_prefix} The DNA lib is not loaded!" 1>&2 && exit 1; }
test -n "$( declare -f n2st::print_msg )" || { echo -e "${dna_error_prefix} The N2ST lib is not loaded!" 1>&2 && exit 1; }
test -d "${DNA_ROOT:?err}" || { echo -e "${dna_error_prefix} library load error!" 1>&2 && exit 1; }
test -d "${DNA_LIB_PATH:?err}" || { echo -e "${dna_error_prefix} library load error!" 1>&2 && exit 1; }


# ::::Command functions::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::::
function dna::skills_command() {
    local install_level="repo" # options: 'repo' or 'global'
    local destination="agents" # options: 'agents', 'claude', 'junie' or a path to a skills directory
    local install_level_given=false

    # ....cli......................................................................................
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --help|-h)
                dna::command_help_menu "${DOCUMENTATION_BUFFER_SKILLS:?err}"
                exit 0
                ;;
            --install-level=*)
                install_level="${1#*=}"
                install_level_given=true
                shift
                ;;
            --install-level)
                if [[ $# -lt 2 ]]; then
                    n2st::print_msg_error "The ${MSG_DIMMED_FORMAT}--install-level${MSG_END_FORMAT} option requires a value: 'repo' or 'global'."
                    return 1
                fi
                install_level="$2"
                install_level_given=true
                shift
                shift
                ;;
            --destination=*)
                destination="${1#*=}"
                shift
                ;;
            --destination)
                if [[ $# -lt 2 ]]; then
                    n2st::print_msg_error "The ${MSG_DIMMED_FORMAT}--destination${MSG_END_FORMAT} option requires a value: 'agents', 'claude', 'junie' or a path to a skills directory."
                    return 1
                fi
                destination="$2"
                shift
                shift
                ;;
            *)
                dna::unknown_option_msg "skills" "$*"
                return 1
                ;;
        esac
    done

    # ....Validate install level...................................................................
    case "${install_level}" in
        repo|global)
            ;;
        *)
            n2st::print_msg_error "Invalid ${MSG_DIMMED_FORMAT}--install-level${MSG_END_FORMAT} value '${install_level}'. Expected 'repo' or 'global'."
            return 1
            ;;
    esac

    # ....Resolve install path.....................................................................
    local skill_source="${DNA_LIB_PATH:?err}/skills/dna"
    local base_path=""
    local skill_target=""
    case "${destination}" in
        agents|claude|junie)
            # Preset skill directory, placed according to the install level
            if [[ "${install_level}" == "repo" ]]; then
                if [[ ! -e ".git" ]]; then
                    n2st::print_msg_error "Cwd is not at repository root. Installing the skill at 'repo' level requires being executed at a git repository root.\nUse ${MSG_DIMMED_FORMAT}--install-level=global${MSG_END_FORMAT} or ${MSG_DIMMED_FORMAT}--destination=<path>${MSG_END_FORMAT} to install it elsewhere."
                    return 1
                fi
                base_path="$(pwd)"
            else
                base_path="${HOME:?err}"
            fi
            skill_target="${base_path}/.${destination}/skills/dna"
            ;;
        */*|.|..|"~")
            # Path to a skills directory
            if [[ "${install_level_given}" == true ]]; then
                n2st::print_msg_error "The ${MSG_DIMMED_FORMAT}--install-level${MSG_END_FORMAT} option only applies to the 'agents', 'claude' and 'junie' destinations. It can't be combined with a ${MSG_DIMMED_FORMAT}--destination${MSG_END_FORMAT} path."
                return 1
            fi
            # The shell does not expand the tilde in '--destination=~/dir'
            case "${destination}" in
                "~"|"~/"*)
                    destination="${HOME:?err}${destination:1}"
                    ;;
            esac
            if [[ "${destination}" != /* ]]; then
                destination="$(pwd)/${destination}"
            fi
            install_level="custom"
            skill_target="${destination%/}/dna"
            ;;
        *)
            # Empty value, or a bare word that is not a preset
            n2st::print_msg_error "Invalid ${MSG_DIMMED_FORMAT}--destination${MSG_END_FORMAT} value '${destination}'. Expected 'agents', 'claude', 'junie' or a path to a skills directory.\nA path must contain a '/', e.g., ${MSG_DIMMED_FORMAT}--destination=./${destination:-skills}${MSG_END_FORMAT}"
            return 1
            ;;
    esac

    # ....Pre-install checks.......................................................................
    if [[ ! -d "${skill_source}" ]]; then
        n2st::print_msg_error "The DNA skill source directory is unreachable at ${MSG_DIMMED_FORMAT}${skill_source}${MSG_END_FORMAT}"
        return 1
    fi

    # Keep 'rsync --delete' inside the skill directory
    if [[ -L "${skill_target}" ]]; then
        n2st::print_msg_error "The install path ${MSG_DIMMED_FORMAT}${skill_target}${MSG_END_FORMAT} is a symlink. Refusing to install, remove the symlink first."
        return 1
    fi

    # ....Install..................................................................................
    mkdir -p "${skill_target}" || return 1
    # Resolve the install path for display, e.g., './custom/skills' or '..'
    skill_target="$(cd "${skill_target}" && pwd)" || return 1

    # Note: not using dna::portable_copy on purpose, it leave '.old' backup files and stage in git
    rsync --recursive --delete "${skill_source}/" "${skill_target}/" || return 1

    if [[ "${install_level}" == "repo" ]]; then
        # Only the dna skill directory, never its parents
        dna::validate_file_ownership_and_permissions "${skill_target}" "${base_path}" || return 1
    fi

    # ....Report...................................................................................
    n2st::print_msg_done "DNA agent skill installed in ${MSG_DIMMED_FORMAT}${skill_target}${MSG_END_FORMAT}"

    if [[ "${install_level}" == "repo" ]]; then
        n2st::print_msg "Commit ${MSG_DIMMED_FORMAT}.${destination}/skills/dna/${MSG_END_FORMAT} so that your teammates and their AI agents get the skill."

        if [[ -f ".dockerignore" ]] && ! grep --quiet --extended-regexp "^(\*\*/|/)?\.${destination}(/|/\*|/\*\*)?[[:space:]]*$" ".dockerignore"; then
            n2st::print_msg "Consider adding ${MSG_DIMMED_FORMAT}/.${destination}/${MSG_END_FORMAT} to your ${MSG_DIMMED_FORMAT}.dockerignore${MSG_END_FORMAT} file to keep the skill out of the deploy, ci-tests and slurm images."
        fi
    fi

    return 0
}
