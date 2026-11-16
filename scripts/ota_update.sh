#!/usr/bin/env bash
# =============================================================================
# OTA Update Script for AMR Workspace
# =============================================================================
# Checks for upstream updates, shows changelog, and optionally pulls + rebuilds.
#
# Usage:
#   ota_update.sh --check          # Check for updates only
#   ota_update.sh --apply          # Pull updates and rebuild (interactive)
#   ota_update.sh --apply --force  # Pull updates and rebuild (non-interactive)
#
# Exit codes:
#   0 = success / up-to-date
#   1 = error
#   2 = updates available (--check mode)
# =============================================================================

set -euo pipefail

# ---------------------------------------------------------------------------
# Configuration (edit these if needed)
# ---------------------------------------------------------------------------
WORKSPACE="/home/gyrotronics/amr_ws"
GIT_REMOTE="origin"
GIT_BRANCH="main"
ROS_DISTRO="jazzy"
LOG_DIR="${WORKSPACE}/log"
LOG_FILE="${LOG_DIR}/ota_update.log"
VERSION_FILE="${WORKSPACE}/VERSION"

# ---------------------------------------------------------------------------
# Colour helpers & emoji
# ---------------------------------------------------------------------------
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
BOLD='\033[1m'
NC='\033[0m' # No Colour

info()    { echo -e "${BLUE}ℹ️  ${NC}${*}"; }
success() { echo -e "${GREEN}✅ ${NC}${*}"; }
warn()    { echo -e "${YELLOW}⚠️  ${NC}${*}"; }
error()   { echo -e "${RED}❌ ${NC}${*}"; }
header()  { echo -e "\n${BOLD}${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}"; \
            echo -e "${BOLD}${CYAN}  $*${NC}"; \
            echo -e "${BOLD}${CYAN}━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━${NC}\n"; }

# ---------------------------------------------------------------------------
# Logging – tee everything to the log file
# ---------------------------------------------------------------------------
mkdir -p "${LOG_DIR}"
exec > >(tee -a "${LOG_FILE}") 2>&1
echo "" >> "${LOG_FILE}"
echo "===== OTA Update – $(date -Iseconds) =====" >> "${LOG_FILE}"

# ---------------------------------------------------------------------------
# Argument parsing
# ---------------------------------------------------------------------------
MODE=""
FORCE=false

for arg in "$@"; do
    case "${arg}" in
        --check)  MODE="check" ;;
        --apply)  MODE="apply" ;;
        --force)  FORCE=true ;;
        --help|-h)
            echo "Usage: $0 [--check | --apply] [--force]"
            echo ""
            echo "  --check   Check for updates and show changelog (exit 0=up-to-date, 2=updates available)"
            echo "  --apply   Pull updates and rebuild the workspace"
            echo "  --force   Skip interactive confirmation (for automated / web GUI use)"
            echo ""
            exit 0
            ;;
        *)
            error "Unknown argument: ${arg}"
            echo "Run '$0 --help' for usage."
            exit 1
            ;;
    esac
done

if [[ -z "${MODE}" ]]; then
    error "No mode specified. Use ${BOLD}--check${NC} or ${BOLD}--apply${NC}."
    echo "Run '$0 --help' for usage."
    exit 1
fi

# ---------------------------------------------------------------------------
# Pre-flight checks
# ---------------------------------------------------------------------------
header "🔄 AMR OTA Update"

# 1. Check workspace exists
if [[ ! -d "${WORKSPACE}" ]]; then
    error "Workspace directory not found: ${WORKSPACE}"
    exit 1
fi

cd "${WORKSPACE}"

# 2. Check git is initialised
if [[ ! -d ".git" ]]; then
    error "Git is not initialised in ${WORKSPACE}."
    echo ""
    info "To initialise this workspace with a remote repository:"
    echo "  cd ${WORKSPACE}"
    echo "  git init"
    echo "  git remote add ${GIT_REMOTE} <your-repo-url>"
    echo "  git fetch ${GIT_REMOTE}"
    echo "  git checkout -b ${GIT_BRANCH} ${GIT_REMOTE}/${GIT_BRANCH}"
    exit 1
fi

# 3. Verify remote exists
if ! git remote get-url "${GIT_REMOTE}" &>/dev/null; then
    error "Git remote '${GIT_REMOTE}' is not configured."
    info "Add it with:  git remote add ${GIT_REMOTE} <your-repo-url>"
    exit 1
fi

REMOTE_URL=$(git remote get-url "${GIT_REMOTE}")
info "Remote : ${BOLD}${GIT_REMOTE}${NC} → ${REMOTE_URL}"
info "Branch : ${BOLD}${GIT_BRANCH}${NC}"
echo ""

# ---------------------------------------------------------------------------
# Fetch latest state from remote
# ---------------------------------------------------------------------------
header "📡 Fetching Remote Updates"

if ! git fetch "${GIT_REMOTE}" "${GIT_BRANCH}" 2>&1; then
    error "Failed to fetch from ${GIT_REMOTE}. Check your network connection."
    info "Possible causes:"
    echo "  • No internet connectivity"
    echo "  • Remote URL is unreachable"
    echo "  • SSH key or credentials issue"
    exit 1
fi
success "Fetch completed successfully."

# ---------------------------------------------------------------------------
# Compare local vs remote
# ---------------------------------------------------------------------------
header "📊 Comparing Local vs Remote"

LOCAL_HEAD=$(git rev-parse HEAD 2>/dev/null || echo "unknown")
REMOTE_HEAD=$(git rev-parse "${GIT_REMOTE}/${GIT_BRANCH}" 2>/dev/null || echo "unknown")

LOCAL_SHORT=$(git rev-parse --short HEAD 2>/dev/null || echo "???")
REMOTE_SHORT=$(git rev-parse --short "${GIT_REMOTE}/${GIT_BRANCH}" 2>/dev/null || echo "???")

info "Local  HEAD : ${BOLD}${LOCAL_SHORT}${NC}"
info "Remote HEAD : ${BOLD}${REMOTE_SHORT}${NC}"
echo ""

if [[ "${LOCAL_HEAD}" == "${REMOTE_HEAD}" ]]; then
    success "Already up-to-date! 🎉"
    # Update VERSION file even in check mode so it stays consistent
    echo "${LOCAL_SHORT} $(date '+%Y-%m-%d %H:%M:%S')" > "${VERSION_FILE}"
    exit 0
fi

# Count commits behind
COMMITS_BEHIND=$(git rev-list --count HEAD.."${GIT_REMOTE}/${GIT_BRANCH}" 2>/dev/null || echo "?")
COMMITS_AHEAD=$(git rev-list --count "${GIT_REMOTE}/${GIT_BRANCH}"..HEAD 2>/dev/null || echo "?")

if [[ "${COMMITS_BEHIND}" != "0" ]]; then
    warn "You are ${BOLD}${COMMITS_BEHIND}${NC} commit(s) behind ${GIT_REMOTE}/${GIT_BRANCH}."
fi
if [[ "${COMMITS_AHEAD}" != "0" && "${COMMITS_AHEAD}" != "?" ]]; then
    warn "You are ${BOLD}${COMMITS_AHEAD}${NC} commit(s) ahead of ${GIT_REMOTE}/${GIT_BRANCH}."
fi
echo ""

# ---------------------------------------------------------------------------
# Show condensed changelog
# ---------------------------------------------------------------------------
header "📋 Changelog (new commits)"

if [[ "${COMMITS_BEHIND}" != "0" && "${COMMITS_BEHIND}" != "?" ]]; then
    git log --oneline --no-merges --graph --decorate \
        HEAD.."${GIT_REMOTE}/${GIT_BRANCH}" 2>/dev/null | head -40
    echo ""
    if [[ "${COMMITS_BEHIND}" -gt 40 ]] 2>/dev/null; then
        info "(showing 40 of ${COMMITS_BEHIND} commits)"
    fi
else
    info "No new commits to display."
fi
echo ""

# ---------------------------------------------------------------------------
# --check mode: stop here
# ---------------------------------------------------------------------------
if [[ "${MODE}" == "check" ]]; then
    if [[ "${COMMITS_BEHIND}" != "0" && "${COMMITS_BEHIND}" != "?" ]]; then
        info "Run '${BOLD}$0 --apply${NC}' to pull and rebuild."
        exit 2
    fi
    exit 0
fi

# ---------------------------------------------------------------------------
# --apply mode: pull and rebuild
# ---------------------------------------------------------------------------
header "🚀 Applying Updates"

# Interactive confirmation unless --force
if [[ "${FORCE}" != true ]]; then
    echo -e "${YELLOW}This will:${NC}"
    echo "  1. Stash any local changes"
    echo "  2. Pull ${COMMITS_BEHIND} commit(s) from ${GIT_REMOTE}/${GIT_BRANCH}"
    echo "  3. Rebuild all ROS 2 packages"
    echo ""
    read -r -p "Continue? [y/N] " response
    case "${response}" in
        [yY][eE][sS]|[yY]) ;;
        *)
            info "Aborted by user."
            exit 0
            ;;
    esac
    echo ""
fi

# --- Stash local changes ---
STASH_NEEDED=false
if [[ -n "$(git status --porcelain 2>/dev/null)" ]]; then
    STASH_NEEDED=true
    warn "Local changes detected – stashing them..."
    STASH_MSG="ota-update-autostash-$(date '+%Y%m%d-%H%M%S')"
    if ! git stash push -m "${STASH_MSG}" --include-untracked 2>&1; then
        error "Failed to stash local changes."
        exit 1
    fi
    success "Changes stashed as: ${STASH_MSG}"
    echo ""
fi

# --- Pull from remote ---
info "Pulling from ${GIT_REMOTE}/${GIT_BRANCH}..."
PULL_OUTPUT=""
if ! PULL_OUTPUT=$(git pull "${GIT_REMOTE}" "${GIT_BRANCH}" 2>&1); then
    error "Git pull failed!"
    echo "${PULL_OUTPUT}"
    echo ""
    # Attempt to recover
    if echo "${PULL_OUTPUT}" | grep -qi "conflict\|merge"; then
        warn "Merge conflict detected. Aborting merge..."
        git merge --abort 2>/dev/null || true
        if [[ "${STASH_NEEDED}" == true ]]; then
            info "Restoring stashed changes..."
            git stash pop 2>/dev/null || true
        fi
        error "Please resolve conflicts manually."
    fi
    exit 1
fi
echo "${PULL_OUTPUT}"
success "Pull completed successfully."
echo ""

# --- Rebuild ROS 2 packages ---
header "🔨 Rebuilding ROS 2 Packages"

# Source ROS 2 base setup
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ ! -f "${ROS_SETUP}" ]]; then
    error "ROS 2 ${ROS_DISTRO} setup not found at ${ROS_SETUP}"
    warn "Skipping build step. You may need to rebuild manually."
else
    info "Sourcing ROS 2 ${ROS_DISTRO}..."
    # shellcheck disable=SC1090
    source "${ROS_SETUP}"

    info "Running colcon build..."
    cd "${WORKSPACE}"

    BUILD_SUCCESS=true
    if ! colcon build --symlink-install 2>&1; then
        BUILD_SUCCESS=false
    fi

    if [[ "${BUILD_SUCCESS}" == true ]]; then
        success "Build completed successfully! 🎉"

        # Source the updated workspace
        if [[ -f "${WORKSPACE}/install/setup.bash" ]]; then
            info "Sourcing updated workspace..."
            # shellcheck disable=SC1091
            source "${WORKSPACE}/install/setup.bash"
            success "Workspace sourced."
        fi
    else
        error "Build failed! Check the output above for errors."
        warn "The code has been updated but the build is broken."
        warn "You may need to fix build errors and run:"
        echo "  cd ${WORKSPACE}"
        echo "  source /opt/ros/${ROS_DISTRO}/setup.bash"
        echo "  colcon build --symlink-install"
        # Don't exit – the pull was still successful, record the version
    fi
    echo ""
fi

# --- Restore stashed changes (advisory) ---
if [[ "${STASH_NEEDED}" == true ]]; then
    echo ""
    warn "You had local changes that were stashed before the update."
    info "To restore them, run: ${BOLD}git stash pop${NC}"
    info "Stash label: ${STASH_MSG}"
    echo ""
fi

# ---------------------------------------------------------------------------
# Write VERSION file
# ---------------------------------------------------------------------------
NEW_SHORT=$(git rev-parse --short HEAD 2>/dev/null || echo "???")
NEW_DATE=$(date '+%Y-%m-%d %H:%M:%S')
echo "${NEW_SHORT} ${NEW_DATE}" > "${VERSION_FILE}"
success "Version recorded: ${NEW_SHORT} @ ${NEW_DATE}"

# ---------------------------------------------------------------------------
# Final summary
# ---------------------------------------------------------------------------
header "📝 Summary"

info "Previous : ${LOCAL_SHORT}"
info "Current  : ${NEW_SHORT}"
info "Commits  : ${COMMITS_BEHIND} applied"
info "Version  : ${VERSION_FILE}"
info "Log      : ${LOG_FILE}"
echo ""

if [[ "${BUILD_SUCCESS:-true}" == true ]]; then
    success "OTA update complete! 🚀"
    echo ""
    info "💡 Restart any running ROS 2 nodes / services to pick up the changes:"
    echo "    sudo systemctl restart amr-bringup.service   # if using systemd"
    echo "    # or restart from the web dashboard"
    echo ""
    exit 0
else
    warn "OTA update pulled code but build failed. Fix and rebuild manually."
    exit 1
fi
