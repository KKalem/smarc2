#!/usr/bin/env bash
# Register a self-hosted GitHub Actions runner on this host for
# smarc2-project/smarc2, labelled `self-hosted, smarc2, humble`, and
# run it as a systemd --user service (no root / passwordless sudo needed).
#
# One manual step is required first: this host's `gh` token cannot mint
# registration tokens (403, "Resource not accessible by personal access
# token"), so generate one in the GitHub UI:
#
#   Repo > Settings > Actions > Runners > Add self-hosted runner
#   > Linux / ARM / Docker, copy the --token value (valid ~1 hour).
#
# Then:
#   ./docker/local-ci/setup-runner.sh <token>        # or pipe it via stdin
#   RUNNER_TOKEN='<token>' ./docker/local-ci/setup-runner.sh
#
# Safe to re-run: re-downloads, re-configures (replaces the old runner
# registration), and restarts the service.
set -euo pipefail

REPO_URL="${REPO_URL:-https://github.com/smarc-project/smarc2}"
RUNNER_DIR="${RUNNER_DIR:-$HOME/actions-runner-smarc2}"
LABELS="self-hosted,smarc2,humble"
# Pinned so re-runs are reproducible; bump deliberately.
RUNNER_VERSION="${RUNNER_VERSION:-2.331.0}"
ARCH="$(uname -m)"
case "$ARCH" in
  aarch64) RUNNER_ARCH=arm64 ;;
  x86_64)  RUNNER_ARCH=x64 ;;
  *) echo "Unsupported architecture: $ARCH" >&2; exit 1 ;;
esac

TOKEN="${1:-${RUNNER_TOKEN:-}}"
if [ -z "$TOKEN" ]; then
  echo "No registration token given; pass it as an argument or RUNNER_TOKEN." >&2
  exit 1
fi
# A runner token must not be left in shell history / argv logs longer than
# necessary; wipe the variable after use below (it is only passed to
# config.sh once).

mkdir -p "$RUNNER_DIR"
cd "$RUNNER_DIR"

if [ ! -x ./bin/Runner.Listener ]; then
  echo "Downloading actions/runner $RUNNER_VERSION ($RUNNER_ARCH)..."
  curl -fsSL -o runner.tar.gz \
    "https://github.com/actions/runner/releases/download/v${RUNNER_VERSION}/actions-runner-linux-${RUNNER_ARCH}-${RUNNER_VERSION}.tar.gz"
  tar xzf runner.tar.gz
  rm -f runner.tar.gz
fi

# Remove any previous registration so re-running does not create duplicates.
./config.sh remove --token "$TOKEN" >/dev/null 2>&1 || true

./config.sh --url "$REPO_URL" --token "$TOKEN" --name "$(hostname)" \
  --labels "$LABELS" --unattended --runAsService=false
unset TOKEN

UNIT="$HOME/.config/systemd/user/smarc2-runner.service"
mkdir -p "$(dirname "$UNIT")"
cat > "$UNIT" <<EOF
[Unit]
Description=Self-hosted GitHub Actions runner for smarc2 (smarc2/humble)
After=network-online.target docker.service
Wants=network-online.target

[Service]
ExecStart=$RUNNER_DIR/run.sh
WorkingDirectory=$RUNNER_DIR
Restart=on-failure
RestartSec=10

[Install]
WantedBy=default.target
EOF

systemctl --user daemon-reload
systemctl --user enable --now smarc2-runner.service

echo
echo "Runner registered and starting. Check:"
echo "  systemctl --user status smarc2-runner.service"
echo "  tail -f $RUNNER_DIR/_diag/runner.log"
echo "The runner must show as online under Settings > Actions > Runners."
echo "Note: the --user service stops on logout unless lingering is enabled:"
echo "  sudo loginctl enable-linger \$USER   (one-time, needs your password)"
