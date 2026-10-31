#!/usr/bin/env bash
# Provisions the self-hosted GitHub Actions runner VM (Debian 13) that runs
# .github/workflows/ros.yml: clock, apt sources, Docker daemon and the job
# hooks of every runner registered on it, one per ~runner/actions-runner*
# directory (ADR-056, docs/reference/ci-runner.md).
#
# Idempotent: run it again after any change in this directory, as root, on
# the VM, while no job is running (it restarts Docker and the runner).
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
runner_user="${RUNNER_USER:-runner}"
runner_home="$(getent passwd "$runner_user" | cut -d: -f6)"
hooks_dir=/opt/galileo-ci

if [ "$(id -u)" -ne 0 ]; then
  echo "setup.sh must run as root" >&2
  exit 1
fi
runner_dirs=()
for dir in "$runner_home"/actions-runner*; do
  if [ -f "$dir/.runner" ]; then
    runner_dirs+=("$dir")
  fi
done
if [ "${#runner_dirs[@]}" -eq 0 ]; then
  echo "no configured runner in $runner_home/actions-runner*" >&2
  exit 1
fi

# One Docker apt source, the deb822 file of Docker's install guide: a second
# copy signed by another keyring makes apt refuse every source.
if [ -f /etc/apt/sources.list.d/docker.sources ]; then
  rm -f /etc/apt/sources.list.d/docker.list /etc/apt/keyrings/docker.gpg
fi
export DEBIAN_FRONTEND=noninteractive
apt-get update

# Runner tokens and TLS need a synchronised clock.
apt-get install -y --no-install-recommends systemd-timesyncd
systemctl enable --now systemd-timesyncd

# Nothing is emulated: arm64 is tested natively (ADR-056).
apt-get purge -y qemu-user-static qemu-user-binfmt qemu-user binfmt-support
apt-get autoremove -y

if ! cmp -s "$here/daemon.json" /etc/docker/daemon.json; then
  dockerd --validate --config-file "$here/daemon.json"
  install -m 0644 "$here/daemon.json" /etc/docker/daemon.json
  systemctl restart docker
fi

# Hooks owned by root, out of the jobs' reach.
install -d -m 0755 "$hooks_dir"
install -m 0755 "$here/job_started.sh" "$here/job_completed.sh" "$hooks_dir/"

for dir in "${runner_dirs[@]}"; do
  env_file="$dir/.env"
  touch "$env_file"
  sed -i '/^ACTIONS_RUNNER_HOOK_JOB_\(STARTED\|COMPLETED\)=/d' "$env_file"
  printf 'ACTIONS_RUNNER_HOOK_JOB_STARTED=%s\nACTIONS_RUNNER_HOOK_JOB_COMPLETED=%s\n' \
    "$hooks_dir/job_started.sh" "$hooks_dir/job_completed.sh" >> "$env_file"
  chown "$runner_user:" "$env_file"
done
systemctl restart 'actions.runner.*.service'

systemctl list-units --no-legend 'actions.runner.*.service'
