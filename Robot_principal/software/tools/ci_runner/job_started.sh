#!/usr/bin/env bash
# Runner hook, before each job. A Gazebo acceptance fails on a loaded host
# (docs/project/status.md): no container of an earlier job may still run.
# The workflow labels its containers galileo.ci=<runner name>; one still
# there belongs to a job that was cancelled or killed before its own cleanup.
set -euo pipefail

# Two runners share the Docker daemon: only this runner's containers.
mapfile -t leftovers < <(docker ps -aq --filter "label=galileo.ci=${RUNNER_NAME:?}")
if [ "${#leftovers[@]}" -gt 0 ]; then
  echo "removing containers left by an earlier job: ${leftovers[*]}"
  docker rm -f "${leftovers[@]}"
fi
