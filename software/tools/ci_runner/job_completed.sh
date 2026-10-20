#!/usr/bin/env bash
# Runner hook, after each job, cancelled or timed out ones included: stop
# what the job left running, then drop what no job reuses. The tagged CI
# image and the build cache stay for the next build; the daemon's builder
# garbage collector bounds the cache (daemon.json).
set -euo pipefail

mapfile -t leftovers < <(docker ps -aq --filter label=galileo.ci)
if [ "${#leftovers[@]}" -gt 0 ]; then
  docker rm -f "${leftovers[@]}"
fi
# Images untagged by a rebuild of the CI image.
docker image prune -f
