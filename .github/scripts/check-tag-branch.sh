#!/usr/bin/env bash
# Purpose: verify that a release commit is contained in origin/prod/<customer_id>.
# Interface: check-tag-branch.sh <commit-sha> <customer_id>; run inside a clone whose
# origin branches are fetched. Exit 0 = contained, 1 = branch missing or not contained, 2 = usage.
set -u

if [ "$#" -ne 2 ]; then
  echo "usage: check-tag-branch.sh <commit-sha> <customer_id>" >&2
  exit 2
fi

readonly SHA="$1"
readonly ID="$2"
readonly REF="refs/remotes/origin/prod/${ID}"

if ! git rev-parse --verify --quiet "${REF}^{commit}" > /dev/null; then
  echo "branch origin/prod/${ID} does not exist" >&2
  exit 1
fi

if ! git merge-base --is-ancestor "$SHA" "$REF"; then
  echo "commit ${SHA} is not on origin/prod/${ID}" >&2
  exit 1
fi

echo "OK: commit ${SHA} is on origin/prod/${ID}"
exit 0
