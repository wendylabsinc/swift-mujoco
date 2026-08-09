#!/usr/bin/env bash
# Fails when world.proto no longer matches its recorded hash.
#
# The Swift and Python stacks keep independent copies of this schema. The
# recorded hash is the same string in both repos, so a change on one side
# that is not mirrored on the other turns this red instead of surfacing
# later as a confusing FAILED_PRECONDITION on a device.
set -euo pipefail

PROTO="Protos/world/v1/world.proto"
RECORDED="Protos/world/v1/world.proto.sha256"

actual="$(shasum -a 256 "$PROTO" | awk '{print $1}')"
expected="$(tr -d '[:space:]' < "$RECORDED")"

if [ "$actual" != "$expected" ]; then
  echo "world.proto drift detected" >&2
  echo "  expected: $expected" >&2
  echo "  actual:   $actual" >&2
  echo "" >&2
  echo "If this change is intentional: bump SCHEMA_VERSION in world.proto," >&2
  echo "mirror the file into the other repo, and update BOTH .sha256 files" >&2
  echo "with: shasum -a 256 $PROTO | awk '{print \$1}' > $RECORDED" >&2
  exit 1
fi

echo "world.proto matches recorded hash ($expected)"
