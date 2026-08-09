#!/usr/bin/env bash
# Regenerates Sources/WorldProtos from Protos/world/v1/world.proto.
#
# The output is checked in on purpose: building the package then needs no
# protoc, and the drift guard has real files to hash. Run this after any
# change to world.proto, and remember that a change to world.proto also means
# bumping SCHEMA_VERSION, mirroring the file into the Python repo, and
# updating both .sha256 files. See Scripts/check-proto-sha.sh.
#
# Requires: protoc, protoc-gen-swift, protoc-gen-grpc-swift-2
#   brew install protobuf swift-protobuf grpc-swift
set -euo pipefail

for tool in protoc protoc-gen-swift protoc-gen-grpc-swift-2; do
  command -v "$tool" >/dev/null || {
    echo "missing $tool — see the header of this script" >&2
    exit 1
  }
done

rm -rf Sources/WorldProtos/world
protoc --proto_path=Protos \
  --swift_out=Sources/WorldProtos --swift_opt=Visibility=Public \
  --grpc-swift-2_out=Sources/WorldProtos --grpc-swift-2_opt=Visibility=Public \
  Protos/world/v1/world.proto

echo "regenerated:"
find Sources/WorldProtos -name '*.swift' | sort
