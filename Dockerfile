# Dockerfile
FROM swift:6.3-noble

# libcyclonedds-dev is unavailable via apt on arm64/jammy (Ubuntu 22.04) —
# confirmed 2026-08-08 against a real build: "E: Unable to locate package
# libcyclonedds-dev" after a clean apt-get update. Ubuntu 24.04 ("noble")
# does carry this dependency via apt, just under a renamed package
# (cyclonedds-dev, no "lib" prefix — confirmed via
# `docker run --rm --platform linux/arm64 ubuntu:24.04 apt-cache search
# cyclonedds`), so this avoids the multi-minute from-source build the
# jammy-based Dockerfile needed.
RUN apt-get update && apt-get install -y --no-install-recommends \
      cyclonedds-dev \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . /app/
RUN --mount=type=cache,target=/root/.swiftpm swift build -c release --product go2-network-bridge

# --wifi-peer was previously set to a hardcoded, ephemeral DHCP IP as a
# diagnostic workaround for a suspected WiFi-multicast-forwarding issue.
# The real root cause was a Critical bug in swift-ros2 (process-global
# CycloneDDS domain config -- see Package.swift's dependency comment and
# Go2NetworkBridgeInterfaceIsolationTests.swift): the wifi-side transport's
# interface pin was silently discarded, so it was never actually reaching
# WiFi at all, on multicast or unicast. Now that swift-ros2 is pinned to
# the fix, plain multicast on the pinned --wifi-interface works correctly
# and does not depend on a stale peer IP.
ENTRYPOINT ["/app/.build/release/go2-network-bridge", "--robot-interface", "enP8p1s0", "--wifi-interface", "wlx00c0cab5f14a"]
