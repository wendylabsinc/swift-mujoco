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
RUN swift build -c release --product go2-network-bridge

# --wifi-peer is a temporary diagnostic value (this Mac's current WiFi IP,
# 192.168.0.215) to test whether unicast discovery resolves a suspected
# WiFi-multicast-forwarding issue. Not a permanent config -- DHCP-assigned
# IPs change; revert to multicast (no --wifi-peer) once resolved for real.
# --wifi-interface pins CycloneDDS to woof.local's actual WiFi interface
# (wlx00c0cab5f14a) rather than letting it auto-select -- the same class of
# bug found on the receiving side (this Mac has several active virtual/
# bridge interfaces beyond the real one; woof.local's container may have an
# analogous issue with its own interface auto-selection).
ENTRYPOINT ["/app/.build/release/go2-network-bridge", "--robot-interface", "enP8p1s0", "--wifi-peer", "192.168.0.215", "--wifi-interface", "wlx00c0cab5f14a"]
