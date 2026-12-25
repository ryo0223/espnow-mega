# Taste

## Workflow

- Expects the agent to perform privileged/environment steps (sudo, device permissions, flashing) itself rather than handing the user shell commands to run; when a password is needed, prompt for it instead of offloading the step. Confidence: 0.8
- When a server/viewer is started for them, expects it bound to all interfaces and reported with a non-localhost URL (LAN/Tailscale IP) they can open from another machine — not a localhost-only link. Confidence: 0.9
- Expects the device link to use automatic channel selection; pushed back when a leftover fixed channel in NVS was overriding auto and asked for auto to be restored. Confidence: 0.6
- Wants implementation work scoped to what will actually run on the ESP32 hardware targets of the project; rejects experimenting in host-only or other-architecture code (e.g. PC AVX2/NEON prototypes) that can't be deployed to the device even when the board is temporarily unavailable. Confidence: 0.65

## Code style

- Prefers capabilities be switchable at runtime (e.g. NVS-backed setting + console command) in one build, rather than requiring separate compile-time builds/flashes per mode. Confidence: 0.65

