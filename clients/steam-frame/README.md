# OXRSys client for the Steam Frame (native SteamOS)

A native arm64 SteamOS client: it runs inside SteamVR's OpenXR runtime on the Frame (no Android /
Lepton layer), decodes the OXRSys stream with the Frame's hardware decoder and shows it zero-copy.

```
OXRSys host (Mac) --UDP video/audio, discovery--> Session -> AccessUnitQueue -> DecodeThread (V4L2 iris)
                  <--tracking, keyframe requests--                                 |
                                                     FrameMailbox <---------------+
                                                          |
                                         XrApp + StreamRenderer (OpenXR, Vulkan, NV12 DMA-BUF import)
```

| Directory | What |
|---|---|
| `src/core` | Portable protocol logic (Linux + macOS): UDP reassembly with FEC, access-unit assembly, keyframe gating, render poses, handshake/tracking messages, the network session, thread handoffs |
| `src/decode` | V4L2 stateful decoder (H.264/H.265 -> NV12) behind a device seam |
| `src/app` | The headset app: OpenXR (`XR_KHR_vulkan_enable2`), Vulkan renderer, PipeWire audio |
| `tests` | Catch2 unit/property tests, a simulated V4L2 driver, a loopback fake host, libFuzzer targets, real-codec end-to-end tests |
| `packaging` | Launcher script and README shipped in the package |

## Build and test

CI (`.github/workflows/build-steam-frame-client.yml`, GitHub `ubuntu-24.04-arm`) builds and tests
everything and uploads the package `oxrsys-frame-steamos-arm64`. Locally (Linux or macOS, core only):

```sh
cmake -S clients/steam-frame -B build -DOXRF_BUILD_APP=OFF -DOXRF_SANITIZE=ON
cmake --build build && ./build/oxrf_tests
```

On Linux the V4L2 decoder tests are added automatically; `-DOXRF_TEST_FFMPEG=ON` with
`OXRF_TEST_STREAMS=<dir with stream.264/stream.265>` adds real x264/x265 end-to-end tests, and
`-DOXRF_BUILD_FUZZERS=ON` (clang) builds the fuzzers.

## What the tests cover

- **Reassembly**: every packet order, single loss per FEC group (including the short last packet),
  unrecoverable loss, duplicates, late/reordered packets, frame-index wrap-around, malformed and
  oversized headers, random bytes; property tests over thousands of random units.
- **End-to-end invariant** (real sockets, random loss): every access unit given to the decoder is
  byte-identical to a frame the host sent, and after any gap the next one is a keyframe.
- **Session**: discovery by unicast probe, handshake fields, mid-GOP join, loss gating, vanished
  frames, keyframe-request rate limiting, tracking from another thread (incl. during reconnects),
  timeouts, host re-announce, host disconnect, busy ports, garbage on every socket, audio validation.
- **Decoder** against a simulated stateful V4L2 driver that also flags misuse: format negotiation
  (compressed default -> NV12, NV12M), selection fallbacks, held buffers, resolution change with
  DMA-BUFs kept alive until released, error frames, stalls, ioctl failures, fd-leak checks,
  randomized operation sequences.
- **Real codecs**: x264/x265 streams through the whole receive path decode without errors, with and
  without packet loss.

## Receive-path bugs fixed relative to the Android client

The Android receiver keys a NAL unit on `frameIndex` alone, although the host sends every NAL of a
frame under one index. Consequences, all covered by regression tests here:

1. A larger NAL following an incomplete one of the same frame wrote past the buffers (heap overflow).
2. The packet whose arrival triggered FEC recovery of the previous unit was dropped.
3. FEC parity of one NAL could be applied to another.
4. A late/retransmitted packet of an older frame discarded the unit in progress.
5. `totalPackets` was unbounded (one datagram could force a ~90 MB allocation).

Found while testing this client: single-packet parameter sets share `(frameIndex, totalPackets)`,
so finished units are recognized by packet fingerprints; a keyframe missing a parameter set and a
silently vanished frame are both treated as loss.

## Known limits / to verify on hardware

- Video only over the network (UDP) transport: the host's USB/TCP mode listens on 127.0.0.1 only.
- Controller bindings use the Touch/Index/simple profiles (the Frame's runtime emulates Touch);
  the Frame's own controller profile is not bound yet.
- The host never resets its newest tracking timestamp across clients; if another headset with a
  larger clock connected first, tracking from the Frame may be ignored until the host restarts.
