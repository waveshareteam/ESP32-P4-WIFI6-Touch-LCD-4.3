# LCD diagnostics

[English](DIAGNOSTICS.md) | [简体中文](DIAGNOSTICS_ZH.md)

Use [Build](../.github/workflows/build.yml) for ordinary examples and the factory application. The separate [LCD diagnostics](../.github/workflows/diagnostics.yml) workflow checks the two recovery image hashes, revision profiles, audio paths, Wi-Fi logging, USB options and bundled libraries. It builds the alternate color, echo and minimal USB profiles on ESP-IDF changes.

Select `variants` for microphone echo, five RGB888 builds and minimal USB. Select `all` to include the 11 default builds for a total of 18 diagnostic packages.

From a clean checkout of that same branch and commit, use an authenticated GitHub CLI and Python 3.

```sh
sh .github/diagnostics/Flash-CI-Firmware.sh list
sh .github/diagnostics/Flash-CI-Firmware.sh preflight --artifact ARTIFACT_NAME
```

On Windows use `.github\diagnostics\Flash-CI-Firmware.cmd -List` and `-PreflightOnly -Artifact ARTIFACT_NAME`. The tool checks the newest run, exact commit, complete job and artifact set, archive paths, offsets and checksums. Preflight does not access a serial port. The optional `flash` command requires manual confirmation and applies to one diagnostic package. Never use it for [recovery images](../firmware/).

Keep the player’s bundled extractor libraries and the audio codec constraint below 2.6 for pre-Rev3 chips. The USB audio extension retains its own player and file APIs. See [board profiles](../examples/common/) for differences between the examples and factory firmware.
