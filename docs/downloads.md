# Downloads

These packages are rebuilt automatically from `main` and published with this site, so they always match the documentation.

| Package | Contents | |
|---|---|---|
| **Windows (x64)** | ArduCopter SITL built for Windows, the Rust tools (`json_hover`, `gym_server`, `hitl_bridge`, `px4_hover`, `serve_web`), parameters, the browser build, Python tools and one-click `.bat` launchers. No WSL, no compiler. | [rust-sitl-windows-x64.zip](downloads/rust-sitl-windows-x64.zip) |
| **Browser** | the WebAssembly simulator as static files, plus a small server that sets the required headers | [rust-sitl-browser.zip](downloads/rust-sitl-browser.zip) |

Build details for this site: see [build info](downloads/BUILD.txt) (commit and date of the packages).

## Linux and macOS

Build from source (it takes a few minutes): [Getting started](getting-started.md). This gives you the fastest mode, with the firmware running inside the Rust process.

## Licence

GPLv3. The Windows package includes ArduPilot (GPLv3) built from the upstream source at a pinned commit plus the patches in `ardupilot/patches`, and Cygwin runtime DLLs (LGPLv3).
