# 8. A browser simulator for the classroom

**Goal:** give every student a working ArduCopter simulator with nothing to install, just a link.

## Try it

Open the [Live simulator](../simulator.md). The real ArduCopter firmware and the Rust physics are compiled together into one WebAssembly module and run in your browser tab at real time: boot, EKF convergence, arming and flight all happen locally. Nothing runs on a server.

Use **Take off (2 m)**, **Land**, the mode buttons (ALT_HOLD, LOITER) and the stick sliders, or switch the model (standard quad or the indoor 18650 quad) from the menu. The console under the 3D view shows the firmware's messages.

![ArduCopter running in the browser](../images/browser-wasm.png)

## Host it yourself

The browser package (from [Downloads](../downloads.md)) is a folder of static files. The module uses threads, so the page must be served with two headers:

```text
Cross-Origin-Opener-Policy: same-origin
Cross-Origin-Embedder-Policy: require-corp
```

The package includes a tiny server that sets them:

```bash
python3 serve_wasm.py .            # http://127.0.0.1:8000/
```

On Windows, `3-Browser-simulator.bat` does the same with `serve_web.exe`.

For a **lab or a course**, put the folder on any static host:

- **A university web server (nginx, Apache):** add the two headers to the folder's configuration.
- **GitHub Pages, or any host that can't set headers:** add [`coi-serviceworker`](https://github.com/gzuidhof/coi-serviceworker) to the page. A small service worker adds the headers on the student's side. This site does exactly that.

## Ideas for lessons

| Lesson | What students do |
|---|---|
| Flight modes | compare STABILIZE, ALT_HOLD and LOITER responses to the same stick input |
| Estimation | watch EKF convergence messages at boot; why does it wait for GPS? |
| Failsafes | let the indoor quad's 2S pack drain and see the battery failsafe trigger |
| Tuning | fly the same stick inputs on the standard and the indoor quad and compare how each responds |

For assignments that need logs or scripted flights, move to the desktop version ([Tutorial 2](02-scripted-flights.md)): same firmware, same physics.
