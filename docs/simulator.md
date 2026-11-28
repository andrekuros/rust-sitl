# Live simulator

The real ArduCopter firmware and the Rust physics, compiled together to WebAssembly, running in your browser at real time. Nothing is installed and nothing runs on a server.

**[▶ Open the simulator](simulator/index.html)** (opens full page)

- Use a recent **Chrome, Edge or Firefox** on a desktop. Safari works on recent versions.
- The first load downloads about 3 MB and may reload once to enable WebAssembly threads (a service worker turns on cross-origin isolation, which GitHub Pages can't do with headers).
- Booting takes about 30 s of simulated time while the EKF converges; then arm and take off.
- Options in the address bar: `?model=1` for the indoor 18650 quad.

How it is built: [Browser (WebAssembly)](targets/browser.md). Hosting it for students: [Tutorial 8](tutorials/08-browser-classroom.md).
