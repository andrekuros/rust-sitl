# Contributing

## Before you open a pull request

```bash
cd rust/ap-embed
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test                         # 33 tests, no ArduPilot needed
flake8 --max-line-length 127 ../../scripts ../../python
```

If you changed anything that runs against the firmware, also run the relevant flight test against a patched ArduPilot build ([Results](https://andrekuros.github.io/rust-sitl/results.html) lists the commands):
- `scripts/flight_test.py`
- `scripts/det_compare.py` on two scenario runs
- `scripts/px4_flight_test.py`

## Rules of thumb

- **Physics models** must stay free of floating-point exceptions: add new models to `tests/fpe_clean.rs`.
- **C ABI changes** are append-only:
  - bump `AP_EMBED_ABI_VERSION` in `include/ap_embed.h`;
  - mirror the change in `src/ffi.rs`;
  - `tests/abi_layout.rs` must pass;
  - keep the copy in `ardupilot/libraries/SITL/ap_embed.h` and the patch series in sync.
- **ArduPilot changes** go into `ardupilot/patches/`, one subsystem per commit (ArduPilot's convention), and each commit must build.
- **Report results honestly:** say what was measured, on what, and what wasn't tested (for example "not yet run on a physical board").

## Licence

By contributing you agree that your contribution is licensed under GPL-3.0-or-later.

## Documentation

The documentation site is built from `docs/` with [mdBook](https://rust-lang.github.io/mdBook/) and deployed to GitHub Pages on every push to `main` (`.github/workflows/site.yml`). Preview it locally:

```bash
cargo install mdbook --version 0.5.4 --locked
scripts/build_site.sh            # add a folder with the release zips to include downloads + simulator
python3 -m http.server -d site 8000
```

New pages must be listed in `docs/SUMMARY.md`. Pull example code into tutorials with `{{#include ../../path/to/file:anchor}}` and `ANCHOR:` / `ANCHOR_END:` comments in the source, so the docs never drift from code that is tested.
