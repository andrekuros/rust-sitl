# Contributing

## Before you open a pull request

```bash
cd rust/ap-embed
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test                         # 33 tests, no ArduPilot needed
flake8 --max-line-length 127 ../../scripts ../../python
```

If you changed anything that runs against the firmware, also run the relevant flight test against a patched ArduPilot build ([docs/results.md](docs/results.md) lists the commands):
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
