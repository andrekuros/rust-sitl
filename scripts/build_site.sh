#!/usr/bin/env bash
# Build the documentation site into site/:
#   mdBook (docs/)  +  Rust API docs (site/api/)  +  downloads and the live
#   browser simulator, if a directory with the release packages is given.
#
#   scripts/build_site.sh [packages_dir]      # packages_dir holds rust-sitl-*.zip [+ BUILD.txt]
#   python3 -m http.server -d site 8000       # preview at http://127.0.0.1:8000/
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"
PKG=${1:-}

rm -rf site
mdbook build                                     # -> site/
(cd rust/ap-embed && cargo doc --no-deps --quiet)
mkdir -p site/api site/downloads site/simulator
cp -r rust/ap-embed/target/doc/. site/api/

if [ -n "$PKG" ] && [ -f "$PKG/rust-sitl-browser.zip" ]; then
  cp "$PKG"/rust-sitl-*.zip site/downloads/
  if [ -f "$PKG/BUILD.txt" ]; then cp "$PKG/BUILD.txt" site/downloads/; else echo "local build" > site/downloads/BUILD.txt; fi
  tmp=$(mktemp -d)
  unzip -q "$PKG/rust-sitl-browser.zip" -d "$tmp"
  cp -r "$tmp"/rust-sitl-browser/. site/simulator/
  rm -rf "$tmp" site/simulator/serve_wasm.py
  # Static hosts like GitHub Pages can't send COOP/COEP headers; this service
  # worker adds them on the visitor's side (the page reloads once).
  cp site-src/coi-serviceworker.min.js site-src/coi-serviceworker.LICENSE site/simulator/
  sed -i 's#<head>#<head>\n<script src="coi-serviceworker.min.js"></script>#' site/simulator/index.html
  grep -q coi-serviceworker site/simulator/index.html
else
  msg='The packages have not been built yet. They appear here after the "Release packages" workflow succeeds on main.'
  printf '%s\n' "$msg" > site/downloads/BUILD.txt
  printf '<!doctype html><meta charset="utf-8"><title>Simulator</title><p>%s</p>\n' "$msg" > site/simulator/index.html
fi
touch site/.nojekyll
echo "site built: $(du -sh site | cut -f1) in $ROOT/site"
