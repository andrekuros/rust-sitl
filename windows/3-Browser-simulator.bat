@echo off
rem rust-sitl: ArduCopter + Rust physics compiled to WebAssembly, running inside your browser.
rem Nothing else to install. Use Chrome, Edge or Firefox.
cd /d "%~dp0"
echo  Starting the local web server (keep this window open)...
bin\serve_web.exe web-wasm --open
