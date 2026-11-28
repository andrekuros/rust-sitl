//! Static file server for the browser build, with the headers WebAssembly
//! threads need (COOP: same-origin, COEP: require-corp). No dependencies, so
//! it ships as a single Windows/Linux/macOS executable next to the web files.
//!
//!   serve_web [dir=web-wasm] [--port 8000] [--open]
use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Component, Path, PathBuf};

fn content_type(p: &Path) -> &'static str {
    match p.extension().and_then(|e| e.to_str()).unwrap_or("") {
        "html" => "text/html; charset=utf-8",
        "js" | "mjs" => "text/javascript",
        "wasm" => "application/wasm",
        "css" => "text/css",
        "png" => "image/png",
        "svg" => "image/svg+xml",
        "json" => "application/json",
        _ => "text/plain; charset=utf-8",
    }
}

/// Map a request path to a file under `root`, refusing `..` escapes.
fn resolve(root: &Path, url_path: &str) -> Option<PathBuf> {
    let path = url_path.split(['?', '#']).next().unwrap_or("/");
    let mut out = root.to_path_buf();
    for c in Path::new(path.trim_start_matches('/')).components() {
        match c {
            Component::Normal(s) => out.push(s),
            Component::CurDir => {}
            _ => return None,
        }
    }
    if out.is_dir() {
        out.push("index.html");
    }
    Some(out)
}

fn handle(mut c: TcpStream, root: &Path) -> std::io::Result<()> {
    let mut line = String::new();
    BufReader::new(c.try_clone()?).read_line(&mut line)?;
    let path = line.split_whitespace().nth(1).unwrap_or("/");
    let isolation = "Cross-Origin-Opener-Policy: same-origin\r\nCross-Origin-Embedder-Policy: require-corp\r\nCache-Control: no-cache\r\n";
    match resolve(root, path).and_then(|p| std::fs::read(&p).ok().map(|b| (p, b))) {
        Some((p, body)) => {
            let hdr = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: {}\r\nContent-Length: {}\r\n{isolation}Connection: close\r\n\r\n",
                content_type(&p),
                body.len()
            );
            c.write_all(hdr.as_bytes())?;
            c.write_all(&body)
        }
        None => {
            c.write_all(b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
        }
    }
}

fn open_browser(url: &str) {
    #[cfg(windows)]
    let r = std::process::Command::new("cmd")
        .args(["/C", "start", "", url])
        .spawn();
    #[cfg(target_os = "macos")]
    let r = std::process::Command::new("open").arg(url).spawn();
    #[cfg(all(unix, not(target_os = "macos")))]
    let r = std::process::Command::new("xdg-open").arg(url).spawn();
    if r.is_err() {
        eprintln!("open {url} in Chrome, Edge or Firefox");
    }
}

fn main() -> std::io::Result<()> {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let open = args.iter().any(|a| a == "--open");
    args.retain(|a| a != "--open");
    let port = match args.iter().position(|a| a == "--port") {
        Some(i) => {
            let p = args.get(i + 1).cloned().unwrap_or_default();
            args.drain(i..(i + 2).min(args.len()));
            p
        }
        None => "8000".into(),
    };
    let root = PathBuf::from(args.first().cloned().unwrap_or_else(|| "web-wasm".into()));
    if !root.join("index.html").exists() {
        eprintln!("serve_web: {} has no index.html", root.display());
        std::process::exit(2);
    }
    let addr = format!("127.0.0.1:{port}");
    let l = TcpListener::bind(&addr)?;
    let url = format!("http://{addr}/");
    eprintln!(
        "serving {} on {url} (cross-origin isolated); Ctrl+C to stop",
        root.display()
    );
    if open {
        open_browser(&url);
    }
    for c in l.incoming().flatten() {
        let r = root.clone();
        std::thread::spawn(move || {
            let _ = handle(c, &r);
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn refuses_path_escapes() {
        let root = std::env::temp_dir();
        assert!(resolve(&root, "/../etc/passwd").is_none());
        assert!(resolve(&root, "/a/b.js?x=1").unwrap().ends_with("a/b.js"));
    }
}
