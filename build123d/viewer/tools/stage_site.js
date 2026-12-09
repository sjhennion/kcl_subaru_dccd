// Copy the built viewer into out/site/, the folder that is deployed to Cloudflare (wrangler.toml, [assets]).
// Usage: node viewer/tools/stage_site.js   (npm run site; run after python build_viewer.py)
// The pages, scripts, lib/ and what the build writes (models/, data/, sim/, standalone*.html, and
// frames/ when render_frames.js has run) go in; the build tools in tools/ do not, nor the .glb
// models (the pages load the .gltf.json copies: the same model, embedded data), nor the light
// models (standalone_3d.html carries them inline).
const fs = require("fs"), path = require("path");

const root = path.resolve(__dirname, "..");
const out = path.resolve(root, "..", "out", "site");
const MAX = 25 * 1024 * 1024;              // Cloudflare static assets: at most 25 MiB a file
const SKIP = new Set(["tools", "__pycache__", ".DS_Store"]);
const NEEDED = ["index.html", "3d.html", "data/model.json", "data/sections.json", "sim/engine.js",
                "sim/dccd_sim.js", "models", "standalone.html", "standalone_3d.html"];

const missing = NEEDED.filter(f => !fs.existsSync(path.join(root, f)));
if (missing.length) {
  console.error("Not built yet (missing " + missing.join(", ") + "): run python build_viewer.py first.");
  process.exit(1);
}

fs.rmSync(out, { recursive: true, force: true });
let files = 0, bytes = 0;
const big = [];
(function copy(from, to) {
  fs.mkdirSync(to, { recursive: true });
  for (const e of fs.readdirSync(from, { withFileTypes: true })) {
    if (SKIP.has(e.name) || e.name.endsWith(".py") || e.name.endsWith(".glb")) continue;
    if (e.isDirectory() && e.name.endsWith("_light") && path.basename(from) === "models") continue;   // inlined in standalone_3d.html
    const s = path.join(from, e.name), d = path.join(to, e.name);
    if (e.isDirectory()) { copy(s, d); continue; }
    const size = fs.statSync(s).size;
    if (size > MAX) big.push(`${path.relative(root, s)} (${(size / 1048576).toFixed(1)} MiB)`);
    fs.copyFileSync(s, d);
    files++; bytes += size;
  }
})(root, out);

if (big.length) {
  console.error("Over Cloudflare's 25 MiB file limit: " + big.join(", "));
  process.exit(1);
}
const frames = fs.existsSync(path.join(root, "frames")) ? "with" : "without";
console.log(`out/site: ${files} files, ${(bytes / 1048576).toFixed(1)} MiB (${frames} the no-WebGL frames)`);
