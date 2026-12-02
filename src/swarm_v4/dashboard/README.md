# swarm_v4 live 3-D dashboard

Served by `swarm_v4/nodes/dashboard_node.py` (`ros2 run swarm_v4 dashboard_node`). Open `http://<host>:8085/`.

| file | what |
|---|---|
| `index.html` | the whole UI (HUD, Three.js scene, sim drawer). No external requests. |
| `vendor/three.min.js` | three.js r147 `build/three.min.js` |
| `vendor/OrbitControls.js` | three.js r147 `examples/js/controls/OrbitControls.js` (global `THREE.OrbitControls`) |
| `vendor/ColladaLoader.js` | three.js r147 `examples/js/loaders/ColladaLoader.js` (global `THREE.ColladaLoader`) |
| `vendor/THREE_LICENSE.txt` | three.js MIT licence |

r147 is the last three.js release that ships the non-module `examples/js/` scripts. The files are taken unchanged
from the npm tarball `three-0.147.0.tgz` (registry sha1 `1974af9e8e0c1efb3a8561334d57c0b6c29a7951`).

To re-create the vendor folder on a machine without it:

```bash
cd src/swarm_v4/dashboard && mkdir -p vendor && cd vendor
curl -fsSLO https://registry.npmjs.org/three/-/three-0.147.0.tgz
echo "1974af9e8e0c1efb3a8561334d57c0b6c29a7951  three-0.147.0.tgz" | sha1sum -c -
tar -xzf three-0.147.0.tgz --strip-components=1 package/build/three.min.js \
    package/examples/js/controls/OrbitControls.js package/examples/js/loaders/ColladaLoader.js package/LICENSE
mv build/three.min.js examples/js/controls/OrbitControls.js examples/js/loaders/ColladaLoader.js . && mv LICENSE THREE_LICENSE.txt
rm -rf build examples three-0.147.0.tgz
```

Keyboard: `1` isometric, `2` top-down, `3` side wave, `O` auto-orbit, `T` trails, `F` FOV cone, `R` telemetry rail,
`M` mission drawer (sim).

## Hardware control (2026-12-02)
`ros2 run swarm_v4 dashboard_node --ros-args -p mode:=hardware -p control:=true` adds a left Mission Control panel
(1–4 drones, hardware config, circle | line, wave / time limit, LIVE / DRY RUN, RGB-D / RGB = display only) and fixed
LAND ALL / KILL buttons. Off by default (read-only). Binds 127.0.0.1 with control on (`-p host:=0.0.0.0` to expose it).
CAMERA FEED (dock, key C) shows the D455 tracker window from `-p camera_jpeg:=` (default `/tmp/d455_preview.jpg`,
written by `run_d455_tracker.sh` with DASH_PREVIEW=1), falling back to `overlay_url`.
