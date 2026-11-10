#!/usr/bin/env python3
import json

with open("/home/joker/drone_swarm_gazebo/flight_data.json", "r") as f:
    flight_data_str = f.read()

html_content = f"""<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <title>Pluto Swarm 3D Visualizer | Rotating Wave & Overshoot Recovery</title>
  <style>
    * {{ margin: 0; padding: 0; box-sizing: border-box; }}
    body {{
      background: #090d16;
      color: #f1f5f9;
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      overflow: hidden;
    }}
    #canvas3d {{
      width: 100vw;
      height: 100vh;
      display: block;
    }}
    #hud {{
      position: absolute;
      top: 18px;
      left: 20px;
      background: rgba(15, 23, 42, 0.85);
      backdrop-filter: blur(10px);
      border: 1px solid rgba(255, 255, 255, 0.1);
      border-radius: 12px;
      padding: 16px 20px;
      pointer-events: none;
      min-width: 320px;
      box-shadow: 0 10px 25px rgba(0,0,0,0.5);
    }}
    .hud-title {{
      font-size: 15px;
      font-weight: 700;
      letter-spacing: 0.5px;
      color: #38bdf8;
      margin-bottom: 8px;
      text-transform: uppercase;
    }}
    .hud-row {{
      display: flex;
      justify-content: space-between;
      font-size: 13px;
      margin-top: 6px;
      color: #cbd5e1;
    }}
    .hud-val {{
      font-weight: 600;
      color: #f8fafc;
      font-family: monospace;
    }}
    #status-pill {{
      margin-top: 10px;
      padding: 6px 12px;
      border-radius: 6px;
      font-size: 12px;
      font-weight: 700;
      text-align: center;
      text-transform: uppercase;
      letter-spacing: 0.5px;
      background: rgba(56, 189, 248, 0.2);
      color: #38bdf8;
      border: 1px solid rgba(56, 189, 248, 0.3);
    }}
    #controls-panel {{
      position: absolute;
      bottom: 24px;
      left: 50%;
      transform: translateX(-50%);
      background: rgba(15, 23, 42, 0.9);
      backdrop-filter: blur(12px);
      border: 1px solid rgba(255, 255, 255, 0.12);
      border-radius: 14px;
      padding: 14px 24px;
      display: flex;
      align-items: center;
      gap: 16px;
      box-shadow: 0 15px 35px rgba(0,0,0,0.6);
    }}
    button {{
      background: #2563eb;
      color: white;
      border: none;
      padding: 8px 16px;
      border-radius: 8px;
      font-weight: 600;
      cursor: pointer;
      font-size: 13px;
      transition: all 0.2s;
    }}
    button:hover {{ background: #1d4ed8; }}
    button.secondary {{
      background: #334155;
    }}
    button.secondary:hover {{ background: #475569; }}
    input[type=range] {{
      width: 320px;
      cursor: pointer;
    }}
    .legend {{
      position: absolute;
      top: 18px;
      right: 20px;
      background: rgba(15, 23, 42, 0.85);
      backdrop-filter: blur(10px);
      border: 1px solid rgba(255, 255, 255, 0.1);
      border-radius: 12px;
      padding: 14px 18px;
      font-size: 12px;
      box-shadow: 0 10px 25px rgba(0,0,0,0.5);
    }}
    .legend-item {{
      display: flex;
      align-items: center;
      gap: 10px;
      margin-top: 6px;
    }}
    .dot {{
      width: 10px;
      height: 10px;
      border-radius: 50%;
    }}
  </style>
  <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
  <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
</head>
<body>

  <canvas id="canvas3d"></canvas>

  <div id="hud">
    <div class="hud-title">Pluto Swarm 3D Telemetry</div>
    <div class="hud-row"><span>Mission Time:</span> <span id="time-val" class="hud-val">0.00 s</span></div>
    <div class="hud-row"><span>Drone 2 Pos:</span> <span id="d2-pos" class="hud-val">[0.0, 0.0, 0.0]</span></div>
    <div class="hud-row"><span>Tracking Error:</span> <span id="d2-err" class="hud-val">0.00 m</span></div>
    <div class="hud-row"><span>Wind Vector:</span> <span id="wind-val" class="hud-val">(0.00, 0.00) m/s</span></div>
    <div id="status-pill">TAKEOFF & HOVER</div>
  </div>

  <div class="legend">
    <div style="font-weight: 700; color: #94a3b8; margin-bottom: 4px;">SWARM AGENTS</div>
    <div class="legend-item"><div class="dot" style="background: #f43f5e;"></div><span>Drone 1 (Red)</span></div>
    <div class="legend-item"><div class="dot" style="background: #f59e0b;"></div><span>Drone 2 (Overshoot & Recovery)</span></div>
    <div class="legend-item"><div class="dot" style="background: #10b981;"></div><span>Drone 3 (Green)</span></div>
    <div class="legend-item"><div class="dot" style="background: #8b5cf6;"></div><span>Drone 4 (Purple)</span></div>
    <div class="legend-item" style="margin-top: 8px;"><div class="dot" style="background: #38bdf8;"></div><span>Orbit Ring (R = 0.65m)</span></div>
  </div>

  <div id="controls-panel">
    <button id="btn-play">Pause</button>
    <button class="secondary" id="btn-reset">Restart</button>
    <input type="range" id="time-slider" min="0" max="100" value="0" step="0.2">
    <button class="secondary" id="btn-speed">1x</button>
    <button class="secondary" id="btn-cam">Reset Cam</button>
  </div>

  <script>
    const simData = {flight_data_str};
    const totalFrames = simData.t.length;
    let currentFrame = 0;
    let isPlaying = true;
    let playbackSpeed = 1.0;

    // Three.js Setup
    const canvas = document.getElementById("canvas3d");
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x090d16);
    scene.fog = new THREE.FogExp2(0x090d16, 0.12);

    const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.1, 100);
    camera.position.set(2.4, -2.6, 2.2);

    const renderer = new THREE.WebGLRenderer({{ canvas: canvas, antialias: true }});
    renderer.setSize(window.innerWidth, window.innerHeight);
    renderer.setPixelRatio(window.devicePixelRatio);
    renderer.shadowMap.enabled = true;

    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.05;
    controls.target.set(0, 0, 0.8);

    // Lights
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
    dirLight.position.set(5, 5, 10);
    scene.add(dirLight);

    // Arena Floor & Grid
    const grid = new THREE.GridHelper(6, 24, 0x334155, 0x1e293b);
    grid.rotation.x = Math.PI / 2;
    scene.add(grid);

    // Ground Target Circle Ring (R = 0.65m)
    const ringGeo = new THREE.RingGeometry(0.64, 0.66, 64);
    const ringMat = new THREE.MeshBasicMaterial({{ color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.6 }});
    const ringMesh = new THREE.Mesh(ringGeo, ringMat);
    scene.add(ringMesh);

    // Drone Models (Fuselage + 4 Arms + 4 Rotors)
    const droneColors = [0xf43f5e, 0xf59e0b, 0x10b981, 0x8b5cf6];
    const droneObjects = [];
    const trails = [];

    droneColors.forEach((col, idx) => {{
      const group = new THREE.Group();
      
      // Fuselage box
      const bodyGeo = new THREE.BoxGeometry(0.12, 0.12, 0.03);
      const bodyMat = new THREE.MeshStandardMaterial({{ color: col, metalness: 0.4, roughness: 0.3 }});
      const body = new THREE.Mesh(bodyGeo, bodyMat);
      group.add(body);

      // Glowing LED beacon on top
      const ledGeo = new THREE.SphereGeometry(0.025, 16, 16);
      const ledMat = new THREE.MeshBasicMaterial({{ color: col }});
      const led = new THREE.Mesh(ledGeo, ledMat);
      led.position.z = 0.03;
      group.add(led);

      // Arms
      const armMat = new THREE.MeshStandardMaterial({{ color: 0x1e293b }});
      const arm1 = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.015, 0.008), armMat);
      const arm2 = new THREE.Mesh(new THREE.BoxGeometry(0.015, 0.24, 0.008), armMat);
      group.add(arm1);
      group.add(arm2);

      scene.add(group);
      droneObjects.push(group);

      // Ribbon Trail
      const maxTrailPoints = 60;
      const trailPositions = new Float32Array(maxTrailPoints * 3);
      const trailGeo = new THREE.BufferGeometry();
      trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
      const trailMat = new THREE.LineBasicMaterial({{ color: col, transparent: true, opacity: 0.7, linewidth: 2 }});
      const trailLine = new THREE.Line(trailGeo, trailMat);
      scene.add(trailLine);
      trails.push({{ line: trailLine, points: [] }});
    }});

    // Dynamic Wind Arrow
    const windArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0.02), 0.5, 0x38bdf8, 0.1, 0.06);
    scene.add(windArrow);

    // UI Elements
    const btnPlay = document.getElementById("btn-play");
    const btnReset = document.getElementById("btn-reset");
    const btnSpeed = document.getElementById("btn-speed");
    const btnCam = document.getElementById("btn-cam");
    const slider = document.getElementById("time-slider");
    const timeVal = document.getElementById("time-val");
    const d2PosVal = document.getElementById("d2-pos");
    const d2ErrVal = document.getElementById("d2-err");
    const windVal = document.getElementById("wind-val");
    const statusPill = document.getElementById("status-pill");

    btnPlay.addEventListener("click", () => {{
      isPlaying = !isPlaying;
      btnPlay.innerText = isPlaying ? "Pause" : "Play";
    }});

    btnReset.addEventListener("click", () => {{
      currentFrame = 0;
      trails.forEach(t => t.points = []);
    }});

    btnSpeed.addEventListener("click", () => {{
      if (playbackSpeed === 1.0) {{ playbackSpeed = 2.0; btnSpeed.innerText = "2x"; }}
      else if (playbackSpeed === 2.0) {{ playbackSpeed = 0.5; btnSpeed.innerText = "0.5x"; }}
      else {{ playbackSpeed = 1.0; btnSpeed.innerText = "1x"; }}
    }});

    btnCam.addEventListener("click", () => {{
      camera.position.set(2.4, -2.6, 2.2);
      controls.target.set(0, 0, 0.8);
    }});

    slider.addEventListener("input", (e) => {{
      currentFrame = Math.floor((e.target.value / 100) * (totalFrames - 1));
      trails.forEach(t => t.points = []);
    }});

    function updateSimulationStep() {{
      const f = Math.floor(currentFrame);
      const tNow = simData.t[f];
      const posNow = simData.pos[f];
      const spNow = simData.sp[f];
      const windNow = simData.wind[f];
      const d2State = simData.states[f];

      // Update Drone Positions & Orientations
      droneObjects.forEach((drone, idx) => {{
        const p = posNow[idx];
        drone.position.set(p[0], p[1], p[2]);

        // Dynamic tilt based on motion
        if (f > 0) {{
          const prevP = simData.pos[f - 1][idx];
          const vx = (p[0] - prevP[0]) * 40;
          const vy = (p[1] - prevP[1]) * 40;
          drone.rotation.x = -vy * 0.15;
          drone.rotation.y = vx * 0.15;
        }}

        // Update trail
        const tr = trails[idx];
        tr.points.push(new THREE.Vector3(p[0], p[1], p[2]));
        if (tr.points.length > 50) tr.points.shift();
        const posArray = tr.line.geometry.attributes.position.array;
        tr.points.forEach((pt, pIdx) => {{
          posArray[pIdx * 3] = pt.x;
          posArray[pIdx * 3 + 1] = pt.y;
          posArray[pIdx * 3 + 2] = pt.z;
        }});
        tr.line.geometry.attributes.position.needsUpdate = true;
        tr.line.geometry.setDrawRange(0, tr.points.length);
      }});

      // Update Wind Arrow
      const wNorm = Math.hypot(windNow[0], windNow[1]);
      if (wNorm > 0.01) {{
        windArrow.setDirection(new THREE.Vector3(windNow[0] / wNorm, windNow[1] / wNorm, 0));
        windArrow.setLength(wNorm * 0.6, 0.08, 0.05);
      }}

      // Telemetry HUD
      timeVal.innerText = tNow.toFixed(2) + " s";
      d2PosVal.innerText = `[${{posNow[1][0].toFixed(2)}}, ${{posNow[1][1].toFixed(2)}}, ${{posNow[1][2].toFixed(2)}}]`;
      const err = Math.hypot(posNow[1][0] - spNow[1][0], posNow[1][1] - spNow[1][1], posNow[1][2] - spNow[1][2]);
      d2ErrVal.innerText = err.toFixed(2) + " m";
      windVal.innerText = `(${{windNow[0].toFixed(2)}}, ${{windNow[1].toFixed(2)}}) m/s`;

      slider.value = (currentFrame / (totalFrames - 1)) * 100;

      // Status Pill
      if (d2State === "OVERSHOOT_FAULT") {{
        statusPill.innerText = "OVERSHOOT THRUST SURGE!";
        statusPill.style.background = "rgba(239, 68, 68, 0.3)";
        statusPill.style.color = "#ef4444";
        statusPill.style.borderColor = "#ef4444";
      }} else if (d2State === "RECOVERY_DIVERT") {{
        statusPill.innerText = "SAFE ALTITUDE ESCAPE (Z = 1.35m)";
        statusPill.style.background = "rgba(245, 158, 11, 0.3)";
        statusPill.style.color = "#f59e0b";
        statusPill.style.borderColor = "#f59e0b";
      }} else if (d2State === "RECOVERY_APPROACH") {{
        statusPill.innerText = "ORBITAL SLOT REJOIN DESCENT";
        statusPill.style.background = "rgba(56, 189, 248, 0.3)";
        statusPill.style.color = "#38bdf8";
        statusPill.style.borderColor = "#38bdf8";
      }} else if (d2State === "NOMINAL_RESUMED") {{
        statusPill.innerText = "TRAVELING WAVE LOCK RESTORED";
        statusPill.style.background = "rgba(16, 185, 129, 0.3)";
        statusPill.style.color = "#10b981";
        statusPill.style.borderColor = "#10b981";
      }} else {{
        statusPill.innerText = "SYNCHRONIZED CIRCULAR WAVE";
        statusPill.style.background = "rgba(56, 189, 248, 0.2)";
        statusPill.style.color = "#38bdf8";
        statusPill.style.borderColor = "rgba(56, 189, 248, 0.3)";
      }}

      if (isPlaying) {{
        currentFrame += playbackSpeed * 0.5;
        if (currentFrame >= totalFrames - 1) {{
          currentFrame = totalFrames - 1;
          isPlaying = false;
          btnPlay.innerText = "Play";
        }}
      }}
    }}

    function animate() {{
      requestAnimationFrame(animate);
      updateSimulationStep();
      controls.update();
      renderer.render(scene, camera);
    }}

    window.addEventListener("resize", () => {{
      camera.aspect = window.innerWidth / window.innerHeight;
      camera.updateProjectionMatrix();
      renderer.setSize(window.innerWidth, window.innerHeight);
    }});

    animate();
  </script>
</body>
</html>
"""

with open("/home/joker/drone_swarm_gazebo/viewer_3d.html", "w") as f:
    f.write(html_content)

print("[+] Generated standalone 3D Web Visualizer: /home/joker/drone_swarm_gazebo/viewer_3d.html")
