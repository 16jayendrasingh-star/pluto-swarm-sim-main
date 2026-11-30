#!/usr/bin/env bash
# Virtual desktop inside the container, viewable in your browser (works on any Docker engine, incl. Docker Desktop):
#   Xvfb (virtual screen) -> openbox (window manager) -> x11vnc -> websockify/noVNC on port 6080.
# Then runs the given command with DISPLAY pointing at that screen, e.g.  swarm-web-desktop ./run_v4_mission.sh -n 4
# Rendering is software OpenGL (Mesa llvmpipe): no GPU or host X server is needed.
set -e
export DISPLAY="${WEB_DISPLAY:-:99}"
export LIBGL_ALWAYS_SOFTWARE=1
RES="${WEB_RESOLUTION:-1600x900x24}"
NUM="${DISPLAY#:}"

Xvfb "$DISPLAY" -screen 0 "$RES" -nolisten tcp +extension GLX +render -noreset >/tmp/xvfb.log 2>&1 &
for _ in $(seq 1 100); do [ -S "/tmp/.X11-unix/X${NUM}" ] && break; sleep 0.1; done
[ -S "/tmp/.X11-unix/X${NUM}" ] || { echo "Xvfb failed to start:"; cat /tmp/xvfb.log; exit 1; }

openbox >/tmp/openbox.log 2>&1 &
# VNC listens on localhost inside the container only; only the noVNC web port is published (see docker-compose.yml)
x11vnc -display "$DISPLAY" -forever -shared -nopw -localhost -rfbport 5900 -noxdamage -quiet >/tmp/x11vnc.log 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5900 >/tmp/websockify.log 2>&1 &

echo "=================================================================="
echo " Open in your browser:  http://localhost:6080/vnc.html?autoconnect=1&resize=scale"
echo "=================================================================="
exec "$@"
