# dialtone-robot

Minimal, zero-dependency Dialtone plugin for deploying and controlling any **Jetson + RevPi** robot cell over the Dialtone `metal` channel — with **zero MHS, zero Python, zero NATS, zero OpenCV, and zero FFmpeg**.

All that a blank Jetson needs is `dialtone` joined to `metal`. The plugin binary embeds two tiny prebuilt ARM64 C daemons:

| Binary | Size | Runtime Deps | Role |
| --- | --- | --- | --- |
| `robot-jetson` (`c/robot_jetson.c`) | ~18 KB | `libc` only | V4L2 MJPEG camera server (`GET /camera`, `/camera/mjpeg`) + TCP/HTTP proxy to RevPi (`127.0.0.1:9720`, exported as `robot-gw`) |
| `robot-revpi` (`c/robot_revpi.c`) | ~67 KB | `libc`, `libm` (`libethercat.a` static) | 250 Hz `SCHED_FIFO` IgH EtherCAT CiA-402 CSP controller with hard/safe limits, velocity/accel slewing, following-error watchdog, fault reset, E-stop, HM35 homing, and HTTP/JSON control (`:9721`) |

## Install as a Dialtone Plugin

```sh
# From GitHub release or local file:
dialtone install robot --repo timcash/dialtone-robot
# or share across metal peers:
dialtone plugin share robot
```

## Usage

```sh
# Deploy to any blank Jetson + RevPi over Dialtone metal (6-axis J1-J6 control on 9-servo bench):
dialtone robot deploy \
  --jetson jetson-9 \
  --revpi fe80::bc87:c3e8:8027:8539%enP8p1s0 \
  --axes 9 --control-axes 6 --robot r0005 --local-port 9726

# Deploy read-only telemetry mode (e.g. production arm):
dialtone robot deploy \
  --jetson jetson-13 \
  --revpi <revpi-addr> \
  --axes 6 --control-axes 6 --robot r0005 --read-only --no-camera --local-port 9725

# Check live telemetry + camera, reset faults, or send direct commands:
dialtone robot status --port 9726
dialtone robot reset  --port 9726
dialtone robot cmd    --port 9726 --op enable
dialtone robot cmd    --port 9726 --op move --q 0.2,0,0,0,0,0
dialtone robot cmd    --port 9726 --op disable
dialtone robot stop   --jetson jetson-9 --revpi fe80::bc87:c3e8:8027:8539%enP8p1s0
```

## HTTP API (`127.0.0.1:9720` on Jetson, exported as `<node>/robot-gw`)

- `GET /health` — Jetson, V4L2 camera, and RevPi target status
- `GET /telemetry` — Live joint angles (`actual_rad`, `actual_deg`), drive state, WKC, faults, safety caps
- `GET /camera` — Latest hardware-encoded `image/jpeg` frame straight from V4L2 (`/dev/video0`)
- `GET /camera/mjpeg` — Multipart MJPEG stream
- `POST /cmd` — Native JSON control (`enable`, `disable`, `move`, `limits`, `estop`, `clear_estop`, `reset`, `home_hm35`)
