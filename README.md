# Drawing Machine Toolpath Simulator

## v1.5 experimental Raspberry Pi bridge

Run the bridge on the Pi that hosts Duet Software Framework (DSF). The browser can stay on the Mac. The Pi schedules the recording and writes the diagnostic CSV. Choose a transport when starting the app.

| Mode | Bridge host | Movement commands | Machine status |
| --- | --- | --- | --- |
| `mac-http` (default) | Mac | HTTP to the configured Duet URL | Same URL |
| `pi-http` | Pi | HTTP to `127.0.0.1` | Local HTTP |
| `pi-codestream` | Pi | Persistent DSF Unix socket | Local HTTP |

On the Pi, use an account with access to DSF and Python 3.9 or later. In a fresh checkout:

```sh
git clone --branch v1.5-pi-bridge https://github.com/uncorporated-studio/machine-toolpath-simulator.git
cd machine-toolpath-simulator
PLOTTER_BRIDGE_MODE=pi-codestream python3 app.py
```

On the Mac, substitute your Pi login for `PI_USER` and leave the tunnel running:

```sh
ssh -N -L 8766:127.0.0.1:8765 PI_USER@sofia-plotter.local
```

Open `http://127.0.0.1:8766`. The connection card displays the selected bridge mode. **Connect** reads status and, in CodeStream mode, checks the socket with a motion-free echo. The CodeStream handshake requests IPC protocol 12 on `/run/dsf/dcs.sock`, as defined in DSF 3.6.1. Both Pi modes read status from `http://127.0.0.1/machine/model` using a local DSF session. If CodeStream connection fails, check the Pi's DSF version, socket access and error shown in the console. [DSF IPC reference](https://duet3d.github.io/DuetSoftwareFramework/articles/ipc.html)

For a transport comparison, run the same JSON frames (242–494) at 0.5× with the same work area, XY acceleration, feed cap, batching and start position. First record `mac-http`, then `pi-http`, then `pi-codestream`. Restart the app with the corresponding mode between completed runs. Compare elapsed time at `reported_endpoint`, peak estimated lag, motion submission times and status-poll times. The camera clock starts after positioning. On status rows, `requested_speed_mm_s` and `top_speed_mm_s` capture the current move reported by the firmware when available. These snapshots can miss short moves between polls.

Every CSV row identifies the `bridge_mode`. `movement_submissions` counts acknowledged movement batches or individual moves across transports. The historical `http_requests` column counts only movement HTTP requests. CodeStream sends each batch with an echo marker and waits for its reply in command order. A send measurement includes this acknowledgement. The engine uses `M400` where playback requires physical completion. A lost command reply ends submission and requires an explicit reconnect. Check the machine's position and status before starting another run.

## Controlled camera timeline playback

**Path Resampling** applies to camera JSON when you click **Load / Rescale Path**. Enter `0` for the original frame-by-frame plan or try `0.5` for a half-millimetre tolerance. The bridge maps the selected frame range into the work area first. It then combines movements only when a straight move stays within the tolerance of the recorded XY position at every original timestamp. It keeps both endpoints, stationary intervals, and turns of 45° or more. The dashed line shows the recording. Timelines with an `orbit` signal use the machine pattern described below.

**Recorded orbit signals.** When a selected frame has `mode="orbit"`, the simulator continues along the recorded XY while the machine draws a 10 mm radius circle at F2000. The last tracked XY lies on the circumference. A range starting inside an orbit uses the preceding tracked XY when available. The work area must contain the entire circle. Edit `orbit_pattern.py` to change the radius, feed or number of arcs per turn.

Each turn uses 32 tangent XY arcs. The bridge queues up to 12 arcs and replenishes them as Duet reports progress around the circle. It stops submitting arcs at the recorded switch back to tracking and waits for outstanding motion once at the end. Even a brief orbit gets one arc. When tracking resumes, the next move joins the last arc endpoint to the first resumed XY. An intervening idle or paused signal holds that endpoint. Camera playback speed changes the time available for repetitions. The orbit feed stays fixed. The cyan preview shows machine commands at nominal orbit speed. During a live run, the lighter cyan path shows submitted geometry and the stronger line shows Duet’s reported positions. The CSV records each orbit submission as `orbit_arc`. Frames 247–348 of the supplied recording include a complete line–orbit–line transition.

**2 s Lookahead · Merge & Smooth** is optional for recorded JSON. Choose the playback speed and resampling tolerance, enable lookahead, then click **Load / Rescale Path**. The console confirms the applied mode and the timing preview shows camera-path demand. For timelines without orbit signals it also counts G1 commands including queue splits. Reload after changing playback speed in this mode. A ready recording supplies the future frames immediately.

The planner reads up to two playback seconds of frames per window (one second of recording at 0.5×). Holds, reversals, sharp turns and changes away from the window's direction end a window early. It fits straight chords within the selected spatial tolerance in millimetres and assigns consecutive forward moves a shared feedrate based on their combined length and recorded duration. A short stitched repeat can sit inside the same feedrate window as its neighboring moves. Interior camera timestamps can shift within a window. The window endpoints and durations stay anchored, including both ends of each pause. Streaming still uses the independent 1.2 s queue allowance, F10000 feed ceiling, and 500 mm/s² per-axis cap. The CSV records the active plan in `lookahead_s` (0 or 2).

The default work area is 1000 × 1000 mm, spanning X110 to X1110 and Y−1250 to Y−250. Earlier 400 × 400 mm tests used X410 to X810 and Y−950 to Y−550. Use the same work area when comparing planners.

For comparison runs, keep the frame range, work area, bridge mode and playback speed fixed. The CSV records `resample_tolerance_mm`, `first_frame`, `source_frames` and `planned_points`. Sample counts still refer to original frames. Actual G-code move counts can differ from planned point counts because the sender coalesces holds and divides long moves to respect the queue allowance.

Run `python3 app.py` and open `http://127.0.0.1:8765`. Choose an SVG or a camera timeline JSON from `inputs/`, click **Load / rescale path**, then **Play**.

The included camera recording has 19,931 frames at nominally 30 fps over 664.333 seconds. Each row in `frames` follows the column order in `fields`. Playback reads `t` in seconds relative to the first frame and interpolates paper `x` and `y` between timestamps, including stationary intervals. Click **Load / rescale path** after editing the drawing box. The recorded X and Y ranges independently fill its width and height. Increasing paper Y moves toward decreasing machine Y. An axis with no movement stays centered. Resizing changes distances and speeds while preserving frame times.

The original recording retains normalized coordinates (`nx`, `ny`), height (`h`), color index (`c`), mode, person ID and people count (`n`). Use the optional **First JSON frame** and **Last JSON frame** fields before loading to test an excerpt. Frame numbers start at 1 and include both ends. An excerpt uses the same mapped coordinates as the full recording. Start the machine at the displayed excerpt start for live tests.

Set **JSON playback speed** from 0.001× to 1×. At 0.5× each interval and pause takes twice as long. The timing preview marks intervals exceeding the configured feed ceiling or estimated per-axis acceleration in red. It estimates acceleration from consecutive segment velocities and their midpoint times, including a start and finish at rest. The current simulator ceilings are F10000 (166.7 mm/s) and 500 mm/s² per XY axis. B1 used F5400 and 200 mm/s². Verify the active acceleration in DWC, especially after restarting the controller. Corners, firmware planning and HTTP latency can affect physical timing.

Simulate first. For a supervised XY air test, lift the tool, connect, select **LIVE machine**, and press **Play**. Confirm clear straight-line travel to the displayed start. The bridge positions XY at F600 (10 mm/s) with Z unchanged, then starts the playback clock once Duet reports idle within 0.05 mm of the start. Travel time is excluded from playback timing. Stop Sending during positioning cancels the pending playback; an accepted approach move can still finish. JSON live playback checks the same homing, XY limit and start-position conditions as SVG playback and requires 100% speed override. The camera clock keeps its selected pace through red intervals. The sender caps segment feeds at F10000. Live Play reads the Duet X/Y acceleration limits and lowers only axes above 500 mm/s² using M201 before positioning or streaming. It verifies the active limits. Any reduction remains active until changed or the firmware restarts; the bridge does not save firmware settings. Consecutive stationary frames become a timed hold after prior motion finishes. The sender supports batching and limits estimated submitted lead in scaled timeline seconds. Long intervals can be split to fit that allowance. Stop ends submission and any host-side hold. Already accepted moves may finish.

The CSV includes playback factor and elapsed source time within the selected excerpt. HTTP command timings measure movement submissions. Position-based lag remains an estimate, particularly on overlapping paths. SVG sample rate and path speed apply to SVG playback. G-code export is available for SVG inputs.

# Duet Live Path Simulator v1.4 — Offline G-code export benchmark

## New: Export G-code

1. Stop the previous version of the app (`Ctrl+C`). Open this folder in VS Code and run `python3 app.py`; open `http://127.0.0.1:8765`.
2. Load exactly the same SVG and drawing-box settings as your live-streaming test.
3. Set the **same** sample rate, Simulator Path Speed and G-code feedrate as the live run.
4. Press **Export G-code**. The browser downloads `offline_path_*Hz_*mms_F*.gcode`; the button does **not** move the machine or need a Duet connection.
5. Inspect the `.gcode` file. With the machine safely homed, head at the **exact same start XY**, safe Z clearance, selected tool, speed override set to the same value, and emergency stop available, upload and execute this file through Duet Web Control.
6. Observe physical finish time and jitter. The offline test has **no live lag metric** because there is no live simulator clock; time it in DWC or manually. Compare against live CSV's reported completion time.

**Safety:** No homing, travel-to-start, tool-selection, lift, Z adjustment, emergency stop or live position checking is inside the export. The first G1 references the path start, so executing while positioned elsewhere can cause an unintended XY movement. Never run it without confirming the starting position and clearance. Export uses `G53` machine coordinates on every movement and `G21` / `G90` beforehand.

**Comparability:** Export uses the same 15 Hz etc sampling schedule and the **same formatting for G53 G1 moves** as both live streaming senders. It contains all scheduled samples and an endpoint, but intentionally excludes API delays and queue throttling. It does not reproduce aborted live streams or machine acceleration constraints. No smoothing or curve simplification has been added; the original SVG → path mapping remains unchanged.

---

# Duet Live Path Simulator v1.2.2 — High-feed test

Raises the **app-only maximum G-code feed from F2400 to F5400** (90 mm/s at 100% Duet override). Keeps the validated 15 Hz default and sets `maximum_queued_ahead_seconds` to **1.2 s**, matching the user’s current successful experiments. No RepRapFirmware configuration changes. No automatic speed changes.

**Safety:** Increasing feed does not prove the toolhead is mechanically safe at 90 mm/s. Keep the head safely raised and the path unobstructed, return Duet speed override to 100%, and test progressively. For example, F2400, F3600, then F5400 only after verifying smooth, vibration-free operation. `F5400` is a requested speed, not a guaranteed achieved speed; acceleration and axis limits still apply. Stop if you observe excessive shaking, grinding, or motor faults. Keep the hardware emergency stop ready.

**Settings:** `Simulator path speed` remains independent of the Duet feed. The 1.2-second submitted-ahead motion allowance can leave commands already buffered after pressing Stop.

---

# Duet Live Path Simulator v1.2.1

**Fix:** Reset previous run's 20-second monitoring deadline when Play is pressed. This prevents premature `monitor_timeout` on repeated runs. Includes a regression test. No motion settings or streaming logic changed.

# Duet Live Path Simulator (Mac)

A local first-version proof of concept for replaying a single continuous SVG path
as timestamped XY coordinates and optionally streaming G-code to a Duet in
Raspberry Pi **SBC + Duet Software Framework** mode.

Python 3.9+ required. **No pip packages required.**

## Run on Mac / VS Code

1. Extract this folder. Open the folder in VS Code (`File > Open Folder`).
2. In VS Code open `Terminal > New Terminal`.
3. Run:

   ```bash
   python3 app.py
   ```

4. In Chrome open `http://127.0.0.1:8765`.
5. Select `inputs/sample_path.svg`, click **Load / rescale path**, then **Play**.
   The cyan path should advance at 20 mm/s (15 samples/s).
6. After simulation works, enter the *same Pi/DSF URL you use for Duet Web Control*
   and the Duet password (if configured). Press **Connect** to read status only.
7. For a supervised physical **XY air test only**:
   - Confirm there is clear space, all machine axes are homed, and the drawing
     box stays clear of mechanical obstacles.
   - In Duet Web Control **raise the tool to a verified safe Z** and verify clearance along the direct XY approach to the displayed path start. Live Play positions the machine there before playback.
   - Ensure the Duet is idle and no job is executing.
   - Select `LIVE machine — XY only, Z unchanged` and click **Play**.
   - Keep a physical emergency stop close at hand. The red button in the app
     stops **sending** but **does not stop queued firmware moves**.

## Your supplied config.g

- `M208 X0:1222.4` => X between **0 and 1222.4 mm**.
- `M208 Y-1500:0` => Y between **-1500 and 0 mm**.
- `M208 Z-104.5:0` => Z between **-104.5 and 0 mm**.
- `M203 X10000 Y10000 ...` => firmware axis max speed **10000 mm/min**.
- `M201 X100 Y100 ...` => acceleration **100 mm/s²** on X and Y.
- `M205 X2 Y2` => jerk settings, which affect cornering.
- `M501` loads persisted settings, so real machine limits should be verified
  in Duet Web Control; this software separately verifies live axis limits.

Default test drawing box in `machine_config.json`: X 410..810,
Y -950..-550 (400 × 400 mm). Edit the UI if this is not an unobstructed
physical region. It is NOT inferred from full axis travel alone.

## What happens internally

1. **SVG sampler** (browser): uses native SVG geometry APIs to sample Bézier
   curves/lines/polylines (including transforms). Only a continuous path is
   currently accepted. Converts to XY point arrays.
2. **Mapper + simulator** (Python): fits the path into the drawing box while
   preserving aspect ratio; advances on an independent wall clock, creating
   timestamped XY points at the configured sample rate.
3. **Sender** (Python): on LIVE mode, submits `G53 G1 X... Y... F...` via
   DSF `POST /machine/code?async=true`. `G53` uses machine coordinates.
   Z is read for display but **no Z movement is generated** in this version.
4. **Feedback**: reads `GET /machine/model` ~5 times/s; uses machinePosition
   projected to path to estimate progress and simulated-vs-machine lag.

Backlog safety in this test:
- Limits approximate submitted-ahead motion to 1.2s based on reported
  position; this is an *estimate*, not guaranteed RRF queue occupancy.
- Lag is recorded throughout playback. A growing lag leaves the sender running until completion, a manual stop or a machine/communication fault.
- It doesn't silently drop chunks or teleport to a later path coordinate.
- It doesn't flush moves already accepted by Duet.

## Important limitations

- No real camera API yet; SVG replaces that source.
- No Z streaming or automatic Z lift/landing: **XY air test only**.
- Not an emergency stop / safety-rated controller. The mainboard may continue
  already queued moves when you click Stop or lose Ethernet connectivity.
- The machine-position stream is open-loop stepper/firmware feedback, not an
  independent physical encoder measurement.
- Strongly self-crossing paths can confuse progress/lag estimates.
- The prototype is HTTP/REST and fine for early tests; if higher-frequency
  command streaming is needed, move the sender onto Pi using DSF CodeStream.
- The sample SVG is one path. Multi-path SVGs are supported only when every
  consecutive path connects to the previous path endpoint.
- Use local access only; this service has no login. The Python server binds to
  `127.0.0.1` by default.

## Reference documentation

- DSF REST API: https://duet3d.github.io/DuetSoftwareFramework/articles/rest-api.html
- RRF Object Model: https://github.com/Duet3D/RepRapFirmware/wiki/Object-Model-Documentation
- RRF G-code reference: https://docs.duet3d.com/User_manual/Reference/Gcodes

## Authentication note (v1.1)

An inactive DSF HTTP session may expire while the simulator is being inspected.
The client now reconnects once on either HTTP 401 or 403 and retries the request.
If authentication still fails, verify the Pi URL and Duet password.
The machine must also be `idle`, homed, and near the path start before live playback.

## Version 1.2 — diagnostics on straight-line playback

**New:** `inputs/straight_line.svg`, automatic timestamped CSV telemetry, live HTTP request
response durations, send intervals and Duet speed override in the UI.
The application still sends the same G-code via the same endpoint; it does **not**
change `M201`, `M205`, `M584`, feedrate, or the 1.2 s lead limit.
It now prevents a new test from starting while an old worker is still stopping.

1. Restart the Mac Python process, connect to Duet, load `inputs/straight_line.svg`.
   This line maps to X410..810, Y-750 with the default drawing box.
2. In Duet Web Control confirm 100% speed override and a safely lifted tool.
   Home/position using your existing verified procedure; machine idle and at
   the line's displayed start.
3. Run **30 Hz, 20 mm/s, F1800** in LIVE mode. Do **not** change other settings.
4. Click **Download latest run CSV** after the run stops/ends; the same file is
   saved on the Mac in `diagnostics/run_*.csv`.
5. When the Duet has finished all previously accepted moves and is idle,
   return to the start and repeat at **5 Hz** (unchanged speed/feed/override).
6. Compare CSVs, especially:

   - `command,event_ms`: duration of individual HTTP POST requests in ms.
   - `command,interval_ms`: time between successive *completed* POSTs.
   - `status,event_ms`: duration of model HTTP GET requests.
   - `status,interval_ms`: actual time between completed model polls.
   - `status,machine_lag_s`: **estimated** lag from firmware-reported position,
     not an independent physical or queue-level measurement.
   - `status,submitted_ahead_s`: how far submitted movement is ahead of the
     firmware-reported position, in equivalent simulator seconds.
   - `status,speed_factor`: 1.0 = 100%, 1.5 = 150%.
   - `error`: final snapshot on automatic stop, before the pending queue clears.

**Interpretation:** Long HTTP POST intervals with long POST durations suggest
network/DSF command latency; short HTTP times but growing unsent backlog point
to sender throttling or queue logic. Fast commands with slow firmware progress
point toward planner/motion limits. These are clues, not conclusive diagnoses.

The CSV does not contain authentication credentials. There is no need to share
machine IPs or passwords. This is still an XY-only air test with hardware E-stop
accessible. No real motion has been tested by the developer of this code.

## v1.3 — experimental batching A/B comparison

In **Simulation settings**, use **Batch G-code (experimental)**:
- **OFF** (default): unchanged original v1.2.2 single-command HTTP sender.
- **ON**: collect up to `batch_max_moves` (default **3**) consecutive G1 lines, wait no longer than `batch_max_wait_ms` (default **150 ms**) for a partial batch, and POST newline-separated codes to the same DSF `/machine/code?async=true` endpoint.

Configuration is in `machine_config.json`. `maximum_queued_ahead_seconds` stays **1.2 seconds**. Batch mode does not change the sample rate, feedrate, SVG path, machine limits, or physical machine configuration. The UI displays **G-code moves** separately from **HTTP requests**. CSVs record `batching_enabled`, `http_requests`, `last_batch_size` and the `batch` event with one HTTP timing per batch. Compare identical settings using separate OFF/ON CSVs. Request count decreases only when the queue fills quickly enough to group moves; at slow rates the batch timeout may send single moves.

**Safety:** Streaming uses XY only and leaves Z unchanged. Test first in simulation, then with the tool lifted and a clear workspace. Do not rely on Stop sending to cancel already-scheduled movement. A successful asynchronous HTTP response confirms scheduling, not physical completion. A timeout may mean a batch was already accepted; the sender stops rather than resending it. Ensure all movements from a previous trial have physically finished before pressing Play again. This version has not been validated on your physical Duet.

