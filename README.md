# Unitree Go2 Air Control (Keyboard) – keyboard control for the Go2 Air robot dog

Control a **Unitree Go2 robot dog** (quadruped) from your laptop keyboard over Wi-Fi, with a safety mode that limits which actions can be sent. Every action has an editable key (e.g. `4` = Shake Hands, `l` = head light on).

![Demo: actions sent from the laptop menu to the Go2](Go2Robotdog_Demo.gif)

![How it works: a single key (2) is checked against the safety mode and sent over Wi-Fi as a virtual R1+B press, so the Go2 sits down; a sequence (2 4 6 l ll) runs Sit Down, an automatic stand-up, Shake Hands, Love, light on and light off](docs/how_it_works.png)

Actions are sent as *virtual remote-control button presses* (the `rt/wirelesscontroller` WebRTC topic) or, for actions without a button combo, as *Sport API requests* (`rt/api/sport/request`). This is the same message the Unitree app sends when a remote is used, so it needs no jailbreak and no SDK/EDU access. Connection is handled by [unitree_webrtc_connect](https://github.com/legion1581/unitree_webrtc_connect). The controller message format comes from [legion1581/unitree_ui – remote-control.md](https://github.com/legion1581/unitree_ui/blob/main/docs/remote-control.md).

> **Tested on:** Go2 Air, firmware V1.1.11, macOS, over the local Wi-Fi network (STA mode). Other models and firmware versions are untested. Firmware ≥ 1.1.15 needs a per-device AES key (see the library README).

## Default keys

![Default keys by safety class](docs/default_keys.png)

| Key | Action | Buttons | Mode class |
|---|---|---|---|
| `0` | **Damping – soft emergency stop** | L2+B | always allowed |
| `1` | Reset / Stand up from a fall | L2+X | always allowed |
| `2` | Sit Down | R1+B | stationary |
| `3` | Stretch | R2+A | stationary |
| `4` | Shake Hands | R2+B | stationary |
| `5` | Greet | L1+A | stationary |
| `6` | Love | R2+Y | stationary |
| `pounce`, `jump`, `dance` | Pounce, Jump Forward, Dance | R1+X, R1+A, L1+B | move |
| `l` | Head light ON (light API) | – | freeze |
| `ll` | Head light OFF (light API) | – | freeze |
| `lll` | Searchlight switch | L2+Select | freeze |

Move-class actions use whole words on purpose, so they are not triggered by a typo. *Standing Mode* (Select) is commented out because it had no visible effect in testing.

### All actions, including untested ones

`ACTIONS` is exhaustive: it lists every remote combo and every Sport API action we know of. **Rows that are commented out have not yet been tested on our Go2 Air**; un-comment a row after testing it safely. They are shown dashed in the picture above:

| Class | Not yet tested (commented out) |
|---|---|
| stationary | Balance stand, Stand up, Rise from sit, Content, Scrape, Wiggle hips, Dance 2, Pose, Body tilt (all Sport API) |
| move | Walking mode, keep walking, running, stair modes 1/2, endurance (remote); Economic, Static walk, Trot run, Classic walk, Free walk, Cross step, Cross walk, One-sided step, Moon walk, Bound, Wallow, Lead follow, Free avoid (Sport API) |
| risky | Front, left, right and back flip, Handstand, Walk upright / back stand, Stand out, Free jump (Sport API) |
| freeze | Obstacle avoidance on/off, buzzer (remote); Auto recovery, Avoid mode, Speed level (Sport API), LED colours white / red / yellow / blue / green / purple (`cw cr cy cb cg cp`, VUI 1007; the six status colours in the Go2 user manual) |

**Sport API numbers depend on the dog's motion mode.** At start the script reads the mode once with the read-only `motion_switcher` CheckMode request (api 1001). In `normal` mode it uses the numbers from [unitree_webrtc_connect](https://github.com/legion1581/unitree_webrtc_connect/blob/master/unitree_webrtc_connect/constants.py) (e.g. BackFlip 1044); in `mcf` mode (firmware ≥ 1.1.7) those from Unitree's [unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/go2/sport/sport_api.hpp) (e.g. BackFlip 2043). If the read fails, `MOTION_MODE_FALLBACK` is used. A Unitree reseller reports that handstand and hind-leg stand are [not available on the Go2 Air](https://forum.mybotshop.de/t/unitree-go2-go2-air-software-update/1470).

**Changing keys:** the key is the first field of each row in `ACTIONS` (master values block). Any text without spaces or commas works, except the menu commands `m`, `q` and `t`. The script checks at start-up that keys are unique.

### What the actions look like

Rendered in a MuJoCo digital twin of the Go2 from joint motions recorded on a real Go2 Air. Actions marked "not mapped" can be added to this script's mapping (same remote button combos).

<table>
<tr><td align="center"><img src="docs/actions/damping.gif" height="120" alt="Damping (soft e-stop)"><br><code>0</code> Damping (soft e-stop)</td><td align="center"><img src="docs/actions/stand_up.gif" height="120" alt="Stand up / reset"><br><code>1</code> Stand up / reset</td><td align="center"><img src="docs/actions/sit_down.gif" height="120" alt="Sit Down"><br><code>2</code> Sit Down</td><td align="center"><img src="docs/actions/stretch.gif" height="120" alt="Stretch"><br><code>3</code> Stretch</td></tr>
<tr><td align="center"><img src="docs/actions/shake_hands.gif" height="120" alt="Shake Hands"><br><code>4</code> Shake Hands</td><td align="center"><img src="docs/actions/greet.gif" height="120" alt="Greet"><br><code>5</code> Greet</td><td align="center"><img src="docs/actions/love.gif" height="120" alt="Love"><br><code>6</code> Love</td><td align="center"><img src="docs/actions/reset_from_sit.gif" height="120" alt="Reset from sitting"><br><code>1</code> Reset from sitting</td></tr>
<tr><td align="center"><img src="docs/actions/pounce.gif" height="120" alt="Pounce"><br><code>pounce</code> Pounce</td><td align="center"><img src="docs/actions/jump_forward.gif" height="120" alt="Jump Forward"><br><code>jump</code> Jump Forward</td><td align="center"><img src="docs/actions/dance.gif" height="120" alt="Dance"><br><code>dance</code> Dance</td></tr>
<tr><td align="center"><img src="docs/actions/scrape.gif" height="120" alt="Scrape"><br><code>scrape</code> Scrape</td><td align="center"><img src="docs/actions/wiggle_hips.gif" height="120" alt="Wiggle hips"><br><code>wiggle</code> Wiggle hips</td><td align="center"><img src="docs/actions/roll_over.gif" height="120" alt="Roll over"><br><code>wallow</code> Roll over<br><sub>risky mode only; padded clear area</sub></td><td align="center"><img src="docs/actions/front_flip.gif" height="120" alt="Front flip"><br><code>frontflip</code> Front flip<br><sub>risky mode only; padded clear area</sub></td></tr>
</table>

## Safety modes

![Safety modes: risky includes move includes stationary includes freeze; 0 and 1 work in every mode](docs/safety_modes.png)

| Mode | What can be sent |
|---|---|
| `stationary` (default) | Moves in place: the stationary rows above, plus everything in `freeze` (below) |
| `move` | Jumping, dancing, walking modes and gaits, plus everything in `stationary` (each asks for an extra `yes`) |
| `risky` | Everything, including flips, handstand and two-leg moves. **Locked** unless `ALLOW_RISKY = True`; each risky action asks you to type `FLIP`. Only on a large padded clear area. |
| `freeze` | No body motion: head light, searchlight, obstacle avoidance on/off, buzzer |

- **`0` = Damping is allowed in every mode.** It makes the dog lower itself and go limp.
- **`1` = Reset / Stand up from a fall is also allowed in every mode**, including `freeze`, so the dog can always be brought back to standing. Note that this one does move the body.
- Each mode has to be approved by typing `yes`. `m` changes the mode and `q` quits.

## Using the menu

- **One action:** type its key, e.g. `4`.
- **Sequences:** type several keys separated by spaces or commas, e.g. `1 4 2 6`. The whole sequence is checked first: if any key is unknown or blocked in the current mode, nothing is sent. You confirm the sequence with `yes`, and after each action the script waits that action's `duration_s` before starting the next. Ctrl+C aborts.
- **Held postures:** Sit Down keeps the dog in that posture. In a sequence, the stand-up action from `RETURN_ACTION` (default: Reset / Stand up from a fall, L2+X) is inserted automatically after it. Locking Posture (L2+A) was removed in 1.3.1: it did nothing visible on our Go2 Air.
- **Timing one action:** `t KEY` (e.g. `t 4`) sends the action and measures how long the dog takes until you press Enter, so you can set its `duration_s`.
- On exit or Ctrl+C, the script sends neutral frames (no buttons) before it disconnects.
- Every message sent is logged with timestamps to `logs/` (git-ignored).

## Setup

```bash
brew install portaudio        # macOS only; needed by a dependency of the library
pip install -r requirements.txt
python3 go2_keyboard.py
```

**Try it on the digital twin first:** with [unitree-go2air-digital-twin](https://github.com/emmalieker/unitree-go2air-digital-twin) next to this repo, run `python run_with_twin.py` with your venv's Python (macOS and Windows; it starts the twin if none is running). Actions the twin does not simulate (flips, handstand, most gaits) are logged there as "not simulated".

Put the robot and the laptop on the same Wi-Fi network and **close the Unitree app**, because the robot accepts only one WebRTC client at a time. The script finds the robot automatically. If that fails, set `ROBOT_IP` or `SERIAL_NUMBER` in the master values at the top of the script.

## Configuration

Everything is set in the **MASTER VALUES** block at the top of `go2_keyboard.py`: connection, default mode, `ALLOW_RISKY` and its confirmation word, motion-mode read and fallback, Sport API numbers (`SPORT_ID`), press and tap durations, sequence options, and the action table `(key, label, buttons, mode class, how, duration_s)`. `duration_s` is set from `MEASURED_FINISH_S`: the time from the button press until the dog stopped moving, measured on a Go2 Air (2 recordings per action, 20 Hz body state). Dance is provisional (15 s; the 12 s recording ended mid-dance). Unlisted actions keep the estimate in the table.

## Author

Emma L. D. Lieker, 2026-12-11, version 1.3.1

## Acknowledgements

Thanks to ARAYA Inc., Tokyo, Japan, for letting me use their Unitree Go2 Air to develop and test these scripts.

## License and citation

[MIT](LICENSE). If you use this in your work, please cite it using [CITATION.cff](CITATION.cff) (GitHub's "Cite this repository" button).

## ⚠️ Disclaimer

Use at your own risk. Always keep a clear area around the robot and keep the physical remote in hand as an independent stop. This project is not affiliated with Unitree Robotics.
