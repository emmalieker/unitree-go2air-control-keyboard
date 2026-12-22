#!/usr/bin/env python3
"""
go2_keyboard.py - keyboard command menu for the Unitree Go2 robot dog over Wi-Fi,
with a safety MODE that limits which actions can be sent.

Modes (each mode also allows everything in the modes above it in this list,
except freeze, which allows only freeze-class actions)
  stationary : moves IN PLACE (no walking/jumping): shake hands, sit, stretch...
               plus everything in freeze.
  move       : walking, jumping, dancing and gaits. Each asks for an extra 'yes'.
  risky      : flips, handstand, standing on two legs, free jump. Locked unless
               ALLOW_RISKY = True. Each one asks you to type RISKY_CONFIRM_WORD.
               Only on a large PADDED clear area, never in the office.
  freeze     : NO body motion. Only light, obstacle avoidance and buzzer.
  In every mode, key 0 = Damping (L2+B), the soft emergency stop.

How it works
  - Approve the mode by typing 'yes'.
  - Type an action KEY (first column of ACTIONS), e.g. 4 = Shake Hands, l = light on,
    or a sequence of keys separated by spaces, e.g. "1 4 2 1 6"
    (each action waits its duration_s before the next one starts).
  - 'm' = change mode (needs 'yes' again), 't KEY' = time one action, 'q' = quit.
  - Actions are sent as virtual controller presses on rt/wirelesscontroller
    (same as pressing the buttons on the remote), via the light API, or as a
    Sport API request ("api:<name>"). The Sport API number depends on the dog's
    motion mode ("normal" or "mcf"), read once at start with the read-only
    motion_switcher CheckMode request (api 1001; it never changes the mode).
  - Ctrl+C / quit: neutral frames (no buttons) are sent, then disconnect.
  - Everything sent is logged with timestamps in LOG_DIR.

ACTIONS is exhaustive: every remote combo and Sport API action we know of.
Rows that are commented out have NOT been tested on our Go2 Air (firmware V1.1.11),
except Standing Mode (Select) and Locking Posture / prone (L2+A): both were tested
and do nothing visible on our Air, so they are commented out as well.
Tested and working on our Go2 Air (2026-12-18, normal mode): Scrape, Wiggle hips (stationary),
Wallow / roll over, Front flip (risky). Left/right/back flip and Handstand did nothing.
Not yet tested on our Go2 Air (update after testing on a padded, clear area):
  move   : Keep Walking (double tap), Running, Stair Climbing 1 and 2, Endurance,
           Walk unlock (Start), and the API gaits (Economic, Static walk, Trot run,
           Classic walk, Free walk, Cross step, Cross walk, One-sided step,
           Moon walk, Bound, Lead follow, Free avoid)
  stationary (API): Balance stand, Stand up, Rise from sit, Content,
           Dance 2, Pose, Body tilt (Euler)
  risky  : Left flip, Right flip, Back flip, Handstand,
           Walk upright / back stand, Stand out, Free jump
  freeze : Avoidance on/off, Buzzer, Auto recovery, Avoid mode, Speed level,
           LED colours (white, red, yellow, blue, green, purple; VUI 1007)
Sources for the Sport API numbers:
  https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/go2/sport/sport_api.hpp
  https://github.com/legion1581/unitree_webrtc_connect/blob/master/unitree_webrtc_connect/constants.py
A Unitree reseller reports handstand and hind-leg stand are not available on the
Go2 Air: https://forum.mybotshop.de/t/unitree-go2-go2-air-software-update/1470

Safety: clear area, nobody near the dog, physical remote in hand
(L2+B = soft stop on the remote too). Unitree app closed.

Requires: pip install -r requirements.txt   (macOS: brew install portaudio first)
Run:      python3 go2_keyboard.py
Twin:     ./run_with_twin.sh   (start the twin first: mjpython go2_twin.py)

Author: Emma L. D. Lieker, 2026-12-09 (1.3.1: 2026-12-11; 1.3.2: 2026-12-22, 1.4.0: 2026-12-22), Version 1.4.0
"""

# =============================================================================
# MASTER VALUES  (edit only this block; everything below derives from it)
# =============================================================================
CONN_METHOD    = "LocalSTA"              # "LocalSTA" (home Wi-Fi) or "LocalAP"
ROBOT_IP       = None                    # None = auto-discover on the network; or "192.168.x.y"
SERIAL_NUMBER  = None                    # optional: your dog's serial number, if several robots are on the network
DISCOVERY_S    = 3
DEFAULT_MODE   = "stationary"            # "stationary" | "move" | "risky" | "freeze"
CONFIRM_MOVE   = True                    # extra 'yes' before each move-class action
ALLOW_RISKY    = False                   # False = risky mode cannot be chosen at all
RISKY_CONFIRM_WORD = "FLIP"              # typed (exactly) before EACH risky action
CHECK_MOTION_MODE  = True                # read the motion mode once at start (read-only, api 1001)
MOTION_MODE_FALLBACK = "normal"          # used if the read fails: "normal" | "mcf"
UNMEASURED_WAIT_S  = 5.0                 # sequence wait for actions with duration_s = None
SEQUENCE_EXTRA_S = 0.0                   # added to every duration_s in a sequence (+ = safer, - = snappier)
# MEASURED_FINISH_S: seconds from the START of the press until the dog has finished
# (last body motion), max of 2 recordings per action on the Go2 Air, 2026-12-03
# (unitree-go2air-digital-twin/data/actions, 20 Hz sportmodestate). They replace
# duration_s in ACTIONS: duration_s = finish - (PRESS_S + NEUTRAL_TAIL_S), i.e. counted
# from the end of sending. Actions not listed keep the duration_s in ACTIONS (fallback).
MEASURED_FINISH_S = {
    "Sit Down":                     1.2,
    "Reset / Stand up from a fall": 1.2,
    "DAMPING - soft emergency stop": 1.5,
    # "Locking Posture / prone":      0.3,   # barely moves on the Air  # REMOVED 2026-12-11: no visible effect on our Go2 Air
    "Stretch":                      3.9,
    "Shake Hands":                  4.5,
    "Love":                         5.9,
    "Greet":                        6.7,
    "Pounce":                       3.9,
    "Jump Forward":                 4.9,
    "Dance":                       16.5,   # 2026-12-18 20 s recording (old 12 s takes were cut)
    "Scrape (API)":                 7.1,
    "Wiggle hips (API)":            5.8,
    "Wallow / roll over (API)":     5.5,
    "Front flip":                   3.8,
}
CONFIRM_SEQUENCE = True                  # 'yes' before running a sequence of 2+ actions
MAX_SEQUENCE   = 20                      # longest allowed sequence

PRESS_S        = 0.5                     # normal press duration
LONG_PRESS_S   = 3.5                     # for "long press" actions
TAP_S          = 0.15                    # duration of each tap in multi-tap actions
TAP_GAP_S      = 0.25                    # pause between taps
SEND_HZ        = 20                      # frames per second (real remote ~20 Hz)
NEUTRAL_LEAD_S = 0.3                     # neutral frames before an action
NEUTRAL_TAIL_S = 0.5                     # neutral frames after an action
LIGHT_ON_LEVEL = 10                      # 0..10 for the light-API actions
LED_TIME_S     = 10                      # seconds an LED colour stays on (VUI 1007 "time")

# Sport API name -> number in each motion mode (None = not in that mode's list).
# normal = unitree_webrtc_connect SPORT_CMD; mcf = unitree_sdk2 / SPORT_CMD_MCF.
SPORT_ID = {
    "BalanceStand":   {"normal": 1002, "mcf": 1002}, "StandUp":      {"normal": 1004, "mcf": 1004},
    "Euler":          {"normal": 1007, "mcf": 1007}, "RiseSit":      {"normal": 1010, "mcf": 1010},
    "SpeedLevel":     {"normal": 1015, "mcf": 1015}, "Content":      {"normal": 1020, "mcf": 1020},
    "Wallow":         {"normal": 1021, "mcf": None}, "Dance2":       {"normal": 1023, "mcf": 1023},
    "Pose":           {"normal": 1028, "mcf": 1028}, "Scrape":       {"normal": 1029, "mcf": 1029},
    "FrontFlip":      {"normal": 1030, "mcf": 1030}, "WiggleHips":   {"normal": 1033, "mcf": None},
    "EconomicGait":   {"normal": 1035, "mcf": 1063}, "StandOut":     {"normal": 1039, "mcf": None},
    "LeftFlip":       {"normal": 1042, "mcf": 2041}, "RightFlip":    {"normal": 1043, "mcf": None},
    "BackFlip":       {"normal": 1044, "mcf": 2043}, "CrossWalk":    {"normal": 1051, "mcf": None},
    "StaticWalk":     {"normal": None, "mcf": 1061}, "TrotRun":      {"normal": None, "mcf": 1062},
    "HandStand":      {"normal": 1301, "mcf": 2044}, "CrossStep":    {"normal": 1302, "mcf": 2051},
    "OnesidedStep":   {"normal": 1303, "mcf": None}, "Bound":        {"normal": 1304, "mcf": 2046},
    "MoonWalk":       {"normal": 1305, "mcf": None}, "FreeWalk":     {"normal": 1045, "mcf": 2045},
    "LeadFollow":     {"normal": 1045, "mcf": 2056}, "FreeJump":     {"normal": None, "mcf": 2047},
    "FreeAvoid":      {"normal": None, "mcf": 2048}, "ClassicWalk":  {"normal": None, "mcf": 2049},
    "WalkUpright":    {"normal": None, "mcf": 2050}, "SetAutoRecovery": {"normal": None, "mcf": 2054},
    "SwitchAvoidMode": {"normal": None, "mcf": 2058},
}   # normal 1045 is listed twice (FreeWalk, LeadFollow) in the library: unverified

# Action table: (key, label, buttons, mode class, how, duration_s)
#   key     : what you type in the menu (any text without spaces/commas; not m, q, t).
#             Edit freely - the menu, sequences and timing all use these keys.
#   buttons : list of names from KEYS_BITMAP ([] for API actions)
#   class   : "always" (allowed in every mode) | "stationary" | "move" | "risky" | "freeze"
#   how     : "press" | "long" | "taps:N" | "light:LEVEL" | "led:<colour>" | "api:<SPORT_ID name>"
#   duration_s : how long the dog needs to FINISH the action after the press ends.
#                In a sequence the next action starts after this time.
#                None = not measured yet (UNMEASURED_WAIT_S is used).
#                Measure with "t KEY" in the menu.
# Commented-out rows: NOT yet tested on our Go2 Air. Un-comment after testing.
ACTIONS = [
    # --- always available -------------------------------------------------------
    ("0",         "DAMPING - soft emergency stop",  ["L2", "B"],        "always",     "press",  2.0),
    ("1",         "Reset / Stand up from a fall",   ["L2", "X"],        "always",     "press",  1.5),
    # --- stationary: moves in place ---------------------------------------------
    ("2",         "Sit Down",                       ["R1", "B"],        "stationary", "press",  1.0),
    ("3",         "Stretch",                        ["R2", "A"],        "stationary", "press",  4.0),
    ("4",         "Shake Hands",                    ["R2", "B"],        "stationary", "press",  4.0),
    ("5",         "Greet",                          ["L1", "A"],        "stationary", "press",  7.0),
    ("6",         "Love",                           ["R2", "Y"],        "stationary", "press",  5.5),
    # ("p",         "Locking Posture / prone",        ["L2", "A"],        "stationary", "press",  1.0),  # tested: no visible effect on our Air (removed 2026-12-11)
    # ("s",       "Standing Mode",                  ["Select"],         "stationary", "press",  1.5),  # tested 2026-11-27: no visible effect
    # ("bal",     "Balance stand (API)",            [],                 "stationary", "api:BalanceStand", None),
    # ("up",      "Stand up (API)",                 [],                 "stationary", "api:StandUp",      None),
    # ("rise",    "Rise from sit (API)",            [],                 "stationary", "api:RiseSit",      None),
    # ("content", "Content (API)",                  [],                 "stationary", "api:Content",      None),
    ("scrape",    "Scrape (API)",                   [],                 "stationary", "api:Scrape",       None),  # worked 2026-12-18
    ("wiggle",    "Wiggle hips (API)",              [],                 "stationary", "api:WiggleHips",   None),  # worked 2026-12-18
    # ("dance2",  "Dance 2 (API)",                  [],                 "stationary", "api:Dance2",       None),
    # ("pose",    "Pose mode (exit: StopMove)",     [],                 "stationary", "api:Pose",         None),
    # ("euler",   "Body tilt (API, level pose)",    [],                 "stationary", "api:Euler",        None),
    # --- move: whole words on purpose, so they are not typed by accident ---------
    ("pounce",    "Pounce",                         ["R1", "X"],        "move",       "press",  3.0),
    ("jump",      "Jump Forward",                   ["R1", "A"],        "move",       "press",  3.0),
    ("dance",     "Dance",                          ["L1", "B"],        "move",       "press", 10.0),
    # ("walk",      "Unlock / Walking Mode",          ["Start"],          "move",       "press",  1.0),
    # ("walk2",     "Keep Walking Mode (double tap)", ["Start"],          "move",       "taps:2", 1.0),
    # ("run",       "Running Mode",                   ["L2", "Start"],    "move",       "press",  1.0),
    # ("stairs1",   "Stair Climbing Mode 1",          ["Right", "Start"], "move",       "press",  1.0),
    # ("stairs2",   "Stair Climbing Mode 2",          ["Left", "Start"],  "move",       "press",  1.0),
    # ("endurance", "Endurance Mode",                 ["L1", "Select"],   "move",       "press",  1.0),
    # ("econ",      "Economic gait (API)",            [],                 "move",       "api:EconomicGait", None),
    # ("static",    "Static walk (API, mcf)",         [],                 "move",       "api:StaticWalk",   None),
    # ("trot",      "Trot run (API, mcf)",            [],                 "move",       "api:TrotRun",      None),
    # ("classic",   "Classic walk (API, mcf)",        [],                 "move",       "api:ClassicWalk",  None),
    # ("freewalk",  "Free walk (API)",                [],                 "move",       "api:FreeWalk",     None),
    # ("crossstep", "Cross step (API)",               [],                 "move",       "api:CrossStep",    None),
    # ("crosswalk", "Cross walk (API, normal)",       [],                 "move",       "api:CrossWalk",    None),
    # ("oneside",   "One-sided step (API, normal)",   [],                 "move",       "api:OnesidedStep", None),
    # ("moonwalk",  "Moon walk (API, normal)",        [],                 "move",       "api:MoonWalk",     None),
    # ("bound",     "Bound gait (API)",               [],                 "move",       "api:Bound",        None),
    # ("lead",      "Lead follow (API)",              [],                 "move",       "api:LeadFollow",   None),
    # ("freeavoid", "Free avoid (API, mcf)",          [],                 "move",       "api:FreeAvoid",    None),
    # --- risky: needs ALLOW_RISKY = True and the typed word; padded area only -----
    ("wallow",    "Wallow / roll over (API)",       [],                 "risky",      "api:Wallow",       None),  # worked 2026-12-18
    ("frontflip", "Front flip",                     [],                 "risky",      "api:FrontFlip",    None),  # worked 2026-12-18
    # ("leftflip",  "Left flip",                      [],                 "risky",      "api:LeftFlip",     None),
    # ("rightflip", "Right flip (normal only)",       [],                 "risky",      "api:RightFlip",    None),
    # ("backflip",  "Back flip",                      [],                 "risky",      "api:BackFlip",     None),
    # ("handstand", "Handstand (Air: reported N/A)",  [],                 "risky",      "api:HandStand",    None),
    # ("upright",   "Walk upright / back stand",      [],                 "risky",      "api:WalkUpright",  None),
    # ("standout",  "Stand out (normal only)",        [],                 "risky",      "api:StandOut",     None),
    # ("freejump",  "Free jump (mcf)",                [],                 "risky",      "api:FreeJump",     None),
    # --- freeze: no body motion --------------------------------------------------
    ("l",         "Head light ON (API)",            [],                 "freeze",     f"light:{LIGHT_ON_LEVEL}", 0.3),
    ("ll",        "Head light OFF (API)",           [],                 "freeze",     "light:0", 0.3),
    ("lll",       "Searchlight switch",             ["L2", "Select"],   "freeze",     "press",  0.5),
    # LED colours: the six the Go2 manual uses as status lights (cyan is in the library's list, not in
    # the manual). Colour request VUI 1007 as in unitree_webrtc_connect VUI_COLOR. No body motion.
    # ("cw",      "LED white",                      [],                 "freeze",     "led:white",  0.3),
    # ("cr",      "LED red",                        [],                 "freeze",     "led:red",    0.3),
    # ("cy",      "LED yellow",                     [],                 "freeze",     "led:yellow", 0.3),
    # ("cb",      "LED blue",                       [],                 "freeze",     "led:blue",   0.3),
    # ("cg",      "LED green",                      [],                 "freeze",     "led:green",  0.3),
    # ("cp",      "LED purple",                     [],                 "freeze",     "led:purple", 0.3),
    # ("+",       "Avoidance ON",                   ["X"],              "freeze",     "press",  0.5),
    # ("-",       "Avoidance OFF (long press)",     ["Y"],              "freeze",     "long",   0.5),
    # ("b",       "Buzzer switch (3 taps)",         ["F1"],             "freeze",     "taps:3", 1.0),
    # ("autorec", "Auto recovery on (API, mcf)",    [],                 "freeze",     "api:SetAutoRecovery", None),
    # ("avoidm",  "Switch avoid mode (API, mcf)",   [],                 "freeze",     "api:SwitchAvoidMode", None),
    # ("speed",   "Speed level (API)",              [],                 "freeze",     "api:SpeedLevel",      None),
]
# Parameters for API actions that need them (sent as "parameter").
API_PARAMS     = {"Euler": {"x": 0.0, "y": 0.0, "z": 0.0}, "SpeedLevel": {"data": 1},
                  "HandStand": {"data": True}, "WalkUpright": {"data": True},
                  "SetAutoRecovery": {"data": True}, "FreeWalk": {"data": True},
                  "FreeAvoid": {"data": True}, "ClassicWalk": {"data": True},
                  "StaticWalk": {"data": True}, "TrotRun": {"data": True},
                  "EconomicGait": {"data": True}, "CrossStep": {"data": True},
                  "Bound": {"data": True}, "FreeJump": {"data": True},
                  "LeadFollow": {"data": True}}
# Actions that leave the dog in a HELD posture: in a sequence, the named action
# is inserted automatically before the next step so the dog stands up again.
# Tested 2026-11-27: Standing Mode does NOT stand the dog up from sitting;
# Stand up from a fall (L2+X) does.
RETURN_ACTION  = {"Sit Down": "Reset / Stand up from a fall",
                  # "Locking Posture / prone": "Reset / Stand up from a fall",  # REMOVED 2026-12-11
                  }

MODE_TEXT = {
    "stationary": "Moves IN PLACE only: stand up, sit, stretch, shake hands, greet, love. "
                  "No walking, jumping or dancing. The body and legs WILL move.",
    "move":       "Pounce, Jump Forward, Dance, walking/running modes and gaits, plus "
                  "everything in stationary and freeze. The dog can leave its spot. Use only "
                  "in a large clear area. Each of these asks for an extra 'yes'.",
    "risky":      "EVERYTHING, including flips, handstand and standing on two legs. Only on "
                  "a large PADDED clear area, never indoors among furniture. Each risky "
                  "action asks you to type " + repr(RISKY_CONFIRM_WORD) + ".",
    "freeze":     "NO body motion. Only the light, obstacle avoidance and buzzer can be "
                  "sent. The dog will not move its legs or body.",
}
KEYS_BITMAP    = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F2",
                  "A", "B", "X", "Y", "Up", "Right", "Down", "Left"]  # bits 0..15
LOG_DIR        = "logs"                  # relative = next to this script
# =============================================================================

import os
import sys
import csv
import json
import time
import asyncio
import logging
from datetime import datetime

try:
    from unitree_webrtc_connect import (UnitreeWebRTCConnection,
                                        WebRTCConnectionMethod, discover_ip_sn)
except ImportError:
    sys.exit("Missing library. Install it with:  pip install unitree_webrtc_connect")

# ---- Derived values ---------------------------------------------------------
logging.basicConfig(level=logging.FATAL)
_MODES     = ["freeze", "stationary", "move", "risky"]  # increasing permission
_MODE_MENU = ["stationary", "move", "risky", "freeze"]   # display order (freeze last)
_CLASSES   = ["always"] + _MODES
_RESERVED  = {"m", "q", "t"}
_METHOD    = getattr(WebRTCConnectionMethod, CONN_METHOD)
_DT        = 1.0 / SEND_HZ
_TOPIC_WC  = "rt/wirelesscontroller"
_TOPIC_VUI = "rt/api/vui/request"
_TOPIC_ST  = "rt/lf/sportmodestate"
_TOPIC_SPORT = "rt/api/sport/request"
_TOPIC_MS  = "rt/api/motion_switcher/request"
_MS_CHECK  = 1001                                      # CheckMode: read-only
_LOG_DIR   = LOG_DIR if os.path.isabs(LOG_DIR) else os.path.join(os.path.dirname(os.path.abspath(__file__)), LOG_DIR)
_LOG_PATH  = os.path.join(_LOG_DIR, f"go2_keyboard_{datetime.now():%Y%m%d_%H%M%S}.csv")
_NEUTRAL   = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
_DIM, _RED, _RST = "\033[2m", "\033[1;31m", "\033[0m"
_T0        = time.monotonic()
_state     = {}
_motion    = {"mode": MOTION_MODE_FALLBACK, "source": "fallback"}


def keys_mask(names):
    bad = [n for n in names if n not in KEYS_BITMAP]
    if bad:
        sys.exit(f"Unknown button name(s) {bad} in ACTIONS. Use names from KEYS_BITMAP.")
    return sum(1 << KEYS_BITMAP.index(n) for n in names)


# Measured finish times -> duration_s (counted from the end of sending).
_UNKNOWN = set(MEASURED_FINISH_S) - {r[1] for r in ACTIONS}
if _UNKNOWN:
    sys.exit(f"MEASURED_FINISH_S: labels not in ACTIONS: {sorted(_UNKNOWN)}")
ACTIONS = [r[:-1] + (round(max(0.0, MEASURED_FINISH_S[r[1]] - PRESS_S - NEUTRAL_TAIL_S), 2),)
           if r[1] in MEASURED_FINISH_S else r for r in ACTIONS]

# Validate the table once at start-up and build lookups.
_BY_KEY, _BY_LABEL = {}, {}
for _row in ACTIONS:
    _key, _lab, _btn, _cls, _how, _dur = _row
    _k = _key.lower()
    if not _k or any(c in _k for c in " ,") or _k in _RESERVED:
        sys.exit(f"Action {_lab!r}: key {_key!r} is not allowed (no spaces/commas; not m, q, t)")
    if _k in _BY_KEY:
        sys.exit(f"Key {_key!r} is used twice ({_BY_KEY[_k][1]!r} and {_lab!r})")
    if _cls not in _CLASSES:
        sys.exit(f"Action {_lab!r}: unknown class {_cls!r}")
    keys_mask(_btn)
    if _how.startswith("api:") and _how[4:] not in SPORT_ID:
        sys.exit(f"Action {_lab!r}: {_how!r} is not a name in SPORT_ID")
    _BY_KEY[_k], _BY_LABEL[_lab] = _row, _row
for _k, _v in RETURN_ACTION.items():
    if _k not in _BY_LABEL or _v not in _BY_LABEL:
        sys.exit(f"RETURN_ACTION: {_k!r} -> {_v!r} must both be labels in ACTIONS")
if DEFAULT_MODE not in _MODES:
    sys.exit(f"DEFAULT_MODE must be one of {_MODE_MENU}")
if DEFAULT_MODE == "risky" and not ALLOW_RISKY:
    sys.exit("DEFAULT_MODE is 'risky' but ALLOW_RISKY is False.")
if MOTION_MODE_FALLBACK not in ("normal", "mcf"):
    sys.exit("MOTION_MODE_FALLBACK must be 'normal' or 'mcf'")
_ESTOP = next((r for r in ACTIONS if r[3] == "always"), None)


def allowed(cls, mode):
    if cls == "always":
        return True
    if mode == "freeze":                       # freeze allows only freeze-class actions
        return cls == "freeze"
    if cls == "risky" and not ALLOW_RISKY:
        return False
    return _MODES.index(cls) <= _MODES.index(mode)


def wait_of(dur):
    return UNMEASURED_WAIT_S if dur is None else dur


def sport_id(name):
    """Sport API number for the dog's motion mode, or None if that mode has none."""
    return SPORT_ID[name].get(_motion["mode"])


# ---- Sending ----------------------------------------------------------------
class Sender:
    def __init__(self, conn, log):
        self.ps, self.log = conn.datachannel.pub_sub, log

    def _log(self, topic, data, note):
        self.log.writerow([f"{time.monotonic() - _T0:.6f}",
                           datetime.now().isoformat(timespec="milliseconds"),
                           topic, json.dumps(data), note])

    async def hold(self, keys, seconds, note):
        frame = {**_NEUTRAL, "keys": keys}
        for _ in range(max(1, round(seconds * SEND_HZ))):
            self.ps.publish_without_callback(_TOPIC_WC, frame)
            self._log(_TOPIC_WC, frame, note)
            await asyncio.sleep(_DT)

    async def neutral(self, seconds, note="neutral"):
        await self.hold(0, seconds, note)

    async def light(self, level, note):
        req = {"api_id": 1005, "parameter": {"brightness": level}}
        self._log(_TOPIC_VUI, req, note)
        await asyncio.wait_for(self.ps.publish_request_new(_TOPIC_VUI, req), timeout=5)

    async def led(self, colour, note):
        req = {"api_id": 1007, "parameter": {"color": colour, "time": LED_TIME_S}}
        self._log(_TOPIC_VUI, req, note)
        await asyncio.wait_for(self.ps.publish_request_new(_TOPIC_VUI, req), timeout=5)

    async def api(self, name, note):
        api_id = sport_id(name)
        if api_id is None:
            print(f"  '{name}' has no Sport API number in motion mode "
                  f"'{_motion['mode']}'. Nothing sent.")
            self._log(_TOPIC_SPORT, {"name": name}, f"{note} (no id in {_motion['mode']}, not sent)")
            return
        req = {"api_id": api_id}
        if name in API_PARAMS:
            req["parameter"] = API_PARAMS[name]
        self._log(_TOPIC_SPORT, req, note)
        try:
            resp = await asyncio.wait_for(self.ps.publish_request_new(_TOPIC_SPORT, req), timeout=5)
            code = ((resp or {}).get("data", {}).get("header", {}).get("status", {}) or {}).get("code")
            if code not in (None, 0):
                print(f"  dog answered code {code} (not accepted?)")
            self._log(_TOPIC_SPORT, {"reply_code": code}, f"{note} (reply)")
        except asyncio.TimeoutError:
            print("  no reply from the dog within 5 s")

    async def run(self, label, buttons, how):
        if how.startswith("light:"):
            return await self.light(int(how.split(":")[1]), label)
        if how.startswith("led:"):
            return await self.led(how[4:], label)
        if how.startswith("api:"):
            return await self.api(how[4:], label)
        mask = keys_mask(buttons)
        await self.neutral(NEUTRAL_LEAD_S)
        if how == "press":
            await self.hold(mask, PRESS_S, label)
        elif how == "long":
            await self.hold(mask, LONG_PRESS_S, label)
        elif how.startswith("taps:"):
            for _ in range(int(how.split(":")[1])):
                await self.hold(mask, TAP_S, label)
                await self.neutral(TAP_GAP_S)
        await self.neutral(NEUTRAL_TAIL_S)


# ---- UI ---------------------------------------------------------------------
async def ask(prompt):
    # input() in a thread keeps the WebRTC connection alive while waiting
    return (await asyncio.to_thread(input, prompt)).strip().lower()


async def approve_mode(mode):
    print(f"\n=== MODE: {mode.upper()} ===\n{MODE_TEXT[mode]}")
    return await ask(f"Type 'yes' to approve mode '{mode}': ") == "yes"


async def choose_mode(current):
    print("\nModes:")
    for i, m in enumerate(_MODE_MENU, 1):
        lock = "  (LOCKED: ALLOW_RISKY = False)" if m == "risky" and not ALLOW_RISKY else ""
        print(f"  {i} = {m:<10} {MODE_TEXT[m]}{lock}")
    a = await ask(f"Choose 1-{len(_MODE_MENU)} (Enter = keep '{current}'): ")
    new = _MODE_MENU[int(a) - 1] if a.isdigit() and 1 <= int(a) <= len(_MODE_MENU) else current
    if new == "risky" and not ALLOW_RISKY:
        print("Risky mode is locked. Set ALLOW_RISKY = True in the master values (padded area only).")
        return current
    return new if await approve_mode(new) else current


async def confirm_risky(labels):
    """Each risky action needs the typed word. Returns True if confirmed."""
    a = (await asyncio.to_thread(input, f"{_RED}RISKY: {', '.join(labels)}. Padded clear area, "
                                 f"nobody near? Type {RISKY_CONFIRM_WORD} to send: {_RST}")).strip()
    return a == RISKY_CONFIRM_WORD


def show_menu(mode):
    st = _state
    status = (f"dog: mode={st.get('mode')} body_height={st.get('body_height')}"
              if st else "dog: (no state yet)")
    print(f"\n--- Current mode: {mode.upper()} | {status} | motion mode: "
          f"{_motion['mode']} ({_motion['source']}) ---")
    for key, label, buttons, cls, how, dur in ACTIONS:
        if how.startswith("api:"):
            n = sport_id(how[4:])
            btn = f"API {n}" if n else "API (none)"
        else:
            btn = "+".join(buttons) if buttons else "API"
        d = "  ?s" if dur is None else f"{dur:>4.1f}s"
        line = f" {key:>9}  {label:<32} {btn:<14} {d} [{cls}]"
        if cls == "always":
            print(f"{_RED}{line}{_RST}")
        else:
            print(line if allowed(cls, mode) else f"{_DIM}{line}  (blocked){_RST}")
    print("  type a key, or a sequence like '1 4 2 1 6'   t KEY = time an action   "
          "m = change mode   q = quit")


async def time_action(s, key, mode):
    """'t KEY': send that action, you press Enter when the dog has finished.
    Prints the measured duration_s to copy into ACTIONS."""
    row = _BY_KEY.get(key)
    if not row:
        print("Usage: t KEY   (e.g. 't 4' times Shake Hands)")
        return
    _, label, buttons, cls, how, dur = row
    if not allowed(cls, mode):
        print(f"BLOCKED: '{label}' needs mode '{cls}'.")
        return
    if cls == "risky" and not await confirm_risky([label]):
        return
    if cls == "move" and CONFIRM_MOVE and \
            await ask(f"'{label}' can make the dog leave its spot. Area clear? 'yes': ") != "yes":
        return
    print(f"Timing '{label}' (current duration_s = {dur}). Press Enter when the dog has FINISHED.")
    await s.run(label, buttons, how)
    t_end_press = time.monotonic()
    await ask("")
    measured = time.monotonic() - t_end_press
    print(f"  measured: {measured:.1f}s after the press ended -> set duration_s for "
          f"'{label}' to about {measured:.1f}")
    s._log("-", {"timed": label, "duration_s": round(measured, 2)}, "timing")


def on_state(msg):
    d = msg.get("data", {}) if isinstance(msg, dict) else {}
    _state.update(mode=d.get("mode"), body_height=d.get("body_height"))


async def read_motion_mode(conn):
    """Read-only: motion_switcher CheckMode (api 1001) -> 'normal' / 'mcf' / other name."""
    if not CHECK_MOTION_MODE:
        return
    try:
        resp = await asyncio.wait_for(conn.datachannel.pub_sub.publish_request_new(
            _TOPIC_MS, {"api_id": _MS_CHECK}), timeout=5)
        name = json.loads(resp["data"]["data"]).get("name")
        if name:
            _motion.update(mode=name if name in ("normal", "mcf") else name, source="read from dog")
    except Exception as e:                           # twin, timeout, unexpected reply
        print(f"Motion mode could not be read ({type(e).__name__}); using '{MOTION_MODE_FALLBACK}'.")
    if _motion["mode"] not in ("normal", "mcf"):
        print(f"Motion mode is '{_motion['mode']}': Sport API actions will not be sent "
              f"(numbers are known only for 'normal' and 'mcf').")
    print(f"Motion mode: {_motion['mode']} ({_motion['source']})")


def resolve_ip():
    if CONN_METHOD != "LocalSTA" or ROBOT_IP:
        return ROBOT_IP
    found = discover_ip_sn(timeout=DISCOVERY_S, device_type="Go2", sn=SERIAL_NUMBER) or {}
    if SERIAL_NUMBER:
        if SERIAL_NUMBER in found:
            return found[SERIAL_NUMBER]
        sys.exit("That serial number was not found on the network. Set ROBOT_IP instead.")
    if len(found) == 1:
        return next(iter(found.values()))
    if not found:
        sys.exit("No Go2 found on the network. Set ROBOT_IP (see your router's device list).")
    sys.exit(f"Several robots found: {found}. Set SERIAL_NUMBER or ROBOT_IP.")


def build_steps(tokens):
    """Keys -> list of ACTIONS rows, with stand-up steps inserted after held postures."""
    rows = [_BY_KEY[t] for t in tokens]
    out = []
    for k, row in enumerate(rows):
        out.append(row)
        ret = RETURN_ACTION.get(row[1])
        nxt = rows[k + 1] if k + 1 < len(rows) else None
        if ret and nxt is not None and nxt[1] != ret and nxt[3] != "always":
            out.append(_BY_LABEL[ret])
    return out


async def main():
    os.makedirs(_LOG_DIR, exist_ok=True)
    mode = DEFAULT_MODE
    if not await approve_mode(mode):
        sys.exit("Mode not approved. Nothing was sent.")
    ip = resolve_ip()
    print(f"Connecting via {CONN_METHOD} to {ip}...")
    conn = UnitreeWebRTCConnection(_METHOD, ip=ip)
    await conn.connect()
    conn.datachannel.pub_sub.subscribe(_TOPIC_ST, on_state)
    await read_motion_mode(conn)
    with open(_LOG_PATH, "w", newline="") as fh:
        log = csv.writer(fh)
        log.writerow(["t_s", "wall_time", "topic", "data_json", "note"])
        log.writerow([f"{time.monotonic() - _T0:.6f}", datetime.now().isoformat(),
                      "-", "-", f"mode approved: {mode}; motion mode {_motion['mode']} ({_motion['source']})"])
        s = Sender(conn, log)
        try:
            while True:
                show_menu(mode)
                a = await ask("Key(s): ")
                if a == "q":
                    break
                if a == "m":
                    new = await choose_mode(mode)
                    if new != mode:
                        log.writerow([f"{time.monotonic() - _T0:.6f}",
                                      datetime.now().isoformat(), "-", "-",
                                      f"mode approved: {new}"])
                    mode = new
                    continue
                if a == "t" or a.startswith("t "):
                    await time_action(s, a[1:].strip(), mode)
                    continue
                # One key or a sequence of keys, e.g. "1 4 2 1 6" (spaces or commas)
                tokens = a.replace(",", " ").split()
                if not tokens:
                    continue
                unknown = [t for t in tokens if t not in _BY_KEY]
                if unknown:
                    print(f"Unknown key(s): {unknown}. Nothing sent.")
                    continue
                if len(tokens) > MAX_SEQUENCE:
                    print(f"Sequence too long ({len(tokens)}); max is {MAX_SEQUENCE}.")
                    continue
                steps = build_steps(tokens)
                blocked = [f"{r[0]} {r[1]} [{r[3]}]" for r in steps if not allowed(r[3], mode)]
                if blocked:
                    print(f"BLOCKED in mode '{mode}': {', '.join(blocked)}. "
                          f"Nothing sent. Use 'm' to change mode.")
                    continue
                movers = [r[1] for r in steps if r[3] in ("move", "risky")]
                risky = [r[1] for r in steps if r[3] == "risky"]
                if len(steps) > 1:
                    print("Sequence: " + "  ->  ".join(f"{r[0]} {r[1]}" for r in steps))
                if risky and not await confirm_risky(risky):
                    print("Not sent.")
                    continue
                if movers and CONFIRM_MOVE and await ask(
                        f"{', '.join(movers)} can make the dog leave its spot. "
                        f"Area clear? Type 'yes': ") != "yes":
                    print("Not sent.")
                    continue
                if len(steps) > 1 and CONFIRM_SEQUENCE and \
                        await ask("Type 'yes' to run this sequence: ") != "yes":
                    print("Not sent.")
                    continue
                for i, (key, label, buttons, cls, how, dur) in enumerate(steps):
                    if cls == "always":
                        print(f"{_RED}Sending {label}{_RST}")
                    else:
                        print(f"Sending: {label}" + (f"  ({i + 1}/{len(steps)})"
                                                     if len(steps) > 1 else ""))
                    await s.run(label, buttons, how)
                    if i < len(steps) - 1:
                        wait = max(0.0, wait_of(dur) + SEQUENCE_EXTRA_S)
                        print(f"  waiting {wait:.1f}s for '{label}' to finish (Ctrl+C aborts)...")
                        await s.neutral(wait, "sequence gap")
        except (KeyboardInterrupt, asyncio.CancelledError):
            print("\nInterrupted.")
        finally:
            print("Sending neutral frames and disconnecting...")
            try:
                await s.neutral(NEUTRAL_TAIL_S, "neutral (exit)")
            except Exception:
                pass
            await conn.disconnect()
    print(f"Log: {_LOG_PATH}")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nStopped.")
