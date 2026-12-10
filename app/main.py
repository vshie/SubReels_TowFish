from __future__ import annotations

from flask import Flask, jsonify, request, send_file
import asyncio
import collections
import errno
import json
import os
import glob
import subprocess
import copy
from datetime import datetime
import logging
import time
import requests
import threading
import math
import queue
import websockets
import csv
import re
from datetime import timezone
from websockets.exceptions import ConnectionClosed

import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402  (after require_version)

import usb_storage
import photogrammetry_meta
import towed_position
import delphis
from mavlink_params import (
    BOAT_MAVTYPES,
    LOCAL_MAVLINK2REST_URL,
    ParamClient,
    ParamReadError,
    discover_autopilot,
)
from mavlink_writer import (
    MavlinkWriter,
    get_default_writer,
    MODE_STABILIZE,
    MODE_ALT_HOLD,
    MODE_MANUAL,
    Z_CHANNEL,
    Z_PWM_ASCEND,
    Z_PWM_DESCEND,
    Z_PWM_NEUTRAL,
    Z_PWM_MIN,
    Z_PWM_MAX,
    TILT_PITCH_DOWN_DEG,
    focus_pwm_to_pct,
    focus_pct_to_pwm,
    FOCUS_PWM_MIN as MAV_FOCUS_PWM_MIN,
    FOCUS_PWM_MAX as MAV_FOCUS_PWM_MAX,
)

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

# ---------------------------------------------------------------------------
# Mode state -- the recorder runs in exactly one mode at a time:
#   "idle"       : nothing happening
#   "video"      : RTSP H.264/H.265 RecordingSession is active
#   "timelapse"  : 2 Hz HTTP-snap TimelapseSession is active
# Mode transitions go through _mode_lock so the Flask routes can never
# leave the recorder in a half-started state across both modes.
# ---------------------------------------------------------------------------
MODE_IDLE = "idle"
MODE_VIDEO = "video"
MODE_TIMELAPSE = "timelapse"
# Automatic recording mode: the recorder watches the tow vehicle's
# mission state via mavlink2rest and drives a RecordingSession on its
# own (one .ts file per waypoint leg, rolled at each MISSION_CURRENT.seq
# change). Mutually exclusive with both manual MODE_VIDEO and
# MODE_TIMELAPSE.
MODE_TRANSECT = "transect"

_mode_lock = threading.Lock()
mode = MODE_IDLE

def _set_mode(new_mode):
    """Module-level setter so the recording sessions can flip global ``mode``.

    Always called while holding ``_mode_lock`` so the Flask routes never
    observe a transient half-state during start/stop transitions.
    """
    global mode
    mode = new_mode

# Active RTSP session (RecordingSession instance) -- non-None iff mode == "video".
_session = None
# Active timelapse session (TimelapseSession instance) -- non-None iff mode == "timelapse".
_timelapse = None

# ``recording`` and ``start_time`` are kept as module-level mirrors of
# the active session's state so the data-lake WebSocket and existing
# sidecar threads (SRT/ASS/ISP) keep working unchanged.
recording = False
start_time = None

# Sidecar lifecycle (one set per RecordingSession; spans every part the
# watchdog produces). All threads stop when stop_*_thread is set.
srt_thread = None
stop_srt_thread = False
current_srt_file_rtsp = None
current_video_file_rtsp = None  # path of the FIRST part; used for filesize/list

# Per-video telemetry CSV, written by the same thread (and from the same
# telemetry sample) as the SRT. ``current_video_csv_wp`` is the leg's
# waypoint label, parsed once from the .ts filename at creation.
current_video_csv_file = None
current_video_csv_wp = None

isp_log_thread = None
stop_isp_log_thread = False
current_isp_log_file = None

current_events_file = None

ass_thread = None
stop_ass_thread = False
current_ass_file = None
ass_subtitle_counter = 0

# Sidecar timing reference. SRT/ASS/CSV entries are timestamped relative
# to this epoch and (re)scaled to the encoded video duration when a file
# is finalised. For manual recording it equals ``start_time`` for the
# whole session; in transect mode it is reset at every leg rollover so
# each per-leg sidecar starts at 00:00.
sidecar_epoch = None
# Guards swaps of the current_srt_file_rtsp / current_ass_file / counters
# / sidecar_epoch globals against the SRT/ASS writer threads while a leg
# rotates its sidecars. Re-entrant so the writer can hold it across its
# cheap bookkeeping section.
_sidecar_lock = threading.RLock()

# RTSP endpoint for the RadCam video stream. ``stream_0`` serves H.264 or
# H.265, whichever the camera is set to (4K Cam Manager); the recorder asks
# the stream which one at the start of each session (_probe_rtsp_codec).
RTSP_ENDPOINT = "rtsp://admin:blue@192.168.2.10:554/stream_0"

# WebSocket server for Cockpit data lake variables
DATA_LAKE_WS_HOST = "0.0.0.0"
DATA_LAKE_WS_PORT = 8765
DATA_LAKE_RECORDING_VAR = "video-recorder-recording"

# Mavlink URLs (local vehicle). AHRS2 is deliberately absent: this
# towfish never populates AHRS2.altitude (it reports NaN), so depth and
# altitude both come from VFR_HUD instead.
vfr_hud_url = 'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/VFR_HUD'
baro_url = 'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/SCALED_PRESSURE2'
rc_channels_url = 'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/RC_CHANNELS'

# Pooled HTTP session for mavlink2rest reads. Every telemetry helper below
# used to open a fresh TCP connection per GET, which cost tens of extra
# connect()s per second once the surf-track loop runs at 10 Hz on top of
# the 5 Hz sidecar writer and the RC3 refresher. One shared, pooled
# ``Session`` collapses those into a small pool of keep-alive sockets.
#
# ``max_retries=0`` is deliberate: these are all "latest value or nothing"
# reads bounded by a short timeout, so any retry would stack latency
# inside a control-loop tick. Callers still catch exceptions individually
# so a dropped connection returns None rather than raising up into the
# tick.
_HTTP = requests.Session()
_HTTP.mount("http://", requests.adapters.HTTPAdapter(
    pool_connections=4, pool_maxsize=8, max_retries=0,
))

# Persisted configuration — survives restarts
CONFIG_FILE = "/app/videorecordings/subreels_towfish_config.json"
# The tow boat's tether-side address. Not .12: that is the G.hn adapter.
DEFAULT_TOW_VEHICLE_IP = "192.168.2.22"
DEFAULT_CONTAINER_FORMAT = "mp4"
VALID_CONTAINER_FORMATS = ("mp4", "mpegts")
DEFAULT_STREAM_PROTOCOL = "udp"
VALID_STREAM_PROTOCOLS = ("udp", "tcp")
DEFAULT_SNAPSHOT_URL = "http://192.168.2.10/cgi-bin/onesnap.cgi"
# What the automatic transect monitor captures per leg:
#   "video"     -> one RTSP .ts file per waypoint leg (+ per-leg SRT/ASS)
#   "timelapse" -> 2 Hz geotagged JPEGs into one subfolder per leg
# Default is 2 Hz still images -- the towfish survey workflow this
# extension exists for produces stills, not video, and defaulting to
# timelapse means a fresh install is immediately usable without the
# operator having to open the config drawer to flip the capture type.
DEFAULT_TRANSECT_CAPTURE_TYPE = "timelapse"
VALID_TRANSECT_CAPTURE_TYPES = ("video", "timelapse")
# Where to put new recordings:
#   "usb"   -> attached USB drive (mounted at /mnt/usb) when usable, else
#              fall back to the local extension volume.
#   "local" -> always use the local extension volume (/app/videorecordings).
# "Usable" requires the drive to be mounted *and* have at least
# usb_storage.USB_MIN_FREE_GB free; below that we fall back automatically
# to local storage so a near-full stick can't wedge the recorder.
DEFAULT_STORAGE_PREFERENCE = "usb"
VALID_STORAGE_PREFERENCES = ("usb", "local")

# ── Towed-body layback ───────────────────────────────────────────────────
# The towfish has no GPS of its own, so every geotag is the tow point's
# fix pushed backwards along a heading. Both the distance and which
# heading to use are operator-configurable, because real layback depends
# on tether scope, tow speed and depth.
#
# The heading source matters when the fish and the boat are not aligned
# (turns, crosswind, cross-current):
#   "towfish" -> the fish's own yaw. Best when the fish tracks straight
#                behind and the boat is being pushed off its course.
#   "boat"    -> the tow vehicle's yaw. Best when the fish is yawing on
#                the tether but the tow direction is steady.
#   "average" -> circular mean of the two, as a compromise.
DEFAULT_TOW_OFFSET_M = 7.0
DEFAULT_TOW_HEADING_SOURCE = "towfish"
VALID_TOW_HEADING_SOURCES = ("towfish", "boat", "average")
# 0 disables the offset (geotag straight from the tow point). The upper
# bound is a sanity rail, not a physical limit -- it only exists to stop
# a fat-fingered entry from throwing fixes a kilometre off.
TOW_OFFSET_MIN_M = 0.0
TOW_OFFSET_MAX_M = 300.0
# How the towfish position is estimated (app/towed_position.py):
#   "model" -> tether-length layback plus a chain model of the tether that
#              follows the fish through turns (fit to the simulator: about
#              3-4x less error in hairpins). Needs ``tether_length_m``;
#              falls back to "fixed" until that is set.
#   "fixed" -> ``tow_offset_m`` astern along ``tow_heading_source``.
DEFAULT_TOW_POSITION_MODE = "model"
VALID_TOW_POSITION_MODES = ("model", "fixed")
# Transect line spacing. 0 = automatic: read from the tow boat's mission,
# else derived from the waypoints it flies. Set it to override both.
DEFAULT_TRANSECT_SPACING_M = 0.0
TRANSECT_SPACING_MAX_M = 1000.0

# ── Altitude above the seabed ────────────────────────────────────────────
# The towfish carries no altimeter, so its height above the bottom is
# reconstructed from two other vehicles' sensors:
#
#     altitude = boat_sonar_depth - towfish_pressure_depth - offset
#
# The offset is a single lumped constant the operator sets alongside the
# layback, because it absorbs two fixed geometry terms that are easier to
# measure once than to model: how far the boat's Ping transducer sits
# below the waterline (its range starts at the transducer face, not the
# surface -- RNGFND_POS_Z is 0), and any vertical offset between the
# towfish pressure sensor and the camera. Both push the answer the same
# way, so one number covers them.
DEFAULT_ALTITUDE_OFFSET_M = 0.0
ALTITUDE_OFFSET_MIN_M = -5.0
ALTITUDE_OFFSET_MAX_M = 5.0

# ── Depth-jog PWM authority ──────────────────────────────────────────────
# Operator-tunable "how hard to drive RC3" pair. Split around the 1500
# neutral so a fat-fingered field entry cannot cross zero and command the
# opposite direction of the button held. The widget used to keep these in
# browser localStorage only, which meant a fresh tablet would forget the
# operator's tuning *and* left the backend with no way to reuse the same
# authority for the automatic surf-track loop -- the arrows and the loop
# would push the stick with different force. Persisting them here makes
# one number govern both. Bounds match the widget's existing clampJog().
# 1800, as flown on 4 Nov (RCIN), not Z_PWM_ASCEND (1600): 1600 is the
# edge of the THR_DZ = 100 us deadzone, so a 1600 jog -- and every SURF
# TRACK up command scaled toward it -- asked ALT_HOLD for no climb at all.
# In simulation (8 Nov rates study) 1800 climbs ~0.18 m/s at 1 m/s tow.
DEFAULT_JOG_UP_PWM = 1800
# 1300, as flown on 4 Nov, not Z_PWM_DESCEND (1400): ArduSub ignores the
# THR_DZ = 100 us either side of 1500, so a 1400 jog -- and every SURF
# TRACK down command scaled toward it -- never left the deadzone.
DEFAULT_JOG_DOWN_PWM = 1300
JOG_UP_PWM_MIN = Z_PWM_NEUTRAL + 1  # 1501: never let "up" cross neutral
JOG_UP_PWM_MAX = Z_PWM_MAX
JOG_DOWN_PWM_MIN = Z_PWM_MIN
JOG_DOWN_PWM_MAX = Z_PWM_NEUTRAL - 1  # 1499: never let "down" cross neutral

# The boat sounds the bottom the fish has not reached yet: the transducer
# leads the camera by the layback distance. Pairing the two instruments at
# the same wall-clock instant therefore reads the wrong patch of seabed
# whenever the bottom slopes, so soundings are buffered and replayed at
# the tow delay (layback / boat speed).
_SONAR_HISTORY_S = 120.0        # ring buffer span
# The Ping1D driver published ~5.2 new soundings a second on 4 Nov (boat
# log RFND, RNGFND1_TYPE 10 = the driver's DISTANCE_SENSOR: median gap
# 0.14 s, p95 0.42 s). Sampling at 4 Hz therefore misses some of them;
# the dedup below makes a faster sampler cheap. Duplicates are cheap after the ``last_update``
# dedup in :meth:`SonarHistory._classify_sample`; missing samples are
# not, because a sub-Nyquist sampler on the terrain feed shows up as
# stale sonar in the surf-track loop.
_SONAR_SAMPLE_PERIOD_S = 0.25
_SONAR_MATCH_TOLERANCE_S = 3.0  # reject if no sounding lands this close
_TOW_DELAY_MIN_SPEED_MS = 0.15  # below this the delay is meaningless
_TOW_DELAY_MAX_S = 60.0

# ── Towfish surf-track control loop ──────────────────────────────────────
# Backend altitude-hold controller. Drives the same RC3 depth-jog path the
# widget's UP/DOWN buttons use, so at most one writer touches the channel.
# The autopilot stays in ALT_HOLD -- surf-track just biases the depth the
# autopilot holds, using the boat's Ping sounding read as a lookahead so
# terrain changes are anticipated (the boat leads the fish by the layback).
#
# Two knobs shape the loop; both are persisted so a survey keeps its
# tuning across restarts:
#   * ``surf_deadband_m`` -- inside this altitude error the loop lets go
#     of RC3 and ALT_HOLD's own depth hold keeps the fish where it is.
#     Tighter over flat sand; looser over rubble to avoid chasing every
#     boulder.
#   * ``surf_full_scale_error_m`` -- the altitude error at which the loop
#     asks for the operator's full jog authority. Smaller = more
#     aggressive. This is the P gain in disguise.
#
# Safety rails (bad sounding is the only realistic route to flying the
# fish into the bottom):
#   * ``SURF_TARGET_SLEW_MPS`` -- max metres/sec the *commanded* depth
#     can move, so a bottom-lock jump from 8 m to 40 m ramps rather than
#     slamming a full-scale descent.
#   * ``surf_max_depth_m`` -- absolute cap on the commanded depth. Even
#     with a bogus sounding the loop cannot dive past this.
DEFAULT_SURF_TARGET_ALTITUDE_M = 4.0
SURF_TARGET_ALTITUDE_MIN_M = 1.0
SURF_TARGET_ALTITUDE_MAX_M = 6.0

# Deadband widened from 0.1 -> 0.3 so the loop lets go of RC3 through
# a healthier band of terrain instead of chasing sub-metre error. The
# tighter old value combined with a 100 us jog authority produced a
# feel that read as bang-bang in the mission-241 review.
DEFAULT_SURF_DEADBAND_M = 0.3
SURF_DEADBAND_MIN_M = 0.02
SURF_DEADBAND_MAX_M = 1.0

# Full-scale error 1.0 -> 2.0 m so the proportional band actually has
# somewhere to live. With a 0.3 m deadband the old 1.0 m full-scale
# only left 0.7 m of proportional band -- almost every survey error
# was over it, pinning ``frac`` at 1.0 for the whole descent.
DEFAULT_SURF_FULL_SCALE_ERROR_M = 2.0
SURF_FULL_SCALE_ERROR_MIN_M = 0.2
SURF_FULL_SCALE_ERROR_MAX_M = 5.0

DEFAULT_SURF_MAX_DEPTH_M = 5.0
SURF_MAX_DEPTH_MIN_M = 2.0
SURF_MAX_DEPTH_MAX_M = 300.0

# Tether-derived ceiling on the commanded depth. The autopilot can
# be told to hold a depth greater than the amount of cable the boat
# has out, and the fish will happily try -- an unwinnable pull that
# ends in a stalled thruster and a pissed-off operator. We cap the
# commanded depth at 0.7 * tether length so there is always some
# slack for scope. Zero means "no tether limit" (the operator flies
# the boat and takes responsibility for scope themselves).
DEFAULT_TETHER_LENGTH_M = 0.0
TETHER_LENGTH_MIN_M = 0.0
TETHER_LENGTH_MAX_M = 500.0
TETHER_SAFE_SCOPE_FRAC = 0.7

# Minimum fraction of jog authority below which thruster deadband and
# tow drag would swallow the command. The old 0.35 floor was set so a
# 0.35 m error would jump straight to 35 %, which is precisely the
# step-feel the mission-241 review flagged; 0.08 lets the loop ramp
# out of the deadband instead of stepping.
SURF_MIN_FRAC = 0.08
# Slew limits on the commanded depth, m/s. Split up vs down because
# down is what stalls the fish (fighting drag) while up is essentially
# free. A gentle down-slew of 0.15 m/s gives the vertical thruster
# time to work through the water column without inducing a roll; the
# up-slew can be faster since recovering altitude is not authority-
# bound. Both are per-second so the 10 Hz tick and any future
# refactor to a different period produce the same trajectory.
#
# Measured (8 Nov): at PILOT_SPEED_UP/DN 25/20 the fish achieves ~0.18
# m/s up at a 1800 jog and ~0.09 m/s down at 1300 (simulator rates
# study; the 4 Nov log's ALT_HOLD climbs/dives agree at 0.16-0.25 up,
# 0.04-0.15 down); at the 40/30 now managed, ~0.29 up and ~0.14 down. So the commanded depth deliberately runs ahead of the
# fish -- 0.4 up lets the error, and with it the stick, reach full
# deflection sooner. Slewing at the achievable rates instead cut the
# clearance over a 3 m coral head on the 8 m tether from 2.4 to 1.9 m.
SURF_TARGET_SLEW_DOWN_MPS = 0.15
SURF_TARGET_SLEW_UP_MPS = 0.4
# Legacy alias -- kept so existing tests / callers that referenced a
# single "target slew" number still resolve. Prefer the split constants
# above; this alias represents the tighter of the two so any bare use
# behaves conservatively.
SURF_TARGET_SLEW_MPS = SURF_TARGET_SLEW_DOWN_MPS
# 10 Hz tick. Local sensors go faster than this on the fish
# (``ATTITUDE`` 10 Hz, ``VFR_HUD`` 8 Hz) but the boat's sounding is only
# ~5 Hz (4 Nov boat log), so the terrain half of :meth:`SurfTrackController._tick` is
# gated on a new DISTANCE_SENSOR arriving (via
# :meth:`SonarHistory.last_update_id`) while the attitude/output half
# runs every tick. That combination lets us react to a roll excursion
# 5x faster than the old 2 Hz loop without asking the ring buffer to
# reprocess the same sounding ten times a second.
SURF_TICK_S = 0.1
# Ping1D freshness ceiling. Reuses the same tolerance the delayed altitude
# lookup applies; the buffer only stores in-range samples, so freshness
# doubles as a bottom-lock check.
SURF_SONAR_MAX_AGE_S = _SONAR_MATCH_TOLERANCE_S
# Depth below which we treat the fish as "not deployed" and refuse to
# drive it deeper on our own -- an operator hand-flies from the surface.
SURF_SURFACE_DEPTH_M = 0.5
# Boat speed below which the tow geometry stops making sense.
SURF_MIN_TOW_SPEED_MS = _TOW_DELAY_MIN_SPEED_MS
# Speed below which the loop refuses to command *down*. Up commands
# stay allowed because the fish losing altitude is precisely what
# starves the boat of speed; the asymmetry gives the boat a chance to
# recover without the fish diving through the surface.
SURF_MIN_DOWN_SPEED_MS = 0.7

# --- Dive gates ---------------------------------------------------------
# There is deliberately no "recovery" state that commands up on an
# attitude excursion. The 4 Nov 2026 tow showed one doing harm: it
# tripped on attitudes the fish flies routinely, commanded full up with
# no depth limit and drove the fish to the surface every time. What the
# logs support instead is refusing to make things worse -- each gate
# below only blocks *down* commands (and pins the commanded depth to
# where the fish is), it never climbs. Pitch feeds no decision anywhere
# in this controller: the fish tows ~14 deg nose-down and full-power
# dives reach -25..-38 deg, so no pitch limit separates trouble from
# normal flight.
#
# There is no stall gate (removed 8 Dec 2026). It refused down commands
# for 10 s whenever 8 s of down command gained under 0.2 m, and on 8 Dec
# it tripped ~20 times on a fish being nudged the last few tenths onto
# its target, wings barely loaded (+12..+108 us), freezing the descent
# and leaving the fish ~0.6 m above its target altitude.
# Above this roll, refuse down. ALT_HOLD's "down" wing collective is what
# turned every 4 Nov turn into a climb: once the fish rolls, that force
# points sideways and then up.
SURF_DIVE_BLOCK_ROLL_DEG = 35.0
# Wing collective, in us from neutral, at which we stop asking for more
# depth. The wings are the vectored frame's vertical motors on SERVO5/6
# (MOT_5_DIRECTION -1), so collective is ((s5-1500) + (1500-s6)) / 2 and
# positive is down; full-up throttle in MANUAL reads -500. At 5.5 m and
# ~1 m/s on 4 Nov ALT_HOLD pinned it at the ~450-500 us limit and the
# fish rolled out on a straight line.
SURF_WING_SERVO_A = 5
SURF_WING_SERVO_B = 6
SURF_WING_SAT_US = 400.0

# --- Auto-righting ------------------------------------------------------
# A simulated pilot for an inverted fish, run by AutoRightController
# whether or not SURF TRACK is enabled. Only fires from ALT_HOLD, the
# mode that holds an inverted fish at the surface; an operator already in
# MANUAL/STABILIZE is flying it.
#
# Trigger: |roll| past 60 deg for 0.5 s, in the corner, without waiting
# for the tow boat to straighten up. Waiting cost the fish its depth: an
# inverted fish in ALT_HOLD has its wings at full "down", which flies it
# to the surface (simulator study, 6 Nov: 41 s inverted on average when
# waiting for the boat + 3 s, 1.7 s acting at 60 deg).
SURF_INVERT_ROLL_DEG = 60.0
SURF_INVERT_DWELL_S = 0.5
# The boat's mission item is polled only to capture the turn-entry depth.
AUTORIGHT_NAV_POLL_S = 1.0
# The drill, in MANUAL: vertical stick (RC3) at the configured PWM and
# roll stick (RC2, ArduSub's roll input) toward upright the short way,
# centred once the fish is within AUTORIGHT_ROLL_STICK_CUTOFF_DEG so it
# does not overshoot. A neutral vertical stick takes the wings off their
# stops, leaving their full differential for the roll snap; full up kept
# the fish inverted for longer and let it reach the surface.
AUTORIGHT_ROLL_CHANNEL = 2
AUTORIGHT_ROLL_FULL_THROW_US = 400
AUTORIGHT_ROLL_STICK_CUTOFF_DEG = 20.0
DEFAULT_AUTORIGHT_ENABLED = True
DEFAULT_AUTORIGHT_VERTICAL_PWM = 1500
AUTORIGHT_VERTICAL_PWM_MIN = 1100
AUTORIGHT_VERTICAL_PWM_MAX = 1900
DEFAULT_AUTORIGHT_ROLL_FRAC = 1.0
# Optionally hold the roll stick until the vertical stick has pulled the
# inverted fish down to this depth, so it rights with its wings well
# under the surface (never longer than AUTORIGHT_ROLL_WAIT_MAX_S), and
# start the descent after righting at this fraction of full down instead
# of from neutral. Both 0 = roll at once, ramp from neutral.
DEFAULT_AUTORIGHT_ROLL_MIN_DEPTH_M = 0.0
AUTORIGHT_ROLL_WAIT_MAX_S = 10.0
DEFAULT_AUTORIGHT_DESCENT_START_FRAC = 0.0
# Upright once |roll| stays under this for SURF_RIGHTED_HOLD_S. The
# operator's MANUAL + full-up righted the fish in a median ~5 s.
SURF_RIGHTED_ROLL_DEG = 20.0
SURF_RIGHTED_HOLD_S = 1.0
SURF_RIGHTING_TIMEOUT_S = 30.0
# If the MANUAL drill has not righted it, STABILIZE with the sticks
# centred: the roll controller alone, no collective. Either way the
# rescue ends in ALT_HOLD.
SURF_STABILIZE_RIGHTING_TIMEOUT_S = 60.0
# At the surface the MANUAL snap does not work: full wing differential
# with the wings half out of the water whips the fish past upright, so it
# never settles inside SURF_RIGHTED_ROLL_DEG and the drill burns its whole
# timeout (autotune rehearsal, 1 Dec: 30 s every time), while STABILIZE's
# roll controller levels it in 2-5 s. So a fish rolled over shallower
# than this goes straight to STABILIZE (also mid-drill, if the snap brings
# it up); the snap is for roll-overs at depth, where it rights in ~2 s.
# Its descent then starts at this fraction of full down instead of from
# neutral, so it does not idle at the surface waiting for the ramp.
AUTORIGHT_SURFACE_DEPTH_M = 1.0
AUTORIGHT_SURFACE_DESCENT_START_FRAC = 0.5
# But STABILIZE cannot roll a fully inverted fish at the surface: near 180
# deg it asks for only a few degrees of wing differential (rehearsal, 1 Dec:
# stuck inverted at 177 deg). Rolled past AUTORIGHT_SURFACE_SNAP_ROLL_DEG
# there, the snap goes first and STABILIZE catches the fish once it is
# inside AUTORIGHT_SURFACE_CATCH_ROLL_DEG, before it whips past upright; a
# STABILIZE still inverted after AUTORIGHT_SURFACE_STAB_S snaps again. The
# whole righting is capped at AUTORIGHT_RIGHTING_MAX_S.
AUTORIGHT_SURFACE_SNAP_ROLL_DEG = 120.0
AUTORIGHT_SURFACE_CATCH_ROLL_DEG = 60.0
AUTORIGHT_SURFACE_STAB_S = 5.0
AUTORIGHT_RIGHTING_MAX_S = 90.0
# A failed rescue (not an operator's cancel) watches again after this.
AUTORIGHT_RETRY_S = 10.0
# A mode change is re-sent once a second until HEARTBEAT confirms it,
# giving up after this long.
SURF_MODE_CONFIRM_S = 5.0
# Descent target after righting: the fish's depth when the tow boat
# reached the first waypoint of the turn (its MISSION_CURRENT advanced).
# SURF TRACK is terrain-following, so that -- not some recent extreme --
# is the depth the survey was flying. The second waypoint of a hairpin
# arrives seconds later and must not overwrite it. Kept between the
# minimum and the depth ceiling; the default is used without a fresh
# capture (no mission, or manual driving).
SURF_RESUME_DEPTH_M = 1.5
SURF_RESUME_DEPTH_MIN_M = 1.0
AUTORIGHT_TURN_WP_GROUP_S = 30.0
AUTORIGHT_TURN_ENTRY_MAX_AGE_S = 180.0
# ArduRover starts its turn before it logs the waypoint reached, so the
# fish can already be rolling and climbing by then: the capture uses its
# last upright depth within this lookback instead.
AUTORIGHT_TURN_ENTRY_LOOKBACK_S = 30.0
# The descent ramps its down authority in rather than stepping it: the
# drag of a diving fish can pull the boat's speed down, and the boat
# speed is what keeps the wings flying. Below SURF_DESCENT_MIN_BOAT_SPEED_MS
# the ramp runs backwards toward neutral until the boat recovers.
SURF_DESCENT_RAMP_FRAC_PER_S = 0.05
SURF_DESCENT_MAX_FRAC = 1.0
SURF_DESCENT_MIN_BOAT_SPEED_MS = 0.9
# A calibration session knows the mission's speed: there "slowed" means
# below that speed by the cards' own margin, or a 0.8 m/s mission could
# never descend after a rescue (rehearsal, 1 Dec: 120 s at the surface).
SURF_DESCENT_TIMEOUT_S = 120.0
# Tether twist: the net number of full rolls since the operator last
# reset it, persisted so a reboot keeps it. Written to disk when it has
# moved this far since the last write.
AUTORIGHT_TWIST_PERSIST_STEP = 0.25
AUTORIGHT_BIN_STATE_CODES = {"disabled": 0, "idle": 0, "waiting": 1,
                             "manual": 2, "stabilize": 3, "descending": 4}

# Controller state mirrored into the fish's dataflash log as
# NAMED_VALUE_FLOAT (logged as NVAL), so a log review does not depend on
# the extension's CSV. Codes are stable -- tools read them back.
SURF_BIN_STATE_CODES = {"disabled": 0, "tracking": 1, "holding": 2}
# Code 2 was "down_stall" (the stall gate, removed 8 Dec 2026): kept
# reserved so older logs still read back.
SURF_BIN_GATE_CODES = {None: 0, "too_slow_to_dive": 1, "down_stall": 2,
                       "wings_saturated": 3, "roll_dive_block": 4}
# Manual UP/DOWN wins outright: on each operator input the surf-track
# controller stops writing RC3 for this many seconds after the last hit,
# so a brushed button briefly suspends rather than silently disengages
# the mode mid-survey.
SURF_OPERATOR_COOLDOWN_S = 2.0
# Hold-conditions have to hold continuously for this long before the
# loop resumes writing. Debounces a flickering bottom lock so the
# controller does not chatter on the edge of a bad sample.
SURF_RESUME_DEBOUNCE_S = 2.0
# Bottom following (simulator study, 8 Nov: Simulator/analysis/sweep.py
# "bottom", a 6->3->6 m slope and a 3 m coral head on a 7 m bottom, 8 m
# and 25 m Kevlar tethers). Each switch can be turned off to fly the
# behaviour used up to 4 Nov; all three are on because the runs needed
# all three together.
#
# Look-ahead: "newest" steers on the newest sounding (the bottom one
# layback ahead of the fish). "shallowest" steers on the shallowest
# sounding the boat took between the fish's position and its own -- the
# newest one plus everything the fish has not reached yet -- so the fish
# keeps clear of a coral head until it has actually passed it, instead
# of heading back down as soon as the boat has. Coral head, 25 m tether:
# 3.4 m clearance over the head with it, 1.6 m without it once the
# stick reaches past the dead zone (below).
surf_lookahead = "shallowest"
# Extra seconds of history beyond the tow delay, covering the position
# model's along-path error and the fish's own length.
SURF_LOOKAHEAD_PAD_S = 2.0
# Diving back from the surface: with the fish at the surface, SURF TRACK
# holds only while the bottom ahead is too shallow for the target
# altitude, and resumes once it allows a commanded depth at least this
# far below SURF_SURFACE_DEPTH_M -- however the fish got there. 8 Dec
# 2026: the fish rose to the surface over a shallow patch (commanded
# 0.54 m, just above the surface line), which did not count as SURF
# TRACK parking it, so the loop waited 90 s at full tow speed over 5.6 m
# of water until the operator pushed the fish down by hand. The other
# hold conditions (armed, ALT_HOLD, fresh sonar, underway) still apply;
# SURF TRACK never runs outside ALT_HOLD, so a MANUAL launch held at the
# surface is unaffected.
surf_resume_from_surface = True
SURF_SURFACE_RESUME_MARGIN_M = 0.3
# Stick mapping: ArduSub ignores RC3 within THR_DZ of 1500 (managed at
# 100 us), so a proportional command that starts at 1500 does nothing
# until it clears 1600 / 1400. With this on, the proportional range
# starts at the edge of that dead zone instead. Slope runs: the fish
# rode a median 0.55 m shallow of its target without it, and never got
# back down to 2 m after the shallow patch; ~0.2 m with it.
surf_stick_skip_deadzone = True
SURF_STICK_DEADZONE_US = 100

# One-push white-balance loop that runs while the transect monitor is
# enabled. The operator can flip this off from the widget for scenes
# where re-triggering AWB every 2 minutes would produce a visible
# colour jump (e.g. crossing shadow boundaries). Default on.
DEFAULT_AWB_LOOP_ENABLED = True
AWB_LOOP_INTERVAL_S = 120.0
# Direct-camera one-push AWB endpoint. This is the same POST that
# radcam-manager proxies internally (setImageAdjustmentEx with
# ``onceAWB=1``). The older HAUV.lua ``cgi_action`` GET path now returns
# "error user/pwd" on current RadCam firmware -- verified against the
# camera on 2026-07-11 -- so we use the POST path instead.
RADCAM_AWB_URL = 'http://192.168.2.10/action/setImageAdjustmentEx'
RADCAM_AWB_BODY = {"onceAWB": 1}

# ── Survey parameter checker ─────────────────────────────────────────────
# Autopilot parameters that have to be right before a tow survey, split
# across the two vehicles involved:
#
#   "boat"    -> the ArduRover tow boat, reached at ``tow_vehicle_ip``
#   "towfish" -> the local ArduSub towfish (host.docker.internal)
#
# ``default`` is our starting recommendation, not a hard requirement:
# every target is operator-editable and persisted, because the right
# values shift with hull, tow point and sea state. The checker compares
# what the vehicle reports against the *saved target*, never against the
# constant below.
PARAM_VEHICLES = ("boat", "towfish")

PARAM_SPECS = [
    {
        "name": "TURN_RADIUS",
        "vehicle": "boat",
        "default": 2.50,
        "unit": "m",
        "decimals": 2,
        "min": 0.1,
        "max": 100.0,
        "desc": "Radius the boat uses to round a waypoint. Tight enough "
                "that the towfish is not dragged across its own track.",
    },
    {
        "name": "WP_PIVOT_ANGLE",
        "vehicle": "boat",
        "default": 0.0,
        "unit": "deg",
        "decimals": 0,
        "min": 0.0,
        "max": 180.0,
        "desc": "0 disables pivot turns, so the boat keeps way on through "
                "every corner instead of stopping and spinning.",
    },
    {
        "name": "WP_SPEED",
        "vehicle": "boat",
        "default": 1.0,
        "unit": "m/s",
        "decimals": 2,
        "min": 0.8,
        "max": 1.1,
        "presets": [0.8, 0.9, 1.0, 1.1],
        "desc": "Target speed while running an AUTO mission leg.",
    },
    {
        "name": "CRUISE_SPEED",
        "vehicle": "boat",
        "default": 1.0,
        "unit": "m/s",
        "decimals": 2,
        "min": 0.8,
        "max": 1.1,
        "presets": [0.8, 0.9, 1.0, 1.1],
        "desc": "Speed the throttle controller trims around. Keep it equal "
                "to WP_SPEED so the boat does not fight its own mission.",
    },
    {
        "name": "RNGFND1_MAX",
        "vehicle": "boat",
        "default": 100.0,
        "unit": "m",
        "decimals": 0,
        "min": 5.0,
        "max": 200.0,
        "presets": [7.0, 30.0, 100.0],
        "enforce": True,
        "desc": "Longest sounding the boat's echosounder will report. "
                "Anything past this is dropped before the extension ever "
                "sees it, so the 7 m it was set to made every altitude "
                "over a deeper bottom simply missing -- raising it in the "
                "field was the single biggest fix of mission 241. Enforced "
                "rather than merely offered because a silent 7 m ceiling "
                "looks exactly like water too deep to read.",
    },
    {
        "name": "ATC_RAT_RLL_P",
        "vehicle": "towfish",
        "default": 0.04,
        "unit": "",
        "decimals": 3,
        "min": 0.0,
        "max": 0.5,
        "presets": [0.02, 0.04, 0.07, 0.135],
        "enforce": True,
        "desc": "Roll axis rate controller P gain, and the one piece of "
                "roll tuning that actually happened at sea: walked from "
                "0.11 to 0.07 to 0.04 in two steps during the survey. "
                "Held here so a reflash or a reset cannot quietly undo "
                "it. Worth re-checking on the first tow, though -- 0.04 "
                "was found with rate D at 0.0004, effectively none, and "
                "the D target is now 0.0072. Real damping usually buys "
                "back some P rather than needing less of it, so if roll "
                "feels sluggish this is the gain to walk back up.",
    },
    {
        "name": "ATC_ANG_RLL_P",
        "vehicle": "towfish",
        "default": 1.5,
        "unit": "",
        "decimals": 3,
        "min": 0.0,
        "max": 12.0,
        "presets": [0.0, 1.0, 1.5, 3.0],
        "desc": "Roll axis angle controller P gain: the only thing that "
                "pushes the fish back toward level. At 0 the roll loop "
                "only damps roll rate, on the theory that the tow cable "
                "sets the attitude. That holds on a straight line, but on "
                "the 4 Nov 2026 tow every hairpin turn rolled the fish "
                "past 90 deg, where ALT_HOLD's down command lifts it "
                "and pins it inverted at the surface. Mission 241 flew "
                "3.0 and still departed in roll, but alongside thrust "
                "expo and pilot-speed values fixed since; 1.5 is a "
                "softer start. Re-check on the first tow.",
    },
    {
        "name": "ATC_RAT_RLL_D",
        "vehicle": "towfish",
        "default": 0.0072,
        "unit": "",
        "decimals": 4,
        "min": 0.0,
        "max": 0.5,
        "desc": "Roll axis rate controller D gain. Compensates for "
                "short-term change in desired roll rate vs actual roll rate.",
    },
    {
        "name": "ATC_RAT_RLL_FLTE",
        "vehicle": "towfish",
        "default": 3.0,
        "unit": "Hz",
        "decimals": 2,
        "min": 0.0,
        "max": 100.0,
        "desc": "Roll axis rate controller error frequency in Hz.",
    },
    {
        "name": "ATC_RAT_RLL_FLTD",
        "vehicle": "towfish",
        "default": 4.0,
        "unit": "Hz",
        "decimals": 2,
        "min": 0.0,
        "max": 100.0,
        "desc": "Roll axis rate controller derivative frequency in Hz.",
    },
    # ── Control-surface corrections to ArduSub's thruster assumptions ────
    # Everything below exists because ArduSub has no notion of a towed
    # body with servo-driven wings. Its defaults describe a BlueROV2:
    # six thrusters that produce torque and thrust at zero forward speed,
    # roughly quadratic in PWM, capable of 1 m/s vertical. The towfish has
    # two wing servos whose lift is linear in deflection until it stalls,
    # scales with tow speed. Mission 241 suggested it tops out near 0.2
    # m/s vertical; the 8 Nov simulator rates study found that was the
    # PILOT_SPEED cap talking, and the wings manage ~0.5-0.6 m/s. Most
    # values here are read off mission 241 rather than guessed -- see
    # tools/rate_envelope.py and tools/expo_check.py.
    {
        "name": "PILOT_SPEED_UP",
        "vehicle": "towfish",
        "default": 40.0,
        "unit": "cm/s",
        "decimals": 0,
        "min": 5.0,
        "max": 200.0,
        "presets": [25.0, 40.0, 60.0],
        "desc": "Fastest ascent the depth controller may ask for. Stock "
                "ArduSub ships 100 cm/s, a BlueROV2 figure. The fish's "
                "climb rate is set by this cap, not by its wings: at 25 "
                "it managed ~0.18 m/s at a 1800 jog (4 Nov log and "
                "simulator agree), at 40 ~0.29 m/s. 40 gave a coral head "
                "more clearance in simulation with no added roll; the "
                "wings could do ~0.6 m/s.",
    },
    {
        "name": "PILOT_SPEED_DN",
        "vehicle": "towfish",
        "default": 30.0,
        "unit": "cm/s",
        "decimals": 0,
        "min": 5.0,
        "max": 200.0,
        "presets": [20.0, 30.0, 40.0],
        "desc": "Fastest descent the depth controller may ask for. Leaving "
                "this at 0 does not mean 'unset' -- ArduSub silently falls "
                "back to PILOT_SPEED_UP, which is how mission 241 ended up "
                "demanding 1 m/s down. At 30 the fish dives ~0.14 m/s at "
                "a 1300 jog in simulation (0.09 at 20) with no added "
                "roll.",
    },
    {
        "name": "MOT_THST_EXPO",
        "vehicle": "towfish",
        "default": 0.0,
        "unit": "",
        "decimals": 2,
        "min": 0.0,
        "max": 1.0,
        "presets": [0.0, 0.35, 0.65],
        "desc": "Thrust curve compensation. A propeller's thrust rises "
                "roughly with the square of its speed, so ArduSub bends "
                "the PWM to linearise it. A servo does not need that: "
                "angle is linear in PWM and lift is linear in angle until "
                "stall. At the stock 0.65 the loop gain is 2.9x near trim "
                "and 0.6x at full deflection -- hottest exactly where the "
                "wing is most linear, softest where it is about to stall, "
                "and the stall knee arrives at 23% of demand instead of "
                "38%. 0 makes demand and deflection proportional.",
    },
    {
        "name": "THR_DZ",
        "vehicle": "towfish",
        "default": 100.0,
        "unit": "us",
        "decimals": 0,
        "min": 0.0,
        "max": 300.0,
        "presets": [0.0, 25.0, 50.0, 100.0],
        "desc": "Vertical stick deadzone around 1500 us in the depth-hold "
                "modes. Held at the flown 100 on purpose. Below it, depth "
                "hold answers every small depth change in a hairpin and "
                "spends wing the roll controller needs: in simulation the "
                "8 m tether at 12 m lines flew clean at 100 and upset at "
                "0, 25 and 50 alike. The cost is that SURF TRACK's "
                "corrections under about 1 m of error do nothing, so the "
                "fish settles ~0.1 m further from target than at 0. Keep "
                "jog down at 1300 or below, or SURF TRACK's down command "
                "never leaves this deadzone.",
    },
    # Deliberately not managed here, and worth recording why.
    #
    # MOT_PWM_MIN/MAX: narrowing these would cap wing deflection, but the
    # servos take out-of-range PWM without complaint and there are no end
    # stops to hit, so there is nothing to protect. It is only a blunt
    # gain reduction, and it would cut roll authority (which needs up to
    # 210 us at p99) along with the collective it was meant to limit.
    # PILOT_SPEED_DN and PSC_D_POS_P limit the demand at the source
    # instead.
    #
    # MOT_THST_HOVER / MOT_HOVER_LEARN: AC_PosControl really does add
    # throttle_hover as a feedforward, so this matters, but mission 241
    # held about -95 us of standing collective while level -- roughly
    # 0.31, not the 0.5 that mixer neutral would imply. Pinning a value
    # derived from one mission's tow speed would be worse than letting
    # the autopilot keep learning it, so learning stays on until there is
    # a measurement across several tow speeds to pin it to.
    {
        "name": "PSC_D_POS_P",
        "vehicle": "towfish",
        "default": 0.5,
        "unit": "",
        "decimals": 2,
        "min": 0.1,
        "max": 6.0,
        "presets": [0.5, 1.0, 2.0, 3.0],
        "desc": "Converts depth error into a target vertical speed. The "
                "stock 3.0 was chosen against a 1 m/s vehicle; paired with "
                "a 30-40 cm/s limit it saturates on ~10 cm of error, which is "
                "bang-bang control on a sensor that sees more wave noise "
                "than that. 0.5 gives a 60-80 cm proportional band. With "
                "PSC_D_VEL_P 4 and PSC_D_ACC_P 0.03 it cut the fish's "
                "straight-line pitching from +-1.5 to +-0.4 deg in simulation "
                "(25 Nov) and halved its depth wobble, with hairpins, dives "
                "and the coral dodge no worse.",
    },
    # The depth hold's inner loops. Every correction they make moves the
    # wings, and the wings' lift sits ~108 mm ahead of the CG, so it also
    # pitches the fish -- which disturbs depth and calls for the next
    # correction. At 8 / 0.05 (flown 4 Nov) that loop kept the fish
    # oscillating ~+-1.5 deg in pitch every ~9 s behind a perfectly steady
    # boat in simulation; halving them calmed it (Simulator/analysis/
    # sweep.py "pitch" and "pitchfix").
    {
        "name": "PSC_D_VEL_P",
        "vehicle": "towfish",
        "default": 4.0,
        "unit": "",
        "decimals": 1,
        "min": 0.5,
        "max": 20.0,
        "presets": [2.0, 4.0, 8.0],
        "desc": "Vertical speed error to acceleration demand. Flown at 8 on "
                "4 Nov. Lower means the depth hold reacts more gently, so its "
                "wing corrections stop rocking the fish in pitch.",
    },
    {
        "name": "PSC_D_ACC_P",
        "vehicle": "towfish",
        "default": 0.03,
        "unit": "",
        "decimals": 3,
        "min": 0.005,
        "max": 0.5,
        "presets": [0.02, 0.03, 0.05],
        "desc": "Vertical acceleration error to wing collective. Flown at "
                "0.05 on 4 Nov. Lower means smaller, smoother wing moves for "
                "the same depth correction.",
    },
    {
        "name": "PSC_D_JERK",
        "vehicle": "towfish",
        "default": 5.0,
        "unit": "m/s/s/s",
        "decimals": 1,
        "min": 1.0,
        "max": 50.0,
        "presets": [2.0, 5.0, 10.0],
        "desc": "How abruptly the vertical demand may change. 50 lets the "
                "controller go from hold to full deflection inside one "
                "loop, which is the step input that stalls the wing. A "
                "wing needs to be eased into its working range.",
    },
    {
        "name": "ATC_RAT_RLL_IMAX",
        "vehicle": "towfish",
        "default": 0.15,
        "unit": "",
        "decimals": 3,
        "min": 0.0,
        "max": 1.0,
        "presets": [0.1, 0.15, 0.25, 0.444],
        "desc": "Ceiling on the roll rate integrator. Thruster torque is "
                "there whenever the motors spin, but wing torque scales "
                "with tow speed and vanishes at rest, so every slow moment "
                "looks to the controller like an unresponsive vehicle and "
                "winds the integrator up. At the stock 0.444 that stored "
                "error dumps 44% of full deflection into the wings the "
                "moment speed returns.",
    },
    {
        "name": "ATC_RATE_R_MAX",
        "vehicle": "towfish",
        "default": 30.0,
        "unit": "deg/s",
        "decimals": 0,
        "min": 0.0,
        "max": 360.0,
        "presets": [15.0, 30.0, 60.0, 0.0],
        "desc": "Cap on the roll rate the attitude controller will ask "
                "for. 0 means uncapped, which is only reasonable when the "
                "actuators can deliver any rate demanded. Asking a wing "
                "for a rate it cannot reach just saturates the servo and "
                "winds up the integrator.",
    },
    {
        "name": "ATC_RATE_P_MAX",
        "vehicle": "towfish",
        "default": 30.0,
        "unit": "deg/s",
        "decimals": 0,
        "min": 0.0,
        "max": 360.0,
        "presets": [15.0, 30.0, 60.0, 0.0],
        "desc": "Same cap for pitch. Pitch on a towed body is set mostly "
                "by where the tether pulls, so a large rate demand is a "
                "request the wings cannot fill.",
    },
    # --- The towfish's estimated position, logged by the autopilot -------
    # The extension feeds its tether-model estimate to ArduSub as MAVLink
    # GPS_INPUT (AutopilotPositionFeed) so every fish log carries a
    # position. Log only: the EKF must not use it, so depth hold and
    # attitude are exactly as without it.
    {
        "name": "GPS1_TYPE",
        "vehicle": "towfish",
        "default": 14.0,
        "unit": "",
        "decimals": 0,
        "min": 0.0,
        "max": 26.0,
        "presets": [14.0, 0.0],
        # ArduPilot reads the GPS type only at boot.
        "reboot": True,
        "desc": "14 = MAVLink: the autopilot takes the extension's "
                "estimated fish position as a GPS (GPS_INPUT) and logs it, "
                "so the fish's own log maps on plot.ardupilot.org. Takes "
                "effect after an autopilot restart.",
    },
    {
        "name": "EK3_SRC1_POSXY",
        "vehicle": "towfish",
        "default": 0.0,
        "unit": "",
        "decimals": 0,
        "min": 0.0,
        "max": 6.0,
        "presets": [0.0],
        "desc": "0 = none: the EKF ignores the fed position. It is a model "
                "estimate, logged for the map, not a navigation fix.",
    },
    {
        "name": "EK3_SRC1_VELXY",
        "vehicle": "towfish",
        "default": 0.0,
        "unit": "",
        "decimals": 0,
        "min": 0.0,
        "max": 6.0,
        "presets": [0.0],
        "desc": "0 = none: the EKF ignores the fed horizontal velocity "
                "(the as-flown 3 would fuse it into the attitude estimate).",
    },
    {
        "name": "EK3_SRC1_VELZ",
        "vehicle": "towfish",
        "default": 0.0,
        "unit": "",
        "decimals": 0,
        "min": 0.0,
        "max": 6.0,
        "presets": [0.0],
        "desc": "0 = none: vertical velocity comes from the pressure "
                "sensor alone. ArduSub's default would fuse GPS vertical "
                "velocity once a GPS appears.",
    },
    {
        "name": "ARMING_SKIPCHK",
        "vehicle": "towfish",
        "default": 8.0,
        "unit": "",
        "decimals": 0,
        "min": 0.0,
        "max": 16777215.0,
        "presets": [8.0],
        # A bitmask the extension only ever adds to: bit 3 (GPS lock) is
        # set, any other skipped checks are kept.
        "bits_set": True,
        "desc": "Bit 3 (value 8) skips only the GPS-lock arming check, so "
                "the fish still arms when there is no position to feed it "
                "(no boat fix, tether length unset, bench). Every other "
                "check stays on; bits already set are kept.",
    },
]

# What each managed parameter was actually set to at the end of mission
# 241, read off the vehicles' own dataflash dumps (tools/param_audit.py
# and tools/survey_end_params.py). The setup console shows this beside
# each target so an operator can see what the extension changes rather
# than having to trust that it changes the right things.
#
# Deliberately "as flown" and not "ArduSub default". For most of these
# the two are the same thing, but not all: ATC_RAT_RLL_D was 0.0004
# against an ArduSub default of 0.0036, and ATC_RAT_RLL_P had been walked
# from 0.11 down to 0.04 in two steps during the survey itself. Calling
# those a BlueROV2 value would have been wrong, and only the flown value
# is something the logs can actually prove.
PARAM_AS_FLOWN = {
    "PILOT_SPEED_UP": 100.0,
    "PILOT_SPEED_DN": 0.0,
    "MOT_THST_EXPO": 0.65,
    "PSC_D_POS_P": 3.0,
    "PSC_D_VEL_P": 8.0,
    "PSC_D_ACC_P": 0.05,
    "PSC_D_JERK": 50.0,
    "ATC_RAT_RLL_IMAX": 0.444,
    "ATC_RATE_R_MAX": 0.0,
    "ATC_RATE_P_MAX": 0.0,
    "ATC_ANG_RLL_P": 3.0,
    "ATC_RAT_RLL_D": 0.0004,
    "ATC_RAT_RLL_FLTE": 5.0,
    "ATC_RAT_RLL_FLTD": 2.0,
    # These the survey arrived at and we are preserving rather than
    # changing, so target == as-flown and the console shows no arrow.
    "ATC_RAT_RLL_P": 0.04,
    "RNGFND1_MAX": 100.0,
    "THR_DZ": 100.0,
    # Read off the 8 Dec fish log (00000108) rather than mission 241:
    # these were added for the logged position feed. POSXY, VELZ and
    # ARMING_SKIPCHK's bit 3 were already where the feed needs them.
    "GPS1_TYPE": 1.0,
    "EK3_SRC1_POSXY": 0.0,
    "EK3_SRC1_VELXY": 3.0,
    "EK3_SRC1_VELZ": 0.0,
    "ARMING_SKIPCHK": 16776767.0,
}

for _spec in PARAM_SPECS:
    if _spec["name"] in PARAM_AS_FLOWN:
        _spec["as_flown"] = PARAM_AS_FLOWN[_spec["name"]]
    # Every towfish parameter is part of the conversion away from stock
    # thruster-ROV behaviour, so all of them are enforced at startup. On
    # the boat only the ones carrying an explicit flag are: the rest are
    # survey preferences that belong to whoever is driving it, and the
    # boat may not even be the same hull between missions.
    if _spec["vehicle"] == "towfish":
        _spec["enforce"] = True
    else:
        _spec["enforce"] = bool(_spec.get("enforce"))

PARAM_SPECS_BY_NAME = {spec["name"]: spec for spec in PARAM_SPECS}

DEFAULT_PARAM_TARGETS = {spec["name"]: float(spec["default"])
                         for spec in PARAM_SPECS}


def _sanitize_param_targets(raw):
    """Coerce a saved/posted target map into ``{name: float}``.

    Unknown names are dropped and out-of-range values are clamped to the
    spec envelope, so a hand-edited config file or a stale browser tab
    can never push a nonsense value at an autopilot.
    """
    targets = dict(DEFAULT_PARAM_TARGETS)
    if not isinstance(raw, dict):
        return targets
    for name, value in raw.items():
        spec = PARAM_SPECS_BY_NAME.get(name)
        if spec is None:
            continue
        try:
            num = float(value)
        except (TypeError, ValueError):
            continue
        if num != num or num in (float("inf"), float("-inf")):
            continue
        targets[name] = max(float(spec["min"]), min(float(spec["max"]), num))
    return targets


# What a saved config's targets were reconciled against, so an upgrade
# can tell an operator's deliberate value apart from a stale copy of an
# older shipped recommendation. Populated at load; surfaced in /params.
_param_supersessions = []


def _reconcile_saved_targets(saved, saved_defaults):
    """Merge a saved target map with the shipped recommendations.

    Saving the full target map means a saved value shadows the shipped
    default forever, so improving a recommendation has no effect on any
    existing install. That is not theoretical: it is how a saved
    ATC_RAT_RLL_D of 0 outlived a shipped 0.0072 and got written to the
    vehicle as 0, leaving the fish with no roll rate damping at all.

    The fix is to record, alongside the targets, the defaults they were
    saved against. A saved value equal to the default of its day was
    never touched by anyone, so the current default supersedes it; a
    saved value that differs is a deliberate edit and survives.

    Configs written before that bookkeeping existed carry no defaults to
    compare against, so intent is unknowable. Those adopt the shipped
    set -- the whole point of this parameter list is converting a stock
    BlueROV2 to a towfish, and a half-applied conversion is worse than
    either end of it -- and every value that lost is recorded in
    :data:`_param_supersessions` so the operator can put back anything
    that really was deliberate.
    """
    global _param_supersessions
    targets = dict(DEFAULT_PARAM_TARGETS)
    superseded = []
    if not isinstance(saved, dict):
        _param_supersessions = superseded
        return targets

    legacy = not isinstance(saved_defaults, dict)
    clean = _sanitize_param_targets(saved)
    for name, shipped in DEFAULT_PARAM_TARGETS.items():
        if name not in saved:
            continue
        was = clean[name]
        if abs(was - shipped) <= max(1e-4, abs(shipped) * 1e-3):
            continue
        prior = None if legacy else saved_defaults.get(name)
        if prior is not None:
            try:
                prior = float(prior)
            except (TypeError, ValueError):
                prior = None
        if prior is not None and abs(was - prior) > max(1e-4,
                                                        abs(prior) * 1e-3):
            # Differs from the default it was saved against: a real edit.
            targets[name] = was
            continue
        superseded.append({"name": name, "saved": was, "shipped": shipped,
                           "reason": "no saved baseline" if legacy
                           else "was the shipped default at save time"})
    _param_supersessions = superseded
    if superseded:
        logger.warning(
            "Adopted shipped targets over %d saved value(s): %s",
            len(superseded),
            ", ".join(f"{s['name']} {s['saved']:g}->{s['shipped']:g}"
                      for s in superseded),
        )
    return targets


def _sanitize_tow_offset_m(raw, fallback=DEFAULT_TOW_OFFSET_M):
    """Coerce a saved/posted layback distance to a clamped float."""
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return fallback
    if num != num or num in (float("inf"), float("-inf")):
        return fallback
    return max(TOW_OFFSET_MIN_M, min(TOW_OFFSET_MAX_M, num))


def _sanitize_altitude_offset_m(raw, fallback=DEFAULT_ALTITUDE_OFFSET_M):
    """Coerce a saved/posted altitude offset to a clamped float.

    Unlike the layback this one is signed: a transducer below the
    waterline makes it positive, a camera mounted above the pressure
    sensor pushes it the other way.
    """
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return fallback
    if num != num or num in (float("inf"), float("-inf")):
        return fallback
    return max(ALTITUDE_OFFSET_MIN_M, min(ALTITUDE_OFFSET_MAX_M, num))


def _sanitize_tow_position_mode(raw, fallback=DEFAULT_TOW_POSITION_MODE):
    if not isinstance(raw, str):
        return fallback
    value = raw.strip().lower()
    return value if value in VALID_TOW_POSITION_MODES else fallback


def _sanitize_transect_spacing_m(raw, fallback=DEFAULT_TRANSECT_SPACING_M):
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return fallback
    if num != num or num in (float("inf"), float("-inf")):
        return fallback
    return max(0.0, min(TRANSECT_SPACING_MAX_M, num))


def _sanitize_tow_heading_source(raw, fallback=DEFAULT_TOW_HEADING_SOURCE):
    """Coerce a saved/posted heading-source name to a known mode."""
    if not isinstance(raw, str):
        return fallback
    value = raw.strip().lower()
    return value if value in VALID_TOW_HEADING_SOURCES else fallback


def _sanitize_pwm(raw, lo, hi, fallback):
    """Coerce a saved/posted PWM value into ``int`` and clamp to ``[lo, hi]``.

    NaN/inf and unparseable strings fall back to the default. Values that
    round to inside the neutral band the caller reserved (e.g. an "up"
    PWM at 1500) are treated as clearly out of range and clamped up to
    the minimum too, matching the widget's own ``clampJog``.
    """
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return int(fallback)
    if num != num or num in (float("inf"), float("-inf")):
        return int(fallback)
    return int(max(lo, min(hi, round(num))))


def _sanitize_jog_up_pwm(raw, fallback=DEFAULT_JOG_UP_PWM):
    return _sanitize_pwm(raw, JOG_UP_PWM_MIN, JOG_UP_PWM_MAX, fallback)


def _sanitize_jog_down_pwm(raw, fallback=DEFAULT_JOG_DOWN_PWM):
    return _sanitize_pwm(raw, JOG_DOWN_PWM_MIN, JOG_DOWN_PWM_MAX, fallback)


def _sanitize_float(raw, lo, hi, fallback):
    """Same shape as :func:`_sanitize_pwm` for continuous knobs."""
    try:
        num = float(raw)
    except (TypeError, ValueError):
        return float(fallback)
    if num != num or num in (float("inf"), float("-inf")):
        return float(fallback)
    return float(max(lo, min(hi, num)))


def _sanitize_surf_target_altitude_m(raw, fallback=DEFAULT_SURF_TARGET_ALTITUDE_M):
    return _sanitize_float(raw, SURF_TARGET_ALTITUDE_MIN_M,
                           SURF_TARGET_ALTITUDE_MAX_M, fallback)


def _sanitize_surf_deadband_m(raw, fallback=DEFAULT_SURF_DEADBAND_M):
    return _sanitize_float(raw, SURF_DEADBAND_MIN_M,
                           SURF_DEADBAND_MAX_M, fallback)


def _sanitize_surf_full_scale_error_m(raw, fallback=DEFAULT_SURF_FULL_SCALE_ERROR_M):
    return _sanitize_float(raw, SURF_FULL_SCALE_ERROR_MIN_M,
                           SURF_FULL_SCALE_ERROR_MAX_M, fallback)


def _sanitize_surf_max_depth_m(raw, fallback=DEFAULT_SURF_MAX_DEPTH_M):
    return _sanitize_float(raw, SURF_MAX_DEPTH_MIN_M,
                           SURF_MAX_DEPTH_MAX_M, fallback)


def _sanitize_tether_length_m(raw, fallback=DEFAULT_TETHER_LENGTH_M):
    return _sanitize_float(raw, TETHER_LENGTH_MIN_M,
                           TETHER_LENGTH_MAX_M, fallback)


def _sanitize_autoright_vertical_pwm(raw, fallback=DEFAULT_AUTORIGHT_VERTICAL_PWM):
    return int(round(_sanitize_float(raw, AUTORIGHT_VERTICAL_PWM_MIN,
                                     AUTORIGHT_VERTICAL_PWM_MAX, fallback)))


def _sanitize_autoright_roll_frac(raw, fallback=DEFAULT_AUTORIGHT_ROLL_FRAC):
    return _sanitize_float(raw, 0.0, 1.0, fallback)


def _sanitize_twist_turns(raw):
    return _sanitize_float(raw, -1000.0, 1000.0, 0.0)


def _effective_depth_ceiling_m():
    """Return the effective ceiling depth in metres.

    ``surf_max_depth_m`` is the operator's hard cap. When the tether
    length is configured (> 0), the ceiling is additionally squeezed
    by :data:`TETHER_SAFE_SCOPE_FRAC` so the fish cannot be flown
    beyond the amount of cable available -- a common way to stall
    the vertical thruster on the tether itself.
    """
    ceiling = float(surf_max_depth_m)
    if tether_length_m and tether_length_m > 0:
        ceiling = min(ceiling, TETHER_SAFE_SCOPE_FRAC * float(tether_length_m))
    return max(SURF_MAX_DEPTH_MIN_M, ceiling)


# ── Camera capability flag ────────────────────────────────────────────────
# Fixed-focus/fixed-zoom 4k Cam variant: zoom and focus controls are hidden
# and the boot worker only seats tilt. Set to True to restore the
# variable-zoom 4k Cam (RadCam) UI, presets, and boot commands -- every
# route, persisted preset, MAVLink writer, and EXIF path below is left in
# place so restoring is a one-line flip.
#
# The widget reads this off /status (has_zoom_focus) so a later on-the-fly
# switch can simply promote it to a /config key without another UI change.
HAS_ZOOM_FOCUS = False


# ── Camera tilt hold ─────────────────────────────────────────────────────
# The CAM tab's tilt arrows step the mount by CAMERA_TILT_STEP_PWM worth of
# SERVO16 travel from the last commanded angle, and the fly page's TILT DOWN resets it to straight
# down. The mount runs MAVLINK_TARGETING, so the autopilot holds whatever
# pitch it was last sent; persisting the angle means a container restart
# reseats the operator's tilt instead of snapping back to straight down.
# Limits mirror MNT1_PITCH_MIN / MNT1_PITCH_MAX.
CAMERA_TILT_MIN_DEG = TILT_PITCH_DOWN_DEG
CAMERA_TILT_MAX_DEG = 70.0
# Step size in servo microseconds. The mount only takes angles, so the
# route converts this to degrees through the SERVO16 calibration below
# (TILT_PWM_MIN/MAX <-> MNT1_PITCH_MIN/MAX): 3 us is ~0.32 deg.
CAMERA_TILT_STEP_PWM = 3
DEFAULT_CAMERA_TILT_DEG = TILT_PITCH_DOWN_DEG


def _sanitize_camera_tilt_deg(raw, fallback=DEFAULT_CAMERA_TILT_DEG):
    return _sanitize_float(raw, CAMERA_TILT_MIN_DEG, CAMERA_TILT_MAX_DEG, fallback)


# ── Optics defaults + user-named presets ─────────────────────────────────
# The widget's OPTICS PRESETS section persists two things through /config:
#
#   optics_default  {zoom_pct, focus_pct}
#       Applied on extension boot after the tilt/zoom-out kick, so a
#       cold container comes up on the operator's chosen survey rig without
#       an extra button press. Seeded from the last mission's survey mark
#       (SERVO11=935, SERVO12=1637 -- the same 61.03 % commanded by the
#       earlier SNAP TO TRIM path).
#
#   optics_presets  [{name, zoom_pct, focus_pct}, ...]
#       Named zoom/focus combinations the operator saves from the widget.
#       Each chip in the CAM panel maps to one entry; clicking the chip
#       fires both channels back to those percentages.
#
# Percentages (0..100) rather than raw PWMs, matching the range the
# /optics/focus and /optics/zoom endpoints already speak.
DEFAULT_OPTICS_DEFAULT = {"zoom_pct": 0.0, "focus_pct": 61.03}
DEFAULT_OPTICS_PRESETS = [
    {"name": "SURVEY", "zoom_pct": 0.0, "focus_pct": 61.03},
]
_OPTICS_PRESET_NAME_MAX = 16
# Widget renders each chip as a full-height pill with a delete affordance;
# more than four crowds the CAM tab and starts to wrap. The sanitizer drops
# excess entries silently, and the widget's SAVE CURRENT button greys out
# once this ceiling is hit so it also serves as visible feedback.
_OPTICS_PRESET_LIST_MAX = 4


def _clamp_pct(value, fallback):
    try:
        v = float(value)
    except (TypeError, ValueError):
        return float(fallback)
    if v != v or v in (float("inf"), float("-inf")):
        return float(fallback)
    return float(max(0.0, min(100.0, v)))


def _sanitize_optics_default(raw):
    if not isinstance(raw, dict):
        return dict(DEFAULT_OPTICS_DEFAULT)
    return {
        "zoom_pct":  _clamp_pct(raw.get("zoom_pct"),  DEFAULT_OPTICS_DEFAULT["zoom_pct"]),
        "focus_pct": _clamp_pct(raw.get("focus_pct"), DEFAULT_OPTICS_DEFAULT["focus_pct"]),
    }


def _sanitize_optics_presets(raw):
    """Whitelist the list into ``{name, zoom_pct, focus_pct}`` entries.

    - name is trimmed, upper-cased and clipped so a rogue string cannot
      wallpaper the button row;
    - percentages are clamped to 0..100 through :func:`_clamp_pct`;
    - duplicate names collapse to the last-writer entry, so a widget
      "save current" over an existing chip just updates it in place;
    - the list is capped at :data:`_OPTICS_PRESET_LIST_MAX` chips so a
      runaway saver cannot overflow the panel.
    """
    if not isinstance(raw, list):
        return [dict(p) for p in DEFAULT_OPTICS_PRESETS]
    out = []
    seen = set()
    for entry in raw:
        if not isinstance(entry, dict):
            continue
        name = str(entry.get("name", "")).strip().upper()[:_OPTICS_PRESET_NAME_MAX]
        if not name:
            continue
        preset = {
            "name": name,
            "zoom_pct":  _clamp_pct(entry.get("zoom_pct"),  DEFAULT_OPTICS_DEFAULT["zoom_pct"]),
            "focus_pct": _clamp_pct(entry.get("focus_pct"), DEFAULT_OPTICS_DEFAULT["focus_pct"]),
        }
        if name in seen:
            out = [p for p in out if p["name"] != name]
        seen.add(name)
        out.append(preset)
        if len(out) >= _OPTICS_PRESET_LIST_MAX:
            break
    return out


# --- Delphis acoustic modem (boat-to-fish range) ------------------------
DEFAULT_DELPHIS_PEER = 1           # the boat unit's modem address
DEFAULT_DELPHIS_RATE_HZ = 2.0
DEFAULT_WATER_SALINITY_PSU = 35.0
DEFAULT_BOAT_MODEM_DEPTH_M = 0.2   # boat transducer below the waterline


def _sanitize_delphis_config(raw):
    """The five Delphis settings from a saved or posted dict, clamped."""
    def num(key, default, lo, hi):
        try:
            v = float(raw.get(key, default))
        except (TypeError, ValueError):
            return default
        if v != v:
            return default
        return max(lo, min(hi, v))
    port = raw.get("delphis_port") or ""
    port = str(port).strip()
    if port and not port.startswith("/dev/"):
        port = ""
    return {
        "delphis_port": port,
        "delphis_peer": int(num("delphis_peer", DEFAULT_DELPHIS_PEER, 0, 255)),
        "delphis_rate_hz": num("delphis_rate_hz", DEFAULT_DELPHIS_RATE_HZ, 0.2, 4.0),
        "water_salinity_psu": num("water_salinity_psu", DEFAULT_WATER_SALINITY_PSU, 0.0, 42.0),
        "boat_modem_depth_m": num("boat_modem_depth_m", DEFAULT_BOAT_MODEM_DEPTH_M, 0.0, 5.0),
    }


def load_config():
    """Load persisted configuration from disk, returning defaults on failure."""
    defaults = {
        "tow_vehicle_ip": DEFAULT_TOW_VEHICLE_IP,
        "container_format": DEFAULT_CONTAINER_FORMAT,
        "stream_protocol": DEFAULT_STREAM_PROTOCOL,
        "snapshot_url": DEFAULT_SNAPSHOT_URL,
        "transect_capture_type": DEFAULT_TRANSECT_CAPTURE_TYPE,
        "storage_preference": DEFAULT_STORAGE_PREFERENCE,
        "awb_loop_enabled": DEFAULT_AWB_LOOP_ENABLED,
        "param_targets": dict(DEFAULT_PARAM_TARGETS),
        "param_target_defaults": dict(DEFAULT_PARAM_TARGETS),
        "tow_offset_m": DEFAULT_TOW_OFFSET_M,
        "tow_heading_source": DEFAULT_TOW_HEADING_SOURCE,
        "tow_position_mode": DEFAULT_TOW_POSITION_MODE,
        "transect_spacing_m": DEFAULT_TRANSECT_SPACING_M,
        "altitude_offset_m": DEFAULT_ALTITUDE_OFFSET_M,
        "jog_up_pwm": DEFAULT_JOG_UP_PWM,
        "jog_down_pwm": DEFAULT_JOG_DOWN_PWM,
        "surf_target_altitude_m": DEFAULT_SURF_TARGET_ALTITUDE_M,
        "surf_deadband_m": DEFAULT_SURF_DEADBAND_M,
        "surf_full_scale_error_m": DEFAULT_SURF_FULL_SCALE_ERROR_M,
        "surf_max_depth_m": DEFAULT_SURF_MAX_DEPTH_M,
        "tether_length_m": DEFAULT_TETHER_LENGTH_M,
        "autoright_enabled": DEFAULT_AUTORIGHT_ENABLED,
        "autoright_vertical_pwm": DEFAULT_AUTORIGHT_VERTICAL_PWM,
        "autoright_roll_frac": DEFAULT_AUTORIGHT_ROLL_FRAC,
        "tether_twist_turns": 0.0,
        "autopilot_position_feed": True,
        "autopilot_restart_flagged_at": None,
        "autopilot_restart_param": None,
        "delphis_port": "",
        "delphis_peer": DEFAULT_DELPHIS_PEER,
        "delphis_rate_hz": DEFAULT_DELPHIS_RATE_HZ,
        "water_salinity_psu": DEFAULT_WATER_SALINITY_PSU,
        "boat_modem_depth_m": DEFAULT_BOAT_MODEM_DEPTH_M,
        "optics_default": dict(DEFAULT_OPTICS_DEFAULT),
        "optics_presets": [dict(p) for p in DEFAULT_OPTICS_PRESETS],
        "camera_tilt_deg": DEFAULT_CAMERA_TILT_DEG,
        "transect_armed": False,
        "transect_armed_capture_type": None,
    }
    try:
        if os.path.exists(CONFIG_FILE):
            with open(CONFIG_FILE, 'r') as f:
                saved = json.load(f)
            defaults.update(saved)
    except Exception as e:
        logger.warning(f"Could not load config file: {e}")
    if defaults["container_format"] not in VALID_CONTAINER_FORMATS:
        defaults["container_format"] = DEFAULT_CONTAINER_FORMAT
    if defaults["stream_protocol"] not in VALID_STREAM_PROTOCOLS:
        defaults["stream_protocol"] = DEFAULT_STREAM_PROTOCOL
    if not isinstance(defaults["snapshot_url"], str) or not defaults["snapshot_url"].strip():
        defaults["snapshot_url"] = DEFAULT_SNAPSHOT_URL
    if defaults["transect_capture_type"] not in VALID_TRANSECT_CAPTURE_TYPES:
        defaults["transect_capture_type"] = DEFAULT_TRANSECT_CAPTURE_TYPE
    if defaults["storage_preference"] not in VALID_STORAGE_PREFERENCES:
        defaults["storage_preference"] = DEFAULT_STORAGE_PREFERENCE
    defaults["awb_loop_enabled"] = bool(defaults.get("awb_loop_enabled",
                                                     DEFAULT_AWB_LOOP_ENABLED))
    defaults["param_targets"] = _reconcile_saved_targets(
        defaults.get("param_targets"), defaults.get("param_target_defaults"))
    # Stamp the recommendations these targets were reconciled against so
    # the next upgrade can tell a deliberate edit from a stale copy.
    defaults["param_target_defaults"] = dict(DEFAULT_PARAM_TARGETS)
    defaults["tow_offset_m"] = _sanitize_tow_offset_m(
        defaults.get("tow_offset_m"))
    defaults["tow_heading_source"] = _sanitize_tow_heading_source(
        defaults.get("tow_heading_source"))
    defaults["tow_position_mode"] = _sanitize_tow_position_mode(
        defaults.get("tow_position_mode"))
    defaults["transect_spacing_m"] = _sanitize_transect_spacing_m(
        defaults.get("transect_spacing_m"))
    defaults["altitude_offset_m"] = _sanitize_altitude_offset_m(
        defaults.get("altitude_offset_m"))
    defaults["jog_up_pwm"] = _sanitize_jog_up_pwm(defaults.get("jog_up_pwm"))
    defaults["jog_down_pwm"] = _sanitize_jog_down_pwm(defaults.get("jog_down_pwm"))
    defaults["surf_target_altitude_m"] = _sanitize_surf_target_altitude_m(
        defaults.get("surf_target_altitude_m"))
    defaults["surf_deadband_m"] = _sanitize_surf_deadband_m(
        defaults.get("surf_deadband_m"))
    defaults["surf_full_scale_error_m"] = _sanitize_surf_full_scale_error_m(
        defaults.get("surf_full_scale_error_m"))
    defaults["surf_max_depth_m"] = _sanitize_surf_max_depth_m(
        defaults.get("surf_max_depth_m"))
    defaults["tether_length_m"] = _sanitize_tether_length_m(
        defaults.get("tether_length_m"))
    defaults["autoright_enabled"] = bool(defaults.get("autoright_enabled", True))
    defaults["autoright_vertical_pwm"] = _sanitize_autoright_vertical_pwm(
        defaults.get("autoright_vertical_pwm"))
    defaults["autoright_roll_frac"] = _sanitize_autoright_roll_frac(
        defaults.get("autoright_roll_frac"))
    defaults["tether_twist_turns"] = _sanitize_twist_turns(
        defaults.get("tether_twist_turns"))
    defaults["autopilot_position_feed"] = bool(
        defaults.get("autopilot_position_feed", True))
    defaults.update(_sanitize_delphis_config(defaults))
    flagged = defaults.get("autopilot_restart_flagged_at")
    defaults["autopilot_restart_flagged_at"] = (
        float(flagged) if isinstance(flagged, (int, float)) else None)
    defaults["autopilot_restart_param"] = (
        str(defaults["autopilot_restart_param"])
        if defaults["autopilot_restart_flagged_at"] is not None
        and defaults.get("autopilot_restart_param") else None)
    defaults["optics_default"] = _sanitize_optics_default(defaults.get("optics_default"))
    defaults["optics_presets"] = _sanitize_optics_presets(defaults.get("optics_presets"))
    defaults["camera_tilt_deg"] = _sanitize_camera_tilt_deg(
        defaults.get("camera_tilt_deg"))
    defaults["transect_armed"] = bool(defaults.get("transect_armed"))
    if defaults.get("transect_armed_capture_type") not in VALID_TRANSECT_CAPTURE_TYPES:
        defaults["transect_armed_capture_type"] = None
    return defaults

def save_config(cfg):
    """Persist configuration dict to disk."""
    try:
        os.makedirs(os.path.dirname(CONFIG_FILE), exist_ok=True)
        with open(CONFIG_FILE, 'w') as f:
            json.dump(cfg, f, indent=2)
    except Exception as e:
        logger.error(f"Could not save config file: {e}")

def _blueboat_gps_url():
    return _tow_mavlink_url('GLOBAL_POSITION_INT')

def _blueboat_attitude_url():
    return _tow_mavlink_url('ATTITUDE')

def _blueboat_vfr_hud_url():
    return _tow_mavlink_url('VFR_HUD')

# The boat's SYSID_THISMAV is often 2 so it can share a MAVLink network
# with the towfish (sysid 1) without colliding. mavlink2rest indexes
# messages by that id, so hardcoding vehicles/1/components/1 looks like
# "no link" even when the boat pings: vehicle 1 is just BlueOS companion
# computers, and the ArduRover HEARTBEAT lives at 2/1. Cached so the
# transect poll and GPS reads don't refetch the vehicle tree at 3 Hz.
_BOAT_ID_TTL_S = 20.0
_boat_ids_lock = threading.Lock()
_boat_ids = {
    "ip": None,
    "sys": 1,
    "comp": 1,
    "checked_at": 0.0,
    "discovered": False,
}


def _invalidate_boat_ids():
    with _boat_ids_lock:
        _boat_ids["checked_at"] = 0.0
        _boat_ids["ip"] = None
        _boat_ids["discovered"] = False


def _boat_vehicle_ids():
    """Return ``(system_id, component_id)`` for the tow-boat autopilot."""
    now = time.monotonic()
    with _boat_ids_lock:
        ip = tow_vehicle_ip
        cached = (
            _boat_ids["ip"] == ip
            and (now - _boat_ids["checked_at"]) < _BOAT_ID_TTL_S
        )
        if cached:
            return _boat_ids["sys"], _boat_ids["comp"]

    found = discover_autopilot(
        f"http://{ip}/mavlink2rest",
        prefer_mavtypes=BOAT_MAVTYPES,
    )

    with _boat_ids_lock:
        _boat_ids["ip"] = ip
        _boat_ids["checked_at"] = time.monotonic()
        if found:
            sysid, comp = found
            if (not _boat_ids["discovered"]
                    or (sysid, comp) != (_boat_ids["sys"], _boat_ids["comp"])):
                logger.info("Tow boat autopilot at MAVLink %s/%s", sysid, comp)
            _boat_ids["sys"], _boat_ids["comp"] = sysid, comp
            _boat_ids["discovered"] = True
        elif not _boat_ids["discovered"]:
            _boat_ids["sys"], _boat_ids["comp"] = 1, 1
        return _boat_ids["sys"], _boat_ids["comp"]

def _tow_mavlink_url(msg_name):
    """Compose a mavlink2rest URL on the tow vehicle for one message name.

    Used by ``get_mission_state()`` to read mission/navigation messages
    from the ArduRover-based tow vehicle (HEARTBEAT, MISSION_CURRENT,
    NAV_CONTROLLER_OUTPUT, ...). Same host as the BlueBoat GPS / VFR_HUD
    helpers above. Vehicle/component are discovered from the boat's
    HEARTBEAT rather than assumed to be 1/1.
    """
    sysid, comp = _boat_vehicle_ids()
    return (f'http://{tow_vehicle_ip}/mavlink2rest/mavlink/vehicles/'
            f'{sysid}/components/{comp}/messages/{msg_name}')


# Sonar source discovery -- see ``_boat_sonar_ids`` below. Held apart
# from the autopilot cache because the Ping1D publishes DISTANCE_SENSOR
# faster than the autopilot's echo (~5 Hz of new values at 1/194 on 4 Nov
# vs ~1 Hz at 2/1) and lives on a different (system, component) pair, so
# tying them together would force the sonar loop to re-inspect the
# vehicle tree whenever the autopilot cache expired.
_SONAR_ID_TTL_S = 60.0  # rarely changes; component-id migrations are rare
_sonar_ids_lock = threading.Lock()
_sonar_ids = {
    "ip": None,
    "sys": None,      # None while un-discovered so the sampler can tell
    "comp": None,     # a discovery miss from a legitimate 1/1
    "freq_hz": 0.0,
    "checked_at": 0.0,
    "discovered": False,
}


def _pick_fastest_distance_sensor(vehicles: dict):
    """Return ``(sysid, compid, freq_hz)`` for the fastest DISTANCE_SENSOR.

    ``vehicles`` is the JSON body of ``/mavlink2rest/mavlink/vehicles``.
    We look at every (system, component) pair, keep the one whose
    ``DISTANCE_SENSOR`` has the highest live ``frequency``, and return
    ``None`` if nothing publishes one. A publisher that fills in
    ``signal_quality`` beats a faster one that leaves it 0 ("unknown"):
    the sample gate rejects unrated soundings, so the fast-but-unrated
    source would otherwise starve the ring buffer and the depth readout.

    Discovering by measured rate rather than hardcoding ``1/194``
    survives the Ping driver migrating to a different component id --
    a real risk since BlueOS extensions renumber themselves on some
    restarts.
    """
    if not isinstance(vehicles, dict):
        return None
    best = None
    for sysid_str, veh in vehicles.items():
        try:
            sysid = int(sysid_str)
        except (TypeError, ValueError):
            continue
        components = (veh or {}).get("components")
        if not isinstance(components, dict):
            continue
        for compid_str, comp in components.items():
            try:
                compid = int(compid_str)
            except (TypeError, ValueError):
                continue
            msgs = (comp or {}).get("messages")
            if not isinstance(msgs, dict):
                continue
            ds = msgs.get("DISTANCE_SENSOR")
            if not isinstance(ds, dict):
                continue
            freq = (((ds.get("status") or {}).get("time") or {})
                    .get("frequency"))
            if not isinstance(freq, (int, float)):
                freq = 0.0
            quality = (ds.get("message") or {}).get("signal_quality")
            rated = isinstance(quality, (int, float)) and quality > 0
            rank = (rated, float(freq))
            if best is None or rank > best[0]:
                best = (rank, (sysid, compid, float(freq)))
    return best[1] if best is not None else None


def _boat_sonar_ids():
    """Return ``(system_id, component_id)`` for the fastest DISTANCE_SENSOR.

    Falls back to the autopilot's (system, component) when nothing on
    the boat publishes DISTANCE_SENSOR yet -- that path still reads a
    valid rangefinder echo through the autopilot, just at 1 Hz instead
    of the Ping driver's ~5 Hz.
    """
    now = time.monotonic()
    with _sonar_ids_lock:
        ip = tow_vehicle_ip
        cached = (
            _sonar_ids["ip"] == ip
            and _sonar_ids["sys"] is not None
            and (now - _sonar_ids["checked_at"]) < _SONAR_ID_TTL_S
        )
        if cached:
            return _sonar_ids["sys"], _sonar_ids["comp"]

    freq_hz = 0.0
    picked = None
    try:
        resp = _HTTP.get(f"http://{ip}/mavlink2rest/mavlink/vehicles",
                         timeout=_MISSION_HTTP_TIMEOUT_S)
        if resp.status_code == 200 and resp.content:
            picked = _pick_fastest_distance_sensor(resp.json())
    except Exception as e:
        logger.debug("sonar discovery at %s failed: %s", ip, e)

    if picked is not None:
        sysid, compid, freq_hz = picked
    else:
        # Nothing published DISTANCE_SENSOR at all; fall back to
        # whichever component the autopilot is on so the sampler still
        # gets whatever rangefinder echo the autopilot might publish
        # later. Not tied to the autopilot cache -- we don't refresh
        # this fallback the way the autopilot cache does -- but the
        # sysid rarely changes, and a bad guess just means one more
        # discovery attempt on the next TTL expiry.
        sysid, compid = _boat_vehicle_ids()

    with _sonar_ids_lock:
        _sonar_ids["ip"] = ip
        _sonar_ids["checked_at"] = time.monotonic()
        if (not _sonar_ids["discovered"]
                or (sysid, compid) != (_sonar_ids["sys"], _sonar_ids["comp"])
                or abs(freq_hz - _sonar_ids["freq_hz"]) > 0.25):
            logger.info(
                "Boat sonar source: MAVLink %s/%s (%.2f Hz DISTANCE_SENSOR)",
                sysid, compid, freq_hz,
            )
        _sonar_ids["sys"] = sysid
        _sonar_ids["comp"] = compid
        _sonar_ids["freq_hz"] = freq_hz
        _sonar_ids["discovered"] = True
        return sysid, compid


def _sonar_mavlink_url():
    """URL of the fastest DISTANCE_SENSOR publisher on the boat.

    The Ping1D driver on this rig publishes DISTANCE_SENSOR at ~5 Hz
    on ``1/194`` while the ArduRover autopilot echoes the same range at
    ~1 Hz on ``2/1``. Both carry identical ``current_distance`` numbers
    but different ``max_distance`` envelopes -- the raw driver reports
    the sensor's actual 12 m ceiling and the autopilot echo clips to
    ``RNGFND1_MAX`` (50 m in the 4 Nov boat log; 7 m in the field before
    that parameter was raised). Reading from the fast publisher stops
    the ring buffer from wasting slots on duplicate soundings and stops
    ``RNGFND1_MAX`` acting as a de facto filter -- the sample gate on
    ``signal_quality`` below is what replaces that filter.
    """
    sysid, comp = _boat_sonar_ids()
    return (f'http://{tow_vehicle_ip}/mavlink2rest/mavlink/vehicles/'
            f'{sysid}/components/{comp}/messages/DISTANCE_SENSOR')

# ── ArduRover constants ──────────────────────────────────────────────────
# Custom mode numbers for ArduRover (Plane / Sub / Copter use different
# tables). AUTO is the only mode we care about for transect triggering.
# See https://ardupilot.org/rover/docs/parameters.html#mode-rc-or-channel
ROVER_MODE_AUTO = 10
# base_mode field on HEARTBEAT: bit 0x80 == MAV_MODE_FLAG_SAFETY_ARMED
MAV_MODE_FLAG_SAFETY_ARMED = 0x80

# How long ``get_mission_state()`` waits for one mavlink2rest GET. Has to
# stay short: the TransectMonitor calls this at ~3 Hz, and the tow vehicle
# can briefly be slow when MAVLink is congested mid-mission.
_MISSION_HTTP_TIMEOUT_S = 0.6

def _mav_get_message(url):
    """Single mavlink2rest GET, returning the ``message`` dict or None.

    ``NAV_CONTROLLER_OUTPUT`` returns an empty body (zero bytes) when the
    autopilot is idle, which json.loads chokes on; we treat any unparseable
    or non-200 response as "not currently available" rather than an error.
    """
    try:
        resp = _HTTP.get(url, timeout=_MISSION_HTTP_TIMEOUT_S)
        if resp.status_code != 200 or not resp.content:
            return None
        try:
            data = resp.json()
        except ValueError:
            return None
        msg = data.get('message')
        if not isinstance(msg, dict):
            return None
        # Stash the freshness timestamp on the dict so callers (the
        # STATUSTEXT dedup, in particular) can tell whether the same
        # payload was reposted vs a genuinely new sample.
        msg['__last_update'] = (data.get('status', {})
                                 .get('time', {})
                                 .get('last_update'))
        return msg
    except Exception as e:
        logger.debug("mavlink2rest GET %s failed: %s", url, e)
        return None

# Minimum signal quality a DISTANCE_SENSOR reading must carry before it
# is stored or shown. DISTANCE_SENSOR.signal_quality is 0..100 with 0
# meaning "unknown" (either the driver did not populate it, or the
# firmware is too old to publish it); an unknown quality is treated as
# failing the floor, not passing it. Ping1D reports low integers when
# it has lost bottom lock -- an in-air return around 90 m at quality 17
# still sits inside the driver's [min, max] window, so range alone does
# not reject it. Anything reported below this floor is dropped from the
# ring buffer and blanked on the water-depth readout.
_SONAR_MIN_QUALITY = 90
# Physical cap replacing the autopilot echo's ``RNGFND1_MAX`` filter.
# Wider than any real survey range this vehicle will fly, but tight
# enough that a bad-lock 90 m return still gets rejected. Matches the
# Ping1D driver's 30 m spec ceiling.
_SONAR_MAX_RANGE_M = 30.0


def get_ping_sonar_snapshot():
    """Read the BlueBoat's Ping sonar (published as DISTANCE_SENSOR) from
    the tow vehicle's mavlink2rest.

    Returns metres of water below the surface craft plus the sensor's
    range envelope and confidence, or ``None`` when the boat is
    unreachable / not publishing a distance sensor. Because the tow
    vehicle's mavlink2rest runs *on the boat*, an offline boat makes the
    GET time out and yields None (no risk of a stale cached reading).

    ``current_distance``/min/max are centimetres per the MAVLink spec.
    Ping1D reports downward (orientation PITCH_270), so this is the depth
    of water under the boat -- independent of the towfish's own baro depth.

    The snapshot carries ``last_update`` (mavlink2rest's server-side
    stamp for the underlying MAVLink packet) so the sonar history loop
    can dedupe repeated GETs of the same underlying reading -- a
    concern once we poll faster than the publisher.
    """
    msg = _mav_get_message(_sonar_mavlink_url())
    if not msg:
        return None
    cur = msg.get('current_distance')
    if not isinstance(cur, (int, float)):
        return None

    def _cm_to_m(v):
        return round(v / 100.0, 2) if isinstance(v, (int, float)) else None

    mn = msg.get('min_distance')
    mx = msg.get('max_distance')
    # Ping1D reports current_distance well beyond max_distance when it has
    # no bottom lock (e.g. in air, or water deeper than its range). Treat a
    # reading outside [min, max] as "no lock" so the widget shows -- rather
    # than a bogus range like 90 m.
    in_range = (isinstance(mn, (int, float)) and isinstance(mx, (int, float))
                and mn <= cur <= mx)
    quality = msg.get('signal_quality')
    orientation = msg.get('orientation')
    if isinstance(orientation, dict):
        orientation = orientation.get('type')
    return {
        "distance_m": _cm_to_m(cur),
        "min_m": _cm_to_m(mn),
        "max_m": _cm_to_m(mx),
        "in_range": in_range,
        # DISTANCE_SENSOR.signal_quality: 0..100, 0 == "unknown". Absent on
        # older Ping firmware, so pass through only when it's a real number.
        "signal_quality": (quality if isinstance(quality, (int, float)) and quality > 0
                           else None),
        # Floor shared with SonarHistory._classify_sample and the widget
        # water-depth cell. A reported quality under this value is not a
        # depth we will display or fly on.
        "min_signal_quality": _SONAR_MIN_QUALITY,
        "orientation": orientation,
        # Server-side timestamp of the last mavlink2rest update for this
        # message. Same string across repeated GETs of an idle publisher,
        # so :class:`SonarHistory` can compare it to skip duplicate
        # samples once the loop rate exceeds the sensor rate.
        "last_update": msg.get('__last_update'),
    }


class SonarHistory:
    """Timestamped ring buffer of boat soundings, read back at a delay.

    The Ping transducer is at the tow point and the camera is ``layback``
    metres astern, so a sounding taken now describes seabed the fish
    reaches ``layback / speed`` seconds later. Sampling into a buffer and
    reading it back at that delay lines the two instruments up over the
    same patch of ground; using the instantaneous reading instead biases
    every altitude by the local bottom slope.

    Sampling runs on its own thread so the capture loop's per-frame
    telemetry fetch stays a lock-free lookup and gains no HTTP latency.
    """

    def __init__(self):
        # (monotonic_ts, depth_m, boat_lat, boat_lon); lat/lon None without a fix.
        self._samples = collections.deque()
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self._speed_ms = None
        self._last_error = None
        # Server-side stamp of the most recent DISTANCE_SENSOR update
        # accepted into the ring buffer. Used to skip duplicate GETs of
        # the same underlying reading now that the loop polls faster
        # than the sensor publishes, and exposed via
        # :meth:`last_update_id` so the surf-track tick can gate its
        # terrain half on "a new sounding has arrived".
        self._last_update_id = None
        # Number of samples rejected since the last accepted one, and
        # the last reason -- surfaced in :meth:`snapshot` so a widget
        # can distinguish a Ping bottom-lock dropout from a dead link.
        self._rejects_since_ok = 0
        self._last_reject_reason = None

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name="sonar-history")
        self._thread.start()
        logger.info("Sonar history sampler started (%.1f Hz, %.0fs window)",
                    1.0 / _SONAR_SAMPLE_PERIOD_S, _SONAR_HISTORY_S)

    def stop(self):
        self._stop.set()

    def _run(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                # One GLOBAL_POSITION_INT read gives the boat's position
                # (where the sounding was taken) and its speed.
                fix = get_blueboat_fix()
                speed = fix["speed"] if fix else get_blueboat_speed()
                self.sample_once(get_ping_sonar_snapshot(), speed, fix)
                self._last_error = None
            except Exception as e:  # never let the sampler die
                self._last_error = str(e)
                logger.debug("Sonar history sample failed: %s", e)
            self._stop.wait(max(0.0, _SONAR_SAMPLE_PERIOD_S - (time.monotonic() - t0)))

    def sample_once(self, snap, speed, fix=None):
        """One sampler pass: gate ``snap`` and buffer it with the boat's
        position from ``fix`` (``{"lat", "lon"}`` or None), note ``speed``.

        Split out of :meth:`_run` so the simulator can drive the same
        gate and buffer on its own clock.
        """
        now = time.monotonic()
        accepted, reject = self._classify_sample(snap)
        with self._lock:
            # NaN compares false against itself, which is how a
            # bad speed would otherwise slip past the guard and
            # poison every subsequent delay.
            if isinstance(speed, (int, float)) and speed == speed:
                self._speed_ms = float(speed)
            if accepted is not None:
                distance_m, update_id = accepted
                lat = fix.get("lat") if fix else None
                lon = fix.get("lon") if fix else None
                self._samples.append((now, distance_m, lat, lon))
                self._last_update_id = update_id
                self._rejects_since_ok = 0
                self._last_reject_reason = None
            elif reject is not None:
                # ``reject == "duplicate"`` just means the
                # publisher has not produced a new packet yet;
                # it is *not* a bottom-lock failure and should
                # not be counted against link health.
                if reject != "duplicate":
                    self._rejects_since_ok += 1
                    self._last_reject_reason = reject
            cutoff = now - _SONAR_HISTORY_S
            while self._samples and self._samples[0][0] < cutoff:
                self._samples.popleft()

    def _classify_sample(self, snap):
        """Decide whether ``snap`` should join the ring buffer.

        Returns ``(accepted, reject_reason)`` -- exactly one is not
        None. ``accepted`` is ``(distance_m, update_id)`` on success.
        ``reject_reason`` is a short string: ``"no_link"`` when the GET
        failed / returned nothing, ``"duplicate"`` when the publisher
        has not produced a fresh packet since we last stored one,
        ``"out_of_range"`` when the reading is outside the sensor's
        own [min, max] window (the Ping ships wild ranges on lost lock,
        so this is the primary bottom-lock filter), ``"over_cap"`` when
        the reading exceeds :data:`_SONAR_MAX_RANGE_M` (a physical
        backstop for the moment ``in_range`` is loosened by the driver
        moving to a wider envelope), and ``"low_quality"`` when the
        driver reports no ``signal_quality`` or one under
        :data:`_SONAR_MIN_QUALITY` (the same floor the widget uses to
        blank the water-depth readout).

        A missing quality (``None``: the publisher sent 0 / "unknown")
        is rejected rather than trusted -- an unrated sounding is exactly
        the reading the floor exists to keep out of altitude and surf
        track. :func:`_pick_fastest_distance_sensor` prefers a publisher
        that does rate its soundings, so this only bites when none does.
        """
        if not snap:
            return None, "no_link"
        distance_m = snap.get("distance_m")
        if not isinstance(distance_m, (int, float)) or distance_m <= 0:
            return None, "no_link"
        update_id = snap.get("last_update")
        if update_id is not None and update_id == self._last_update_id:
            return None, "duplicate"
        if not snap.get("in_range"):
            return None, "out_of_range"
        if distance_m > _SONAR_MAX_RANGE_M:
            return None, "over_cap"
        quality = snap.get("signal_quality")
        if (not isinstance(quality, (int, float))
                or quality < _SONAR_MIN_QUALITY):
            return None, "low_quality"
        return (float(distance_m), update_id), None

    def last_update_id(self):
        """Server-side stamp of the most recent accepted sounding, or None.

        Used by the surf-track tick to detect a new sounding without
        having to reach back into ``get_ping_sonar_snapshot`` itself --
        the tick already reads through :meth:`latest` and simply asks
        this value whether it has advanced.
        """
        with self._lock:
            return self._last_update_id

    def latest_sample_id(self):
        """``(monotonic_ts, depth_m, update_id)`` of the newest sample,
        or ``None`` if the ring buffer is empty.

        Kept separate from :meth:`latest` because callers of ``latest``
        just want a fresh number; the surf-track tick needs the
        additional freshness stamp for its terrain-tick gate."""
        with self._lock:
            if not self._samples:
                return None
            ts, depth = self._samples[-1][:2]
            return (ts, depth, self._last_update_id)

    def tow_delay_s(self):
        """Seconds between the boat sounding a point and the fish reaching it.

        ``None`` when there is no usable speed: at a standstill the fish
        is not over anything the boat has recently sounded, so refusing
        to guess is better than inventing a delay.
        """
        with self._lock:
            speed = self._speed_ms
        if tow_position_mode == "model":
            along = _towfish_position.along_path_m()
            if along is not None:
                if speed is None or speed < _TOW_DELAY_MIN_SPEED_MS:
                    return None
                return min(_TOW_DELAY_MAX_S, along / speed)
        if tow_offset_m <= 0:
            return 0.0
        if speed is None or speed < _TOW_DELAY_MIN_SPEED_MS:
            return None
        return min(_TOW_DELAY_MAX_S, tow_offset_m / speed)

    def latest(self, max_age_s):
        """Newest in-range sounding, or ``None`` if it is too old.

        Returned as ``(depth_m, age_s)`` where ``age_s`` is monotonic
        seconds since the sample was taken. Used by the surf-track
        controller as a *lookahead* -- the boat leads the fish by the
        layback, so the instantaneous reading describes seabed the
        fish will reach one tow delay from now. That is right for
        control (early warning) and wrong for reporting altitude
        (which stays on ``depth_at_tow_delay``).

        Because :meth:`_run` only appends in-range samples, "too old"
        also covers the bottom-lock loss case: as soon as Ping1D goes
        out of range the buffer stops growing and the age of ``latest``
        walks past ``max_age_s``.
        """
        now = time.monotonic()
        with self._lock:
            if not self._samples:
                return None
            ts, depth = self._samples[-1][:2]
        age = now - ts
        if age > max_age_s:
            return None
        return (depth, age)

    def shallowest_ahead(self, pad_s=0.0):
        """Shallowest sounding over the seabed between the fish and the
        boat: every accepted sample from the last tow delay (+ ``pad_s``),
        i.e. ground the boat has sounded and the fish has not passed yet.
        ``None`` without a tow delay or samples."""
        delay = self.tow_delay_s()
        if delay is None:
            return None
        since = time.monotonic() - delay - pad_s
        with self._lock:
            ahead = [s[1] for s in self._samples if s[0] >= since]
        return min(ahead) if ahead else None

    def latest_speed_ms(self):
        """Last observed boat groundspeed, or ``None`` before the first
        sample. Read atomically so a running sampler cannot tear a float.
        """
        with self._lock:
            return self._speed_ms

    def depth_at_tow_delay(self):
        """Boat sounding for the patch the towfish is over *now*.

        Returns ``(depth_m, delay_s, age_error_s)`` or ``None`` when no
        sounding lands close enough to the target instant -- a gap in the
        buffer must produce no altitude rather than a stale one.
        """
        delay = self.tow_delay_s()
        if delay is None:
            return None
        target = time.monotonic() - delay
        with self._lock:
            if not self._samples:
                return None
            best = min(self._samples, key=lambda s: abs(s[0] - target))
        err = abs(best[0] - target)
        if err > _SONAR_MATCH_TOLERANCE_S:
            return None
        return (best[1], delay, err)

    def depth_at_position(self, lat, lon, max_dist_m):
        """Seabed depth at (lat, lon) from the soundings the boat took
        within ``max_dist_m`` of it, weighted by inverse distance -- so a
        fish cutting inside a turn gets the depth between the legs the
        boat drove rather than the one sounding nearest it.

        ``(depth_m, nearest_m, age_s)`` (age of the nearest sounding), or
        None when no positioned sounding lies that close: ground the boat
        never sounded.
        """
        now = time.monotonic()
        k_lat = math.pi / 180.0 * towed_position.EARTH_R
        k_lon = k_lat * math.cos(math.radians(lat))
        num = den = 0.0
        nearest = None
        with self._lock:
            for ts, depth, slat, slon in self._samples:
                if slat is None or slon is None:
                    continue
                d = math.hypot((slat - lat) * k_lat, (slon - lon) * k_lon)
                if d > max_dist_m:
                    continue
                w = 1.0 / (d + 0.5) ** 2
                num += w * depth
                den += w
                if nearest is None or d < nearest[0]:
                    nearest = (d, now - ts)
        if nearest is None:
            return None
        return (num / den, nearest[0], nearest[1])

    def snapshot(self):
        with self._lock:
            n = len(self._samples)
            newest = self._samples[-1][1] if n else None
            speed = self._speed_ms
        return {"samples": n, "latest_depth_m": newest,
                "tow_speed_ms": (round(speed, 2) if speed is not None else None),
                "tow_delay_s": self.tow_delay_s(),
                "last_error": self._last_error}


_sonar_history = SonarHistory()


# Which sounding describes the seabed under the fish. "position" (default)
# takes the sounding the boat took nearest the towfish position model's
# estimate, which follows the fish inside a turn; "delay" replays the
# sounding from one tow delay ago, which is only the right patch of
# ground while the fish follows the boat's own track. Position falls back
# to the delay whenever the model has no fresh estimate.
altitude_lookup = "position"
# How far from the fish's estimated position soundings still count as the
# seabed under it: twice the model's own uncertainty (~1.7 m p95 in a
# turn), never tighter than this. A fish cutting inside a hairpin sits
# ~2 m inside the boat's turning circle, over ground no sounding hit.
ALTITUDE_MATCH_MIN_M = 2.0
ALTITUDE_MATCH_UNCERTAINTY_K = 2.0


def compute_towfish_altitude(depth_m):
    """Height of the towfish above the seabed, in metres.

    ``altitude = boat_sonar_depth - towfish_depth - altitude_offset_m``,
    where the sonar reading is the one the boat took where the fish is
    now: nearest the position model's estimate of the fish (straight
    line or turn), else replayed at the tow delay.

    Returns ``(altitude_m, detail)``. ``altitude_m`` is ``None`` whenever
    any input is missing or the result is non-physical (the fish cannot
    be below the bottom); ``detail`` always reports what was used --
    ``source`` "position" or "delay", ``match_m`` (distance from the fish
    to the sounding) -- and ``reason`` when there is no altitude.
    """
    detail = {"sonar_depth_m": None, "tow_delay_s": None,
              "sonar_age_err_s": None, "altitude_m": None,
              "source": None, "match_m": None, "reason": None}
    if depth_m is None:
        detail["reason"] = "no towfish depth"
        return (None, detail)
    est = (_towfish_position.estimate()
           if altitude_lookup == "position" and tow_position_mode == "model"
           else None)
    hit = None
    if est is not None:
        fish = est[3]
        radius = max(ALTITUDE_MATCH_MIN_M,
                     ALTITUDE_MATCH_UNCERTAINTY_K * (fish.get("uncertainty_m") or 0.0))
        hit = _sonar_history.depth_at_position(fish["lat"], fish["lon"], radius)
    if hit is not None:
        sonar_depth, dist, age = hit
        detail.update(source="position", match_m=round(dist, 2),
                      sonar_age_err_s=None)
        delay = _sonar_history.tow_delay_s()
        detail["tow_delay_s"] = round(delay, 1) if delay is not None else None
    else:
        # No model estimate, or the fish is over ground the boat never
        # sounded (inside a wide hairpin, or in the first layback after a
        # start): the sounding one tow delay ago, flagged as such.
        hit = _sonar_history.depth_at_tow_delay()
        if hit is None:
            detail["reason"] = ("no sounding near the towfish or at the tow delay"
                                if est is not None else "no sounding at the tow delay")
            return (None, detail)
        sonar_depth, delay, err = hit
        detail.update(source="delay", tow_delay_s=round(delay, 1),
                      sonar_age_err_s=round(err, 2))
    detail["sonar_depth_m"] = round(sonar_depth, 2)
    alt = sonar_depth - depth_m - altitude_offset_m
    # A negative altitude means the geometry disagrees with itself
    # (bad lock, wrong offset, fish deeper than the sounding). Publishing
    # it would put a physically impossible camera Z into the EXIF.
    if alt < 0:
        detail["reason"] = "sounding shallower than the towfish"
        return (None, detail)
    detail["altitude_m"] = round(alt, 2)
    return (alt, detail)


def towfish_altitude_snapshot():
    """``/status`` block: the towfish's altitude and how it was found."""
    try:
        depth = _get_towfish_depth_m()
        alt, detail = compute_towfish_altitude(depth)
    except Exception as e:
        return {"altitude_m": None, "reason": f"error: {e}"}
    return {"altitude_m": round(alt, 2) if alt is not None else None,
            "fish_depth_m": round(depth, 2) if depth is not None else None,
            "sonar_depth_m": detail["sonar_depth_m"], "source": detail["source"],
            "match_m": detail["match_m"], "tow_delay_s": detail["tow_delay_s"],
            "reason": detail["reason"]}


def _decode_statustext(msg):
    """Assemble the array-of-chars STATUSTEXT payload into a Python string.

    mavlink2rest serialises STATUSTEXT.text as a 50-element char array
    (one JSON string per byte) and pads with NULs. Returns the trimmed
    string or '' if the message is missing/empty.
    """
    if not msg:
        return ''
    chars = msg.get('text') or []
    if not isinstance(chars, list):
        return ''
    return ''.join(c for c in chars if isinstance(c, str)).rstrip('\x00').rstrip()

def get_mission_state():
    """Snapshot the tow vehicle's mission/navigation state.

    Returns a dict with every key always present (Nones where unavailable)
    so the TransectMonitor state machine can read it without defensive
    .get() chains. Designed to be safe to call ~3 Hz from a background
    thread; each underlying GET is bounded by ``_MISSION_HTTP_TIMEOUT_S``
    and a failure on any one message degrades that field to None rather
    than raising.

    NAV_CONTROLLER_OUTPUT is only published while the vehicle is actively
    navigating (AUTO/GUIDED with a target), so ``wp_dist``/``target_bearing``
    will be None during idle/HOLD even when the rest of the snapshot is
    populated -- this is normal and the monitor's "navigating" predicate
    uses ``wp_dist`` *or* ``groundspeed`` to handle both cases.
    """
    hb = _mav_get_message(_tow_mavlink_url('HEARTBEAT'))
    mc = _mav_get_message(_tow_mavlink_url('MISSION_CURRENT'))
    nav = _mav_get_message(_tow_mavlink_url('NAV_CONTROLLER_OUTPUT'))
    vfr = _mav_get_message(_tow_mavlink_url('VFR_HUD'))
    st = _mav_get_message(_tow_mavlink_url('STATUSTEXT'))

    mode_num = hb.get('custom_mode') if hb else None
    base_mode = ((hb or {}).get('base_mode') or {}).get('bits', 0) or 0
    armed = bool(base_mode & MAV_MODE_FLAG_SAFETY_ARMED)

    return {
        'mode_num': mode_num,
        'armed': armed,
        'mission_seq': mc.get('seq') if mc else None,
        'wp_dist': nav.get('wp_dist') if nav else None,
        'target_bearing': nav.get('target_bearing') if nav else None,
        'xtrack_error': nav.get('xtrack_error') if nav else None,
        'groundspeed': vfr.get('groundspeed') if vfr else None,
        'heading': vfr.get('heading') if vfr else None,
        'statustext': _decode_statustext(st),
        # Used by the monitor to dedup STATUSTEXT (mavlink2rest holds
        # only the *latest* string, so the same "Reached waypoint #N"
        # payload can be served for many seconds; the timestamp lets us
        # tell whether it's actually new).
        'statustext_time': (st or {}).get('__last_update'),
        'statustext_severity': (((st or {}).get('severity') or {})
                                 .get('type')),
    }

_cfg = load_config()
tow_vehicle_ip = _cfg["tow_vehicle_ip"]
container_format = _cfg["container_format"]
stream_protocol = _cfg["stream_protocol"]
snapshot_url = _cfg["snapshot_url"]
transect_capture_type = _cfg["transect_capture_type"]
storage_preference = _cfg["storage_preference"]
awb_loop_enabled = _cfg["awb_loop_enabled"]
param_targets = _cfg["param_targets"]
tow_offset_m = _cfg["tow_offset_m"]
tow_heading_source = _cfg["tow_heading_source"]
tow_position_mode = _cfg["tow_position_mode"]
transect_spacing_m = _cfg["transect_spacing_m"]
altitude_offset_m = _cfg["altitude_offset_m"]
jog_up_pwm = _cfg["jog_up_pwm"]
jog_down_pwm = _cfg["jog_down_pwm"]
surf_target_altitude_m = _cfg["surf_target_altitude_m"]
surf_deadband_m = _cfg["surf_deadband_m"]
surf_full_scale_error_m = _cfg["surf_full_scale_error_m"]
surf_max_depth_m = _cfg["surf_max_depth_m"]
tether_length_m = _cfg["tether_length_m"]
autoright_enabled = _cfg["autoright_enabled"]
autoright_vertical_pwm = _cfg["autoright_vertical_pwm"]
autoright_roll_frac = _cfg["autoright_roll_frac"]
tether_twist_turns = _cfg["tether_twist_turns"]
autopilot_position_feed = _cfg["autopilot_position_feed"]
autopilot_restart_flagged_at = _cfg["autopilot_restart_flagged_at"]
autopilot_restart_param = _cfg["autopilot_restart_param"]
delphis_port = _cfg["delphis_port"]
delphis_peer = _cfg["delphis_peer"]
delphis_rate_hz = _cfg["delphis_rate_hz"]
water_salinity_psu = _cfg["water_salinity_psu"]
boat_modem_depth_m = _cfg["boat_modem_depth_m"]
autoright_roll_min_depth_m = DEFAULT_AUTORIGHT_ROLL_MIN_DEPTH_M
autoright_descent_start_frac = DEFAULT_AUTORIGHT_DESCENT_START_FRAC
optics_default = _cfg["optics_default"]
optics_presets = _cfg["optics_presets"]
camera_tilt_deg = _cfg["camera_tilt_deg"]
# Whether the operator left the transect monitor enabled, and with which
# capture type. Survives a restart so a Pi brownout mid-survey resumes
# capture instead of silently dropping it; only an operator DISABLE
# clears it.
transect_armed = _cfg["transect_armed"]
transect_armed_capture_type = _cfg["transect_armed_capture_type"]

def _persist_config():
    """Snapshot the currently-live config globals to disk."""
    save_config({
        "tow_vehicle_ip": tow_vehicle_ip,
        "container_format": container_format,
        "stream_protocol": stream_protocol,
        "snapshot_url": snapshot_url,
        "transect_capture_type": transect_capture_type,
        "storage_preference": storage_preference,
        "awb_loop_enabled": awb_loop_enabled,
        "param_targets": param_targets,
        "param_target_defaults": dict(DEFAULT_PARAM_TARGETS),
        "tow_offset_m": tow_offset_m,
        "tow_heading_source": tow_heading_source,
        "tow_position_mode": tow_position_mode,
        "transect_spacing_m": transect_spacing_m,
        "altitude_offset_m": altitude_offset_m,
        "jog_up_pwm": jog_up_pwm,
        "jog_down_pwm": jog_down_pwm,
        "surf_target_altitude_m": surf_target_altitude_m,
        "surf_deadband_m": surf_deadband_m,
        "surf_full_scale_error_m": surf_full_scale_error_m,
        "surf_max_depth_m": surf_max_depth_m,
        "tether_length_m": tether_length_m,
        "autoright_enabled": autoright_enabled,
        "autoright_vertical_pwm": autoright_vertical_pwm,
        "autoright_roll_frac": autoright_roll_frac,
        "tether_twist_turns": tether_twist_turns,
        "autopilot_position_feed": autopilot_position_feed,
        "autopilot_restart_flagged_at": autopilot_restart_flagged_at,
        "autopilot_restart_param": autopilot_restart_param,
        "delphis_port": delphis_port,
        "delphis_peer": delphis_peer,
        "delphis_rate_hz": delphis_rate_hz,
        "water_salinity_psu": water_salinity_psu,
        "boat_modem_depth_m": boat_modem_depth_m,
        "optics_default": optics_default,
        "optics_presets": optics_presets,
        "camera_tilt_deg": camera_tilt_deg,
        "transect_armed": transect_armed,
        "transect_armed_capture_type": transect_armed_capture_type,
    })

# Recording-storage state
#
# ``usb_recording`` is True when the *currently active* video or
# timelapse session is writing to the USB mount. A background watcher
# triggers a one-shot failover to local storage if the drive either
# disappears or fills up mid-recording. ``usb_failover_count`` is reset
# only at startup;
# it surfaces in /status so the UI can warn the operator that a
# session was forced onto the SD card.
usb_recording = False
usb_failover_count = 0
#: Why the last failover fired -- "lost" (drive gone) or "full" (out of
#: space). Distinct causes with the same symptom, and the operator's fix
#: differs, so /status reports which one it was.
usb_failover_reason = None

# Local fallback root for recordings that don't (or no longer) live
# on USB. Using a named constant lets every capture path call the
# same resolver instead of hardcoding "/app/videorecordings".
LOCAL_RECORDING_DIR = "/app/videorecordings"

#: Free space on the local fallback below which we warn loudly. Failing
#: over onto an SD card that is itself nearly full only buys a few minutes,
#: and that is worth saying out loud rather than discovering in the logs.
_LOCAL_LOW_FREE_MB = 2048

# Towfish (ArduSub) telemetry is read through the local BlueOS host the
# extension runs on (host.docker.internal), same as depth/altitude/temp,
# rather than a hardcoded 192.168.2.2.
towfish_attitude_url = 'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/ATTITUDE'
servo_output_url = 'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/SERVO_OUTPUT_RAW'

# Camera tilt is driven by SERVO16 (SERVO16_FUNCTION = 7, mount pitch)
# with the mount running earth-frame stabilised (MNT1_TYPE = 1). We read
# the servo PWM from SERVO_OUTPUT_RAW and map it to the *body-frame* mount
# angle (camera pitch relative to the towfish), then add the vehicle pitch
# to publish the *world-relative* (earth-frame) angle the mount is holding.
#
# Calibration is the vehicle's own SERVO16/MNT1 configuration, confirmed
# against the towfish 00000061 dataflash log (angle = -0.10723*pwm +
# 162.575, 0.45 deg rms over 28,640 samples). Because SERVO16_REVERSED = 1
# the travel is inverted: SERVO16_MIN maps to MNT1_PITCH_MAX and
# SERVO16_MAX maps to MNT1_PITCH_MIN. The old hardcoded 1100/1900 -> +/-90
# mapping was wrong for this frame (recorded +144 deg where the mount was
# actually at -66.9 deg). Adjust these if the vehicle params change.
TILT_SERVO_CHANNEL = 16
TILT_PWM_MIN = 865            # SERVO16_MIN
TILT_PWM_MAX = 2170           # SERVO16_MAX
TILT_SERVO_REVERSED = True    # SERVO16_REVERSED
TILT_MOUNT_PITCH_MIN_DEG = -70.0  # MNT1_PITCH_MIN (camera fully down)
TILT_MOUNT_PITCH_MAX_DEG = 70.0   # MNT1_PITCH_MAX (camera fully up)

# Zoom is SERVO11. RANGE 0 (fully out, 3.6 mm, 94x62 deg) is the survey
# preset; RANGE 100 is fully in (11 mm). PWM endpoints verified against
# this vehicle. Used to write EXIF FocalLength so Metashape does not
# assume a 50 mm 35 mm-equivalent lens.
ZOOM_SERVO_CHANNEL = 11
ZOOM_PWM_MIN = 935            # RANGE 0, fully out
ZOOM_PWM_MAX = 1850           # RANGE 100, fully in

# Camera ISP info endpoint
camera_isp_url = 'http://192.168.2.10/action/getISPInfo'

def get_depth_data():
    """Towfish depth in metres, positive-down. Returns 0.0 on failure.

    Delegates to :func:`_get_towfish_depth_m` (VFR_HUD). This used to read
    ``AHRS2.altitude``, which this towfish never populates -- it logs as
    NaN -- so every depth reported to the overlay and the telemetry
    endpoint was silently zero. Callers that need to distinguish "at the
    surface" from "no data" should use ``_get_towfish_depth_m`` directly,
    which returns ``None``.
    """
    depth = _get_towfish_depth_m()
    return depth if depth is not None else 0.0

def get_vfr_hud_data():
    """Get climb rate from VFR_HUD message. Returns 0.0 on failure."""
    try:
        response = _HTTP.get(vfr_hud_url, timeout=1)
        if response.status_code == 200:
            climb = response.json()['message'].get('climb', 0.0)
            return climb
    except Exception as e:
        logger.debug(f"Error fetching VFR_HUD data: {str(e)}")
    return 0.0

def get_baro_data():
    """Get temperature from SCALED_PRESSURE2 message. Returns 0.0 on failure."""
    try:
        response = _HTTP.get(baro_url, timeout=1)
        if response.status_code == 200:
            temperature = response.json()['message'].get('temperature', 0.0) / 100.0  # Convert to degrees C
            return temperature
    except Exception as e:
        logger.debug(f"Error fetching baro data: {str(e)}")
    return 0.0

def get_light_output():
    """Get light output percentage from RC channels. Returns 0 on failure."""
    try:
        response = _HTTP.get(rc_channels_url, timeout=1)
        data = response.json()
        
        if 'message' in data and 'chan9_raw' in data['message']:
            raw_value = data['message']['chan9_raw']
            
            # Convert from 1100-1900 range to 0-100%
            if raw_value <= 1100:
                percentage = 0
            elif raw_value >= 1900:
                percentage = 100
            else:
                percentage = round((raw_value - 1100) / 8.0)  # 800 range / 8 = percentage
                
            return percentage
        return 0  # Default to 0% if not available
    except Exception as e:
        logger.debug(f"Error getting light output: {str(e)}")
        return 0

def get_blueboat_gps_position():
    """Get GPS position from tow vehicle. Returns (lat, lon, alt) or (None, None, None) on failure."""
    try:
        response = _HTTP.get(_blueboat_gps_url(), timeout=1)
        if response.status_code == 200:
            message = response.json().get('message', {})
            lat = message.get('lat', None)
            lon = message.get('lon', None)
            alt = message.get('alt', None)  # Altitude in mm
            
            # GLOBAL_POSITION_INT uses degrees * 1e7, convert to decimal degrees
            # Altitude is in mm, convert to meters
            if lat is not None and lon is not None:
                lat_decimal = lat / 1e7
                lon_decimal = lon / 1e7
                alt_meters = alt / 1000.0 if alt is not None else 0.0
                return (lat_decimal, lon_decimal, alt_meters)
        return (None, None, None)
    except Exception as e:
        logger.debug(f"Error fetching BlueBoat GPS position: {str(e)}")
        return (None, None, None)

def get_towfish_heading():
    """Get heading from towfish ATTITUDE message. Returns heading in degrees or None on failure."""
    try:
        response = _HTTP.get(towfish_attitude_url, timeout=1)
        if response.status_code == 200:
            message = response.json().get('message', {})
            yaw = message.get('yaw', None)  # Yaw in radians
            
            if yaw is not None:
                # Convert radians to degrees
                heading_deg = math.degrees(yaw)
                # Normalize to 0-360
                heading_deg = heading_deg % 360
                if heading_deg < 0:
                    heading_deg += 360
                return heading_deg
        return None
    except Exception as e:
        logger.debug(f"Error fetching towfish heading: {str(e)}")
        return None

def get_towfish_attitude():
    """Get yaw, roll and pitch from towfish ATTITUDE message.

    Returns a dict with degrees. ``yaw`` is normalised to a 0..360 true
    heading; ``roll``/``pitch`` are signed (+roll = right-down, +pitch =
    nose-up per the ArduPilot/MAVLink body frame).
    """
    try:
        response = _HTTP.get(towfish_attitude_url, timeout=1)
        if response.status_code == 200:
            message = response.json().get('message', {})
            result = {}
            yaw = message.get('yaw')
            if yaw is not None:
                yaw_deg = math.degrees(yaw) % 360
                if yaw_deg < 0:
                    yaw_deg += 360
                result['yaw'] = yaw_deg
            roll = message.get('roll')
            if roll is not None:
                result['roll'] = math.degrees(roll)
            pitch = message.get('pitch')
            if pitch is not None:
                result['pitch'] = math.degrees(pitch)
            return result
    except Exception as e:
        logger.debug(f"Error fetching towfish attitude: {str(e)}")
    return {}

def get_blueboat_attitude():
    """Get yaw and pitch from tow vehicle ATTITUDE message. Returns dict with degrees."""
    try:
        response = _HTTP.get(_blueboat_attitude_url(), timeout=1)
        if response.status_code == 200:
            message = response.json().get('message', {})
            result = {}
            yaw = message.get('yaw')
            if yaw is not None:
                yaw_deg = math.degrees(yaw) % 360
                if yaw_deg < 0:
                    yaw_deg += 360
                result['yaw'] = yaw_deg
            pitch = message.get('pitch')
            if pitch is not None:
                result['pitch'] = math.degrees(pitch)
            return result
    except Exception as e:
        logger.debug(f"Error fetching BlueBoat attitude: {str(e)}")
    return {}

def get_blueboat_speed():
    """Get groundspeed from tow vehicle VFR_HUD message. Returns speed in m/s or None."""
    try:
        response = _HTTP.get(_blueboat_vfr_hud_url(), timeout=1)
        if response.status_code == 200:
            return response.json()['message'].get('groundspeed')
    except Exception as e:
        logger.debug(f"Error fetching BlueBoat speed: {str(e)}")
    return None

def calculate_offset_position(lat, lon, heading_deg, offset_meters):
    """
    Calculate a new position offset behind the given heading.
    
    Args:
        lat: Latitude in decimal degrees
        lon: Longitude in decimal degrees
        heading_deg: Heading in degrees (0=North, 90=East)
        offset_meters: Distance to offset (positive = behind)
    
    Returns:
        (new_lat, new_lon) tuple
    """
    # Earth's radius in meters
    R = 6378137.0
    
    # Calculate the bearing opposite to heading (180 degrees behind)
    opposite_bearing_rad = math.radians((heading_deg + 180) % 360)
    
    # Convert lat/lon to radians
    lat_rad = math.radians(lat)
    lon_rad = math.radians(lon)
    
    # Angular distance
    d = offset_meters / R
    
    # Calculate new position
    new_lat_rad = math.asin(
        math.sin(lat_rad) * math.cos(d) +
        math.cos(lat_rad) * math.sin(d) * math.cos(opposite_bearing_rad)
    )
    
    new_lon_rad = lon_rad + math.atan2(
        math.sin(opposite_bearing_rad) * math.sin(d) * math.cos(lat_rad),
        math.cos(d) - math.sin(lat_rad) * math.sin(new_lat_rad)
    )
    
    # Convert back to degrees
    new_lat = math.degrees(new_lat_rad)
    new_lon = math.degrees(new_lon_rad)
    
    return (new_lat, new_lon)

def circular_mean_deg(a_deg, b_deg):
    """Mean of two compass headings, taken the short way around.

    Plain arithmetic averaging breaks across north: (350 + 10) / 2 gives
    180, pointing the layback exactly backwards. Averaging the unit
    vectors instead gives 0.
    """
    a_rad = math.radians(a_deg)
    b_rad = math.radians(b_deg)
    mean = math.atan2(math.sin(a_rad) + math.sin(b_rad),
                      math.cos(a_rad) + math.cos(b_rad))
    return math.degrees(mean) % 360


def resolve_tow_heading(towfish_heading=None):
    """Heading to lay the towfish back along, per ``tow_heading_source``.

    ``towfish_heading`` lets a caller that already read ATTITUDE this
    cycle pass it in rather than paying for a second mavlink2rest
    round-trip. Whichever source is configured, an unavailable reading
    falls back to the other vehicle before giving up, so a dropout on
    one link degrades the estimate instead of dropping the offset.
    """
    def fish():
        return (towfish_heading if towfish_heading is not None
                else get_towfish_heading())

    def boat():
        return get_blueboat_attitude().get('yaw')

    if tow_heading_source == "average":
        f, b = fish(), boat()
        if f is not None and b is not None:
            return circular_mean_deg(f, b)
        return f if f is not None else b

    if tow_heading_source == "boat":
        b = boat()
        return b if b is not None else fish()

    f = fish()
    return f if f is not None else boat()


def offset_towed_position(lat, lon, towfish_heading=None):
    """Push a tow-point fix back to where the towfish is estimated to be.

    In ``model`` mode the towfish position tracker's latest estimate is
    used (its boat-to-fish displacement applied to this fix); it falls back
    to the fixed offset when the tracker has nothing fresh -- no tether
    length set, or no recent boat fix. Returns the input position unchanged
    when the offset is disabled or no heading is available from either
    vehicle.
    """
    if lat is None or lon is None:
        return (None, None)
    if tow_position_mode == "model":
        modelled = _towfish_position.apply(lat, lon)
        if modelled is not None:
            return modelled
    if tow_offset_m <= 0:
        return (lat, lon)
    heading = resolve_tow_heading(towfish_heading)
    if heading is None:
        return (lat, lon)
    return calculate_offset_position(lat, lon, heading, tow_offset_m)


def get_towing_gps_position():
    """Estimated towfish position: the tow vehicle's fix, laid back.

    Returns (lat, lon) or (None, None) if the tow vehicle has no fix.
    """
    lat, lon, _alt = get_blueboat_gps_position()
    return offset_towed_position(lat, lon)


def get_blueboat_fix():
    """Boat fix with course and speed over ground (GLOBAL_POSITION_INT).

    Returns ``{"lat", "lon", "course", "speed"}`` or None. Course is None
    below 0.1 m/s, where the velocity vector says nothing about direction.
    """
    try:
        response = _HTTP.get(_blueboat_gps_url(), timeout=1)
        if response.status_code != 200:
            return None
        m = response.json().get('message', {})
        lat, lon = m.get('lat'), m.get('lon')
        if lat is None or lon is None:
            return None
        vx = (m.get('vx') or 0) / 100.0        # north, cm/s -> m/s
        vy = (m.get('vy') or 0) / 100.0        # east
        speed = math.hypot(vx, vy)
        course = (math.degrees(math.atan2(vy, vx)) % 360) if speed > 0.1 else None
        return {"lat": lat / 1e7, "lon": lon / 1e7, "course": course, "speed": speed}
    except Exception as e:
        logger.debug(f"Error fetching BlueBoat fix: {e}")
        return None


# ── Towfish position tracker ─────────────────────────────────────────────
# Runs app/towed_position.py's drag model at 5 Hz from the boat fix, the
# fish's depth and compass heading, and the operator's tether length. The
# geotag paths read its latest estimate through offset_towed_position();
# SURF TRACK's look-ahead reads the along-path distance. Scored against
# the simulator in Simulator/analysis/position_eval.py.
_TOWFISH_POSITION_PERIOD_S = 0.2
_TOWFISH_POSITION_STALE_S = 2.0
# Which towed_position model the tracker runs. "drag" (inextensible 1 m
# links with water drag, fish held at its measured depth, clamped to the
# tether's reach) on the inextensible-tether simulator runs, RTK boat GPS
# and a noisy, biased compass: turn p95 1.7 m on 8 m of tether (chain 1.55)
# and 1.6 m on 25 m (chain 6.3).
TOW_POSITION_METHOD = "drag"


class TowfishPositionSampler:
    def __init__(self):
        self.tracker = towed_position.TowedPositionTracker(0.0, method=TOW_POSITION_METHOD)
        self._lock = threading.Lock()
        self._thread = None
        self._stop = threading.Event()
        self._last = None          # (monotonic, boat_lat, boat_lon, estimate dict)
        self._last_error = None

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name="towfish-position")
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            t0 = time.monotonic()
            try:
                self.tick(t0)
                self._last_error = None
            except Exception as e:  # never let the sampler die
                self._last_error = str(e)
                logger.debug("Towfish position tick failed: %s", e)
            self._stop.wait(max(0.0, _TOWFISH_POSITION_PERIOD_S - (time.monotonic() - t0)))

    def tick(self, now):
        fix = get_blueboat_fix()
        if fix is None:
            return
        att = get_towfish_attitude()
        depth = _get_towfish_depth_m()
        L = float(tether_length_m or 0.0)
        self.tracker.set_tether_length(L)
        est = self.tracker.update(now, fix["lat"], fix["lon"], fix["course"],
                                  fix["speed"], depth, att.get("yaw"))
        est["speed"] = fix["speed"]
        # Fish heading minus boat course: a steady offset hints at a cross-
        # current (or cross-wind on the boat). Diagnostic only -- the model
        # assumes still water.
        yaw, course = att.get("yaw"), fix["course"]
        est["crab_deg"] = (None if yaw is None or course is None
                           else round((yaw - course + 180.0) % 360.0 - 180.0, 1))
        with self._lock:
            self._last = (now, fix["lat"], fix["lon"], est)
        _transect_spacing.observe_fix(fix["lat"], fix["lon"])

    def estimate(self):
        """Latest estimate if fresh and the tether length is set, else None."""
        if not tether_length_m or tether_length_m <= 0:
            return None
        with self._lock:
            last = self._last
        if last is None or time.monotonic() - last[0] > _TOWFISH_POSITION_STALE_S:
            return None
        return last

    def apply(self, lat, lon):
        """The tracker's boat-to-fish displacement applied to this fix."""
        last = self.estimate()
        if last is None:
            return None
        _, blat, blon, est = last
        dlat, dlon = est["lat"] - blat, est["lon"] - blon
        return (lat + dlat, lon + dlon)

    def uncertainty_m(self):
        last = self.estimate()
        return None if last is None else last[3].get("uncertainty_m")

    def along_path_m(self):
        last = self.estimate()
        if last is None:
            return None
        est = last[3]
        return est.get("along_path_m") or est.get("layback_m")

    def snapshot(self):
        last = self.estimate()
        base = {"mode": tow_position_mode, "tether_length_m": tether_length_m,
                "active": last is not None and tow_position_mode == "model",
                "error": self._last_error}
        if last is None:
            base["reason"] = ("tether length not set" if not tether_length_m
                              else "no recent boat fix")
            return base
        est = last[3]
        base.update({
            "layback_m": round(est["layback_m"], 2),
            "along_path_m": (round(est["along_path_m"], 2)
                             if est.get("along_path_m") is not None else None),
            "slack": est["slack"], "turning": est["turning"],
            "method": TOW_POSITION_METHOD, "crab_deg": est.get("crab_deg"),
            "uncertainty_m": est["uncertainty_m"],
            "lat": round(est["lat"], 7), "lon": round(est["lon"], 7),
            "age_s": round(time.monotonic() - last[0], 2),
        })
        return base


# ── Transect line spacing ────────────────────────────────────────────────
# Resolution order: the operator's transect_spacing_m when set; the tow
# boat's loaded mission (downloaded over its mavlink2rest); the waypoints
# the boat has actually flown (each target taken from NAV_CONTROLLER_OUTPUT
# as wp_dist along target_bearing from the boat fix). Used for the turn
# warning against the simulated minimum for the tether.
_MISSION_READ_PERIOD_S = 120.0
_MISSION_ITEM_TIMEOUT_S = 1.5
MAV_CMD_NAV_WAYPOINT = 16


class TransectSpacing:
    def __init__(self):
        self._lock = threading.Lock()
        self._mission = None          # spacing from the downloaded mission
        self._mission_at = None
        self._mission_total = None
        self._flown = {}              # mission seq -> (lat, lon) of the target waypoint
        self._last_seq = None
        self._read_at = None
        self._last_error = None

    # -- live derivation from the waypoints flown --------------------------
    def observe_fix(self, lat, lon):
        try:
            mc = _mav_get_message(_tow_mavlink_url('MISSION_CURRENT')) or {}
            nav = _mav_get_message(_tow_mavlink_url('NAV_CONTROLLER_OUTPUT')) or {}
        except Exception:
            return
        seq = mc.get('seq')
        dist, bearing = nav.get('wp_dist'), nav.get('target_bearing')
        if isinstance(seq, int) and isinstance(dist, (int, float)) and isinstance(bearing, (int, float)):
            lat2, lon2 = calculate_offset_position(lat, lon, (bearing + 180.0) % 360, float(dist))
            with self._lock:
                self._flown[seq] = (lat2, lon2)
                if len(self._flown) > 200:
                    self._flown.pop(min(self._flown))
        total = mc.get('total')
        if isinstance(total, int) and total != self._mission_total:
            self._mission_total = total
            self._read_at = None           # mission changed: read it again
        now = time.monotonic()
        if self._read_at is None or now - self._read_at > _MISSION_READ_PERIOD_S:
            self._read_at = now
            threading.Thread(target=self.read_mission, daemon=True,
                             name="mission-spacing").start()

    def flown_spacing_m(self):
        with self._lock:
            pts = [self._flown[k] for k in sorted(self._flown)]
        return towed_position.spacing_from_waypoints(pts)

    # -- mission download --------------------------------------------------
    def _writer(self):
        sysid, comp = _boat_vehicle_ids()
        # Its own GCS id so the transfer never interleaves with Cockpit's.
        return MavlinkWriter(base_url=f"http://{tow_vehicle_ip}/mavlink2rest",
                             target_system=sysid, target_component=comp,
                             gcs_system_id=250, gcs_component_id=191, timeout_s=1.0)

    def _wait_for(self, name, pred, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = _mav_get_message(_tow_mavlink_url(name)) or {}
            if msg and pred(msg):
                return msg
            time.sleep(0.05)
        return None

    def read_mission(self):
        """Download the boat's mission and compute the line spacing."""
        try:
            w = self._writer()
            mt = {"type": "MAV_MISSION_TYPE_MISSION"}
            if not w.send_message({"type": "MISSION_REQUEST_LIST",
                                   "target_system": w.target_system,
                                   "target_component": w.target_component,
                                   "mission_type": mt}):
                raise RuntimeError("MISSION_REQUEST_LIST not accepted")
            cnt = self._wait_for('MISSION_COUNT', lambda m: isinstance(m.get('count'), int),
                                 _MISSION_ITEM_TIMEOUT_S)
            if cnt is None:
                raise RuntimeError("no MISSION_COUNT")
            pts = []
            for seq in range(int(cnt['count'])):
                item = None
                for _ in range(3):
                    w.send_message({"type": "MISSION_REQUEST_INT",
                                    "target_system": w.target_system,
                                    "target_component": w.target_component,
                                    "seq": seq, "mission_type": mt})
                    item = self._wait_for('MISSION_ITEM_INT', lambda m, s=seq: m.get('seq') == s,
                                          _MISSION_ITEM_TIMEOUT_S)
                    if item is not None:
                        break
                if item is None:
                    raise RuntimeError(f"no MISSION_ITEM_INT {seq}")
                cmd = item.get('command')
                cmd = cmd.get('type') if isinstance(cmd, dict) else cmd
                if cmd in (MAV_CMD_NAV_WAYPOINT, "MAV_CMD_NAV_WAYPOINT") and item.get('x'):
                    pts.append((item['x'] / 1e7, item['y'] / 1e7))
            w.send_message({"type": "MISSION_ACK", "target_system": w.target_system,
                            "target_component": w.target_component,
                            "mavtype": {"type": "MAV_MISSION_ACCEPTED"}, "mission_type": mt})
            spacing = towed_position.spacing_from_waypoints(pts)
            with self._lock:
                self._mission, self._mission_at = spacing, time.monotonic()
            self._last_error = None
        except Exception as e:
            self._last_error = str(e)
            logger.debug("Mission spacing read failed: %s", e)

    # -- resolution --------------------------------------------------------
    def resolve(self):
        """(spacing_m, source) with source operator | mission | flown | None."""
        if transect_spacing_m and transect_spacing_m > 0:
            return float(transect_spacing_m), "operator"
        with self._lock:
            mission = self._mission
        if mission:
            return mission, "mission"
        flown = self.flown_spacing_m()
        if flown:
            return flown, "flown"
        return None, None

    def snapshot(self):
        spacing, source = self.resolve()
        L = float(tether_length_m or 0.0)
        out = {"spacing_m": spacing, "source": source, "error": self._last_error}
        if L > 0:
            rec = towed_position.recommended_min_spacing_m(L)
            out["recommended_min_m"] = rec
            out["below_minimum"] = bool(spacing is not None and spacing < rec)
        return out


_towfish_position = TowfishPositionSampler()
_transect_spacing = TransectSpacing()

def get_isp_info():
    """Get camera ISP info from the camera endpoint.
    Returns dict with ISO, AGain, DGain, ISPDGain, ExpTime, Exposure, device_mac or None on failure."""
    try:
        response = _HTTP.get(camera_isp_url, timeout=2)
        if response.status_code == 200:
            data = response.json()
            device_mac = data.get('device_mac', '')
            isp_info_str = data.get('isp_info', '')
            
            # Parse the isp_info string: "ISP Info: ISO:100 AGain:1024 DGain:1024 ISPDGain:1028 ExpTime:2711 Exposure:2721 HistError:0\t"
            result = {
                'device_mac': device_mac,
                'ISO': None,
                'AGain': None,
                'DGain': None,
                'ISPDGain': None,
                'ExpTime': None,
                'Exposure': None
            }
            
            # Extract values using regex
            patterns = {
                'ISO': r'ISO:(\d+)',
                'AGain': r'AGain:(\d+)',
                'DGain': r'DGain:(\d+)',
                'ISPDGain': r'ISPDGain:(\d+)',
                'ExpTime': r'ExpTime:(\d+)',
                'Exposure': r'Exposure:(\d+)'
            }
            
            for key, pattern in patterns.items():
                match = re.search(pattern, isp_info_str)
                if match:
                    result[key] = int(match.group(1))
            
            return result
    except Exception as e:
        logger.debug(f"Error fetching ISP info: {str(e)}")
    return None

def create_isp_log_file(video_path):
    """Create a new CSV file for ISP logging with headers."""
    base, _ = os.path.splitext(video_path)
    csv_path = base + '_isp.csv'
    with open(csv_path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['timestamp', 'device_mac', 'ISO', 'AGain', 'DGain', 'ISPDGain', 'ExpTime', 'Exposure'])
    return csv_path

def update_isp_log():
    """Update ISP log file with camera exposure data, once per second."""
    global stop_isp_log_thread, current_isp_log_file
    
    while not stop_isp_log_thread and recording and current_isp_log_file:
        try:
            isp_data = get_isp_info()
            if isp_data:
                timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]  # Millisecond precision
                
                with open(current_isp_log_file, 'a', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow([
                        timestamp,
                        isp_data['device_mac'],
                        isp_data['ISO'],
                        isp_data['AGain'],
                        isp_data['DGain'],
                        isp_data['ISPDGain'],
                        isp_data['ExpTime'],
                        isp_data['Exposure']
                    ])
            
            time.sleep(1)  # Log once per second
        except Exception as e:
            logger.error(f"Error updating ISP log: {str(e)}")
            time.sleep(1)

def create_srt_file(video_path):
    """Create a new .srt file for WebODM position data"""
    base, _ = os.path.splitext(video_path)
    srt_path = base + '.srt'
    # Create empty file
    with open(srt_path, 'w') as f:
        pass
    return srt_path

# Per-video telemetry sidecar. Carries the same telemetry columns (same
# names, units and formatting) as the timelapse ``telemetry.csv`` so a
# survey's video legs and its still-image legs are post-processed with
# one schema. The image-specific columns (seq/filename/frame/size_bytes/
# snap timing) are replaced by ``video_time_s``, which is the key
# ``extract_geotagged_frames.py`` interpolates on.
#
# ``altitude_m`` is the tow vehicle's GPS altitude above MSL (matching
# the timelapse column of that name); ``towfish_altitude_m`` is the
# towfish height above the seabed, which is the value that lands in EXIF
# ``GPSAltitude``. Both are recorded because they are not the same
# quantity and photogrammetry needs the latter. The trailing columns
# mirror the timelapse CSV's additions.
_VIDEO_CSV_HEADER = [
    'timestamp', 'video_time_s', 'video_file', 'wp',
    'lat', 'lon', 'altitude_m', 'towfish_altitude_m', 'towfish_heading_deg',
    'towfish_roll_deg', 'towfish_pitch_deg',
    'depth_m', 'temperature_c', 'camera_tilt_deg', 'telem_ms',
    'camera_mount_pitch_body_deg', 'sonar_bottom_depth_m', 'tow_delay_s',
    'camera_zoom_pct',
    # Surf-track loop side of the frame. ``surf_state`` is the current
    # controller mode (disabled/tracking/holding);
    # ``surf_target_altitude_m`` is the operator's setpoint at that
    # instant; ``surf_commanded_depth_m`` is what the loop was asking
    # ALT_HOLD to hold; ``surf_error_m`` is the current miss. Appended
    # (not slotted in beside altitude) so positional readers stay valid.
    'surf_state', 'surf_target_altitude_m',
    'surf_commanded_depth_m', 'surf_error_m',
]

_WP_LABEL_RE = re.compile(r'_(wp\d+)(?:_|$)')


def create_video_telemetry_csv(video_path):
    """Create the per-video telemetry CSV sidecar and write its header.

    Returns ``(csv_path, wp_label)``; ``wp_label`` is parsed out of the
    leg filename (``..._wp03.ts``) so every row can carry it the way the
    timelapse CSV does, and is ``None`` for manual recordings.
    """
    base, _ = os.path.splitext(video_path)
    csv_path = base + '_telemetry.csv'
    with open(csv_path, 'w', newline='') as f:
        csv.writer(f).writerow(_VIDEO_CSV_HEADER)
    m = _WP_LABEL_RE.search(os.path.basename(base))
    return csv_path, (m.group(1) if m else None)


def adjust_video_csv_timing(csv_path, video_duration):
    """Scale the CSV's ``video_time_s`` column to the encoded duration.

    The rows are written on wall-clock timing, so they need the same
    rescale the SRT and ASS get -- otherwise frame extraction would
    sample telemetry at drifting offsets. Mirrors
    :func:`adjust_srt_timing`, including its 1% no-op threshold.
    """
    try:
        with open(csv_path, 'r', newline='') as f:
            rows = list(csv.reader(f))
        if len(rows) < 2:
            logger.warning("Telemetry CSV has no data rows, nothing to adjust")
            return False

        header, data = rows[0], rows[1:]
        try:
            t_idx = header.index('video_time_s')
        except ValueError:
            logger.warning("Telemetry CSV missing video_time_s column")
            return False

        times = []
        for row in data:
            try:
                times.append(float(row[t_idx]))
            except (ValueError, IndexError):
                times.append(None)
        max_t = max((t for t in times if t is not None), default=0.0)
        if max_t <= 0:
            logger.warning("No valid telemetry CSV timestamps found")
            return False

        scale = video_duration / max_t
        if abs(scale - 1.0) < 0.01:
            logger.info("Telemetry CSV timing already within 1%% of video duration")
            return True

        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(header)
            for row, t in zip(data, times):
                if t is not None:
                    row[t_idx] = f"{t * scale:.3f}"
                w.writerow(row)

        logger.info("Telemetry CSV timing adjusted (scaled by %.4f)", scale)
        return True
    except Exception:
        logger.exception("Error adjusting telemetry CSV timing")
        return False

def format_srt_timestamp(seconds):
    """Format seconds into SRT timestamp format (HH:MM:SS,mmm)"""
    hours = int(seconds // 3600)
    minutes = int((seconds % 3600) // 60)
    secs = int(seconds % 60)
    milliseconds = int((seconds - int(seconds)) * 1000)
    return f"{hours:02d}:{minutes:02d}:{secs:02d},{milliseconds:03d}"

# Global counter for SRT subtitle entries
srt_subtitle_counter = 0

#: Set once so a missing ffprobe warns a single time instead of on every part.
_ffprobe_missing_logged = False


def get_video_duration(video_path):
    """Encoded duration of ``video_path`` in seconds via ffprobe, else None.

    Returning None is survivable -- callers leave sidecars on their
    wall-clock timeline instead of rescaling to the encoded duration --
    but it means subtitle/telemetry timing drifts from the video, so a
    missing ffprobe is logged once at WARNING rather than swallowed.
    """
    global _ffprobe_missing_logged
    try:
        cmd = [
            'ffprobe', '-v', 'error',
            '-show_entries', 'format=duration',
            '-of', 'default=noprint_wrappers=1:nokey=1',
            video_path
        ]
        result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
        if result.returncode == 0:
            return float(result.stdout.strip())
        logger.error("ffprobe failed on %s (rc=%s): %s",
                     video_path, result.returncode, result.stderr.strip())
    except FileNotFoundError:
        if not _ffprobe_missing_logged:
            _ffprobe_missing_logged = True
            logger.warning(
                "ffprobe not installed -- SRT/CSV sidecars keep their "
                "wall-clock timing and are not rescaled to the encoded "
                "duration. Install ffmpeg in the extension image.")
    except Exception as e:
        logger.error(f"Error getting video duration: {str(e)}")
    return None

def list_session_parts(first_part_path):
    """Return every on-disk part file produced by the session that started
    with ``first_part_path``.

    With ``splitmuxsink`` the recorder writes one or more sibling files
    named ``<basename>_part<NN>_<NNNNN>.<ext>`` whenever the watchdog
    rebuilds the pipeline (RTSP drop, file stall, etc). This helper
    returns them in on-disk order so callers can sum durations or list
    sidecar artifacts for the whole logical recording.
    """
    if not first_part_path:
        return []
    base, ext = os.path.splitext(first_part_path)
    # Strip the trailing _partNN_NNNNN suffix that splitmuxsink appends.
    m = re.match(r"^(.*)_part\d{2,}_\d+$", base)
    prefix = m.group(1) if m else base
    pattern = f"{prefix}_part*_*{ext}"
    parts = sorted(glob.glob(pattern))
    if parts:
        return parts
    if os.path.exists(first_part_path):
        return [first_part_path]
    return []

def sum_session_video_duration(first_part_path):
    """Sum the ffprobe duration of every part written by this session.

    Used to scale SRT/ASS timestamps when the watchdog rebuilt the
    pipeline mid-recording: the sidecar files are wall-clock timed
    across the whole session, but each .ts part has its own PTS
    timeline (splitmuxsink resets per-segment), so we have to add the
    individual durations.
    """
    total = 0.0
    saw_any = False
    for p in list_session_parts(first_part_path):
        d = get_video_duration(p)
        if d is not None and d > 0:
            total += d
            saw_any = True
    return total if saw_any else None

def parse_srt_timestamp(timestamp_str):
    """Parse SRT timestamp (HH:MM:SS,mmm) to seconds"""
    parts = timestamp_str.replace(',', '.').split(':')
    hours = int(parts[0])
    minutes = int(parts[1])
    seconds = float(parts[2])
    return hours * 3600 + minutes * 60 + seconds

def adjust_srt_timing(srt_path, video_duration):
    """
    Adjust SRT timestamps to match actual video duration.
    Reads the SRT, calculates scaling factor, rewrites with corrected times.
    """
    try:
        # Read existing SRT file
        with open(srt_path, 'r') as f:
            content = f.read()
        
        if not content.strip():
            logger.warning("SRT file is empty, nothing to adjust")
            return False
        
        # Parse SRT entries
        entries = []
        blocks = content.strip().split('\n\n')
        
        max_srt_time = 0
        for block in blocks:
            lines = block.strip().split('\n')
            if len(lines) >= 3:
                entry_num = lines[0]
                time_line = lines[1]
                text = '\n'.join(lines[2:])
                
                # Parse timestamps
                start_str, end_str = time_line.split(' --> ')
                start_sec = parse_srt_timestamp(start_str)
                end_sec = parse_srt_timestamp(end_str)
                
                max_srt_time = max(max_srt_time, end_sec)
                entries.append({
                    'num': entry_num,
                    'start': start_sec,
                    'end': end_sec,
                    'text': text
                })
        
        if not entries or max_srt_time == 0:
            logger.warning("No valid SRT entries found")
            return False
        
        # Calculate scaling factor
        srt_duration = max_srt_time
        scale_factor = video_duration / srt_duration
        
        logger.info(f"SRT duration: {srt_duration:.2f}s, Video duration: {video_duration:.2f}s, Scale factor: {scale_factor:.4f}")
        
        # Only adjust if difference is significant (more than 1%)
        if abs(scale_factor - 1.0) < 0.01:
            logger.info("SRT timing is already within 1% of video duration, no adjustment needed")
            return True
        
        # Rewrite SRT with adjusted timestamps
        with open(srt_path, 'w') as f:
            for entry in entries:
                adjusted_start = entry['start'] * scale_factor
                adjusted_end = entry['end'] * scale_factor
                
                f.write(f"{entry['num']}\n")
                f.write(f"{format_srt_timestamp(adjusted_start)} --> {format_srt_timestamp(adjusted_end)}\n")
                f.write(f"{entry['text']}\n")
                f.write("\n")
        
        logger.info(f"SRT timing adjusted successfully (scaled by {scale_factor:.4f})")
        return True
        
    except Exception as e:
        logger.error(f"Error adjusting SRT timing: {str(e)}")
        return False

def zoom_pwm_to_frac(pwm):
    """Map SERVO11 PWM to zoom fraction: 0 = fully out (3.6 mm), 1 = 11 mm.

    Returns ``None`` when the servo is not driven. Clamped to 0..1 so an
    out-of-range PWM cannot invent a focal length outside the lens spec.
    """
    if not pwm:  # None or 0 -> servo not driven
        return None
    span = ZOOM_PWM_MAX - ZOOM_PWM_MIN
    if span == 0:
        return None
    frac = (float(pwm) - ZOOM_PWM_MIN) / span
    return max(0.0, min(1.0, frac))


def _servo_output_message():
    """One SERVO_OUTPUT_RAW fetch. Empty dict on any failure."""
    try:
        response = _HTTP.get(servo_output_url, timeout=1)
        if response.status_code == 200:
            return response.json().get('message', {}) or {}
    except Exception as e:
        logger.debug("Error fetching SERVO_OUTPUT_RAW: %s", e)
    return {}


def tilt_pwm_to_body_deg(pwm):
    """Map a raw SERVO16 PWM to the body-frame mount pitch (degrees).

    This is the camera pitch *relative to the towfish body* -- the raw
    servo deflection. ``SERVO16_REVERSED`` inverts the travel so the
    minimum PWM points the camera up (MNT1_PITCH_MAX) and the maximum PWM
    points it down (MNT1_PITCH_MIN). Returns ``None`` for a missing/zero
    PWM (servo not driven, e.g. disarmed).
    """
    if not pwm:  # None or 0 -> servo not driven
        return None
    span = TILT_PWM_MAX - TILT_PWM_MIN
    if span == 0:
        return None
    frac = (pwm - TILT_PWM_MIN) / span
    if TILT_SERVO_REVERSED:
        frac = 1.0 - frac
    angle = (TILT_MOUNT_PITCH_MIN_DEG
             + frac * (TILT_MOUNT_PITCH_MAX_DEG - TILT_MOUNT_PITCH_MIN_DEG))
    # Clamp to the configured mount travel so an out-of-range PWM can't
    # yield an absurd angle.
    lo = min(TILT_MOUNT_PITCH_MIN_DEG, TILT_MOUNT_PITCH_MAX_DEG)
    hi = max(TILT_MOUNT_PITCH_MIN_DEG, TILT_MOUNT_PITCH_MAX_DEG)
    return max(lo, min(hi, angle))


def get_towfish_camera_tilt(vehicle_pitch_deg=None, with_body=False,
                            servo_msg=None):
    """Camera tilt (degrees), world-relative (earth-frame). Negative = down.

    The mount runs earth-frame stabilised, so the servo continuously
    trims the *body-frame* angle to hold a fixed earth-frame pointing.
    The number worth publishing (for EXIF / photogrammetry) is that
    world-relative angle, which is::

        world_pitch = body_pitch(SERVO16) + vehicle_pitch

    ``vehicle_pitch_deg`` should be the towfish ATTITUDE pitch in degrees;
    if omitted it is fetched here (one extra mavlink2rest GET). Returns
    ``None`` when the servo PWM is unavailable (e.g. disarmed, channel 0).

    With ``with_body`` the return becomes ``(world_deg, body_deg)``. The
    body-frame angle is the raw servo deflection -- how the camera is
    aimed relative to the fish itself -- which is recorded alongside the
    earth-frame value because it is the quantity that describes the
    physical install rather than the attitude of the moment.

    ``servo_msg`` is an already-fetched SERVO_OUTPUT_RAW message, so a
    caller that also wants zoom can share one HTTP round-trip.
    """
    try:
        message = servo_msg if servo_msg is not None else _servo_output_message()
        pwm = message.get(f'servo{TILT_SERVO_CHANNEL}_raw', None)
        body_deg = tilt_pwm_to_body_deg(pwm)
        if body_deg is None:
            return (None, None) if with_body else None
        if vehicle_pitch_deg is None:
            vehicle_pitch_deg = get_towfish_attitude().get('pitch')
        world_deg = body_deg + (vehicle_pitch_deg or 0.0)
        return (world_deg, body_deg) if with_body else world_deg
    except Exception as e:
        logger.debug(f"Error fetching camera tilt: {str(e)}")
    return (None, None) if with_body else None

def create_ass_file(video_path):
    """Create a new .ass (Advanced SubStation Alpha) subtitle file for full telemetry overlay."""
    base, _ = os.path.splitext(video_path)
    ass_path = base + '.ass'
    with open(ass_path, 'w') as f:
        f.write("[Script Info]\n")
        f.write("Title: Telemetry Data\n")
        f.write("ScriptType: v4.00+\n")
        f.write("WrapStyle: 0\n")
        f.write("ScaledBorderAndShadow: yes\n")
        f.write("PlayResX: 1920\n")
        f.write("PlayResY: 1080\n")
        f.write("\n")
        f.write("[V4+ Styles]\n")
        f.write("Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, "
                "OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, "
                "ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, "
                "Alignment, MarginL, MarginR, MarginV, Encoding\n")
        f.write("Style: Telem,Consolas,16,&H00FFFFFF,&H000000FF,&H00000000,"
                "&H80000000,-1,0,0,0,100,100,0,0,3,0,0,7,10,10,10,1\n")
        f.write("\n")
        f.write("[Events]\n")
        f.write("Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text\n")
    return ass_path

def format_ass_timestamp(seconds):
    """Format seconds into ASS timestamp format (H:MM:SS.cc)"""
    hours = int(seconds // 3600)
    minutes = int((seconds % 3600) // 60)
    secs = int(seconds % 60)
    centiseconds = int((seconds - int(seconds)) * 100)
    return f"{hours}:{minutes:02d}:{secs:02d}.{centiseconds:02d}"

def parse_ass_timestamp(ts):
    """Parse ASS timestamp (H:MM:SS.cc) to seconds."""
    parts = ts.strip().split(':')
    hours = int(parts[0])
    minutes = int(parts[1])
    sec_parts = parts[2].split('.')
    seconds = int(sec_parts[0])
    centiseconds = int(sec_parts[1]) if len(sec_parts) > 1 else 0
    return hours * 3600 + minutes * 60 + seconds + centiseconds / 100.0

def update_ass_file():
    """Update ASS overlay with labeled telemetry at 5 Hz.

    Like the SRT writer, timestamps are relative to ``sidecar_epoch``
    (reset per leg in transect mode). Any field whose source is not fresh
    is rendered blank ("--") rather than re-using the last value, so the
    overlay never shows stale numbers during a telemetry dropout.
    """
    global stop_ass_thread, ass_subtitle_counter

    ass_update_rate = 5

    while not stop_ass_thread and recording:
        try:
            with _sidecar_lock:
                ass_path = current_ass_file
                epoch = sidecar_epoch
                if ass_path and epoch:
                    ass_subtitle_counter += 1
                    elapsed = (datetime.now() - epoch).total_seconds()
                    if elapsed < 0:
                        elapsed = 0.0
                    have_entry = True
                else:
                    have_entry = False

            if have_entry:
                start_ts = format_ass_timestamp(elapsed)
                end_ts = format_ass_timestamp(elapsed + 1 / ass_update_rate)

                tf_att = get_towfish_attitude()
                tf_depth = get_depth_data()
                tf_climb = get_vfr_hud_data()
                tf_temp = get_baro_data()

                bb_lat, bb_lon, _ = get_blueboat_gps_position()
                bb_att = get_blueboat_attitude()
                bb_spd = get_blueboat_speed()

                tf_yaw = f"Yaw:{tf_att['yaw']:.1f}" if 'yaw' in tf_att else "Yaw:--"
                tf_roll = f"Roll:{tf_att['roll']:.1f}" if 'roll' in tf_att else "Roll:--"
                tf_dep = f"Dep:{tf_depth:.1f}" if tf_depth is not None else "Dep:--"
                tf_clm = f"Clm:{tf_climb:.2f}" if tf_climb is not None else "Clm:--"
                tf_tmp = f"Tmp:{tf_temp:.1f}" if tf_temp is not None else "Tmp:--"
                tf_parts = f"TF {tf_yaw} {tf_roll} {tf_dep} {tf_clm} {tf_tmp}"

                # BlueBoat fields come from the tow vehicle -- blank them
                # when not fresh rather than holding the last fix.
                bb_gps = f"{bb_lat:.6f},{bb_lon:.6f}" if bb_lat is not None else "--,--"
                bb_yaw = f"Yaw:{bb_att['yaw']:.1f}" if 'yaw' in bb_att else "Yaw:--"
                bb_pitch = f"Pitch:{bb_att['pitch']:.1f}" if 'pitch' in bb_att else "Pitch:--"
                bb_speed = f"Spd:{bb_spd:.1f}" if bb_spd is not None else "Spd:--"
                bb_parts = f"BB {bb_gps} {bb_yaw} {bb_pitch} {bb_speed}"

                text = f"{tf_parts} | {bb_parts}"
                line = f"Dialogue: 0,{start_ts},{end_ts},Telem,,0,0,0,,{text}\n"

                try:
                    with open(ass_path, 'a') as f:
                        f.write(line)
                except Exception as e:
                    logger.debug("ASS append failed (%s): %s", ass_path, e)

            time.sleep(1 / ass_update_rate)
        except Exception as e:
            logger.error(f"Error updating ASS file: {str(e)}")
            time.sleep(1)

def adjust_ass_timing(ass_path, video_duration):
    """Adjust ASS dialogue timestamps to match actual video duration."""
    try:
        with open(ass_path, 'r') as f:
            lines = f.readlines()

        header_lines = []
        dialogue_lines = []
        max_time = 0

        for line in lines:
            if line.startswith('Dialogue:'):
                dialogue_lines.append(line)
                parts = line.split(',', 9)
                if len(parts) >= 3:
                    end_sec = parse_ass_timestamp(parts[2])
                    max_time = max(max_time, end_sec)
            else:
                header_lines.append(line)

        if not dialogue_lines or max_time == 0:
            logger.warning("No valid ASS dialogue entries found")
            return False

        scale = video_duration / max_time
        if abs(scale - 1.0) < 0.01:
            logger.info("ASS timing already within 1% of video duration")
            return True

        with open(ass_path, 'w') as f:
            for line in header_lines:
                f.write(line)
            for line in dialogue_lines:
                parts = line.split(',', 9)
                if len(parts) >= 3:
                    start_sec = parse_ass_timestamp(parts[1]) * scale
                    end_sec = parse_ass_timestamp(parts[2]) * scale
                    parts[1] = format_ass_timestamp(start_sec)
                    parts[2] = format_ass_timestamp(end_sec)
                f.write(','.join(parts))

        logger.info(f"ASS timing adjusted (scaled by {scale:.4f})")
        return True
    except Exception as e:
        logger.error(f"Error adjusting ASS timing: {str(e)}")
        return False

def fetch_telemetry_block():
    """Read the full towfish + tow-vehicle telemetry block in one shot.

    Shared by the timelapse capture loop (where it runs in a worker
    thread parallel to the JPEG fetch so the samples share the camera
    shutter's wall-clock window) and by the video sidecar writer. One
    definition means a video leg and a still-image leg record the same
    fields, computed the same way.

    Returns a dict (always populated, with None values where data was
    unavailable) plus a ``fetch_ms`` field recording how long the reads
    took, so consumers can judge staleness.
    """
    t0 = time.monotonic()
    try:
        bb_lat, bb_lon, bb_alt = get_blueboat_gps_position()
        # One ATTITUDE read gives heading (yaw), roll and pitch, so we
        # geotag and record the full towfish orientation per sample
        # without extra mavlink2rest round-trips.
        att = get_towfish_attitude()
        heading = att.get('yaw')
        roll = att.get('roll')
        pitch = att.get('pitch')
        gps_lat, gps_lon = offset_towed_position(bb_lat, bb_lon, heading)
        # Pressure depth from VFR_HUD, not AHRS2: AHRS2.altitude is not
        # populated on this towfish (it logs as NaN), which used to make
        # every depth and altitude read zero.
        depth = _get_towfish_depth_m()
        temp = get_baro_data()
        # One SERVO_OUTPUT_RAW read yields tilt, body-frame mount angle
        # and zoom, so EXIF FocalLength can track the 3.6-11 mm lens
        # without a second mavlink2rest round-trip.
        servos = _servo_output_message()
        tilt, mount_pitch = get_towfish_camera_tilt(
            vehicle_pitch_deg=pitch, with_body=True, servo_msg=servos)
        zoom_frac = zoom_pwm_to_frac(
            servos.get(f'servo{ZOOM_SERVO_CHANNEL}_raw'))
        # Height above the seabed, from the boat's sounder replayed at
        # the tow delay. This is what lands in EXIF GPSAltitude.
        tow_alt, alt_detail = compute_towfish_altitude(depth)
    except Exception:
        logger.exception("Telemetry fetch raised")
        bb_lat = bb_lon = bb_alt = None
        gps_lat = gps_lon = None
        heading = None
        roll = None
        pitch = None
        tow_alt = None
        depth = None
        temp = None
        tilt = None
        mount_pitch = None
        zoom_frac = None
        alt_detail = {"sonar_depth_m": None, "tow_delay_s": None,
                      "sonar_age_err_s": None, "altitude_m": None}
    # Attach a snapshot of the surf-track controller to the same
    # telemetry sample so the CSV rows for the same instant carry both
    # sides (measurement and command) without a second HTTP round-trip
    # or a second lock acquisition.
    surf = _surftrack.snapshot()
    return {
        'bb_lat': bb_lat, 'bb_lon': bb_lon, 'bb_alt': bb_alt,
        'gps_lat': gps_lat, 'gps_lon': gps_lon,
        'heading': heading, 'roll': roll, 'pitch': pitch,
        'tow_alt': tow_alt,
        'depth': depth, 'temp': temp, 'tilt': tilt,
        'mount_pitch': mount_pitch,
        'zoom_frac': zoom_frac,
        'sonar_depth': alt_detail['sonar_depth_m'],
        'tow_delay_s': alt_detail['tow_delay_s'],
        'fetch_ms': round((time.monotonic() - t0) * 1000, 1),
        'surf_state': surf.get('state'),
        'surf_target_altitude_m': surf.get('target_altitude_m'),
        'surf_commanded_depth_m': surf.get('commanded_depth_m'),
        'surf_error_m': surf.get('error_m'),
    }


def update_geo_sidecars():
    """Write the SRT position cue and the telemetry CSV row, 5 Hz.

    Both files are produced from a *single* telemetry sample per tick,
    so they can never disagree about a given instant -- the SRT stays a
    minimal, player-readable position track while the CSV carries the
    full orientation set that photogrammetry needs.

    Timestamps are relative to ``sidecar_epoch`` (reset per leg in
    transect mode), then rescaled to the encoded duration when the files
    are finalised. When tow-vehicle telemetry is *not fresh* (GPS fetch
    failed/timed out) the SRT entry is written with EMPTY position values
    rather than carrying the last known fix forward -- gaps stay explicit
    and never get back-filled with stale coordinates.
    """
    global stop_srt_thread, srt_subtitle_counter

    srt_update_rate = 5  # Updates per second (5 Hz for position data)

    while not stop_srt_thread and recording:
        try:
            # Cheap bookkeeping under the lock: capture the files + epoch
            # and claim a sequence number atomically so a concurrent leg
            # rotation can't interleave a half-written entry.
            with _sidecar_lock:
                srt_path = current_srt_file_rtsp
                csv_path = current_video_csv_file
                wp_label = current_video_csv_wp
                epoch = sidecar_epoch
                if srt_path and epoch:
                    srt_subtitle_counter += 1
                    entry_num = srt_subtitle_counter
                    elapsed = (datetime.now() - epoch).total_seconds()
                    if elapsed < 0:
                        elapsed = 0.0
                else:
                    entry_num = None

            if entry_num is not None:
                ts_local = datetime.now()
                start_timestamp = format_srt_timestamp(elapsed)
                end_timestamp = format_srt_timestamp(elapsed + 1 / srt_update_rate)

                # Fresh fetch every iteration; a None lat/lon means the
                # tow vehicle is unreachable / data is stale.
                telem = fetch_telemetry_block()
                offset_lat = telem['gps_lat']
                offset_lon = telem['gps_lon']
                towfish_alt = telem['tow_alt']

                if offset_lat is not None and offset_lon is not None:
                    alt_str = f"{towfish_alt:.1f}" if towfish_alt is not None else ""
                    pos_line = (f"latitude: {offset_lat:.6f} "
                                f"longitude: {offset_lon:.6f} "
                                f"altitude: {alt_str}")
                else:
                    # Not fresh -> empty values (no stale carry-forward).
                    pos_line = "latitude:  longitude:  altitude: "

                srt_entry = (
                    f"{entry_num}\n"
                    f"{start_timestamp} --> {end_timestamp}\n"
                    f"{pos_line}\n"
                    f"\n"
                )
                try:
                    with open(srt_path, 'a') as f:
                        f.write(srt_entry)
                except Exception as e:
                    logger.debug("SRT append failed (%s): %s", srt_path, e)

                if csv_path:
                    try:
                        with open(csv_path, 'a', newline='') as f:
                            csv.writer(f).writerow(
                                _video_csv_row(ts_local, elapsed, csv_path,
                                               wp_label, telem)
                            )
                    except Exception as e:
                        logger.debug("Telemetry CSV append failed (%s): %s",
                                     csv_path, e)

            time.sleep(1 / srt_update_rate)
        except Exception as e:
            logger.error(f"Error updating geo sidecars: {str(e)}")
            time.sleep(1)


def _video_csv_row(ts_local, elapsed, csv_path, wp_label, telem):
    """Format one ``_VIDEO_CSV_HEADER`` row from a telemetry sample.

    Number formatting matches the timelapse CSV column-for-column so
    both sidecars parse identically downstream.
    """
    def num(value, fmt):
        return format(value, fmt) if value is not None else ""

    video_file = os.path.basename(csv_path).replace('_telemetry.csv', '')
    return [
        ts_local.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3],
        f"{elapsed:.3f}",
        video_file,
        wp_label or "",
        num(telem['gps_lat'], '.6f'),
        num(telem['gps_lon'], '.6f'),
        num(telem['bb_alt'], '.2f'),
        num(telem['tow_alt'], '.2f'),
        num(telem['heading'], '.1f'),
        num(telem['roll'], '.1f'),
        num(telem['pitch'], '.1f'),
        num(telem['depth'], '.2f'),
        num(telem['temp'], '.2f'),
        num(telem['tilt'], '.1f'),
        f"{telem['fetch_ms']:.1f}",
        num(telem.get('mount_pitch'), '.1f'),
        num(telem.get('sonar_depth'), '.2f'),
        num(telem.get('tow_delay_s'), '.1f'),
        num(None if telem.get('zoom_frac') is None
            else telem['zoom_frac'] * 100.0, '.1f'),
        telem.get('surf_state') or "",
        num(telem.get('surf_target_altitude_m'), '.2f'),
        num(telem.get('surf_commanded_depth_m'), '.2f'),
        num(telem.get('surf_error_m'), '.2f'),
    ]

async def data_lake_handler(websocket):
    """Stream recording state to Cockpit data lake clients."""
    logger.info(f"Data lake client connected: {websocket.remote_address}")
    try:
        while True:
            value = "true" if recording else "false"
            await websocket.send(f"{DATA_LAKE_RECORDING_VAR}={value}")
            await asyncio.sleep(0.5)
    except ConnectionClosed:
        logger.info(f"Data lake client disconnected: {websocket.remote_address}")

async def data_lake_main():
    """Start the data lake WebSocket server and run forever."""
    async with websockets.serve(data_lake_handler, DATA_LAKE_WS_HOST, DATA_LAKE_WS_PORT):
        logger.info(f"Data lake WebSocket server started on ws://{DATA_LAKE_WS_HOST}:{DATA_LAKE_WS_PORT}")
        await asyncio.Future()

def start_data_lake_server():
    """Run the data lake WebSocket server in a background thread."""
    def run():
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        loop.run_until_complete(data_lake_main())

    thread = threading.Thread(target=run, daemon=True)
    thread.start()

# ---------------------------------------------------------------------------
# Recording diagnostics: event log, GStreamer stderr, Pi4 stats, watchdog
# ---------------------------------------------------------------------------

def create_events_file(video_path):
    """Create a new NDJSON file for recording events."""
    base, _ = os.path.splitext(video_path)
    events_path = base + '_events.ndjson'
    with open(events_path, 'w') as f:
        pass
    return events_path

def log_event(event_type, detail=""):
    """Write a timestamped event to the recording events log."""
    if not current_events_file:
        return
    try:
        event = {
            "ts": time.time(),
            "time": datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3],
            "event": event_type,
            "detail": str(detail)
        }
        with open(current_events_file, 'a') as f:
            f.write(json.dumps(event) + '\n')
    except Exception as e:
        logger.debug(f"Error writing event log: {e}")

def _read_disk_free_mb(path=None):
    """Read free disk space on a recording path in MB.

    Defaults to the local extension volume to preserve the historical
    behaviour of the /status endpoint; callers that record to USB can
    pass the resolved path to get the *active* target's free space.
    """
    target = path or LOCAL_RECORDING_DIR
    try:
        stat = os.statvfs(target)
        return round((stat.f_bavail * stat.f_frsize) / (1024 * 1024), 1)
    except Exception:
        return None


def _resolve_recording_dir(subfolder=None, force_local=False):
    """Decide where the next recording should be written.

    Returns a tuple ``(dir_path, on_usb)``. When the user prefers USB
    *and* the drive is currently usable (mounted with at least
    ``USB_MIN_FREE_GB`` free) the path is on the USB mount; otherwise
    we fall back to ``LOCAL_RECORDING_DIR``. The local fallback is
    automatic so a near-full or unplugged stick can never wedge the
    recorder.

    ``subfolder`` is appended under the USB ``Towfish/`` root when
    given (used for per-session timelapse folders); video recordings
    that share one root pass ``None`` and get the Towfish root itself.

    ``force_local`` is set by the failover path so a session that
    just lost USB doesn't immediately re-pick USB on restart.
    """
    use_usb = (
        not force_local
        and storage_preference == "usb"
        and usb_storage.is_usable()
    )
    if use_usb:
        try:
            if subfolder:
                rec_dir = usb_storage.get_recording_dir(subfolder)
            else:
                rec_dir = usb_storage.get_recording_dir("")
                # get_recording_dir always returns ``<root>/Towfish/<subfolder>``;
                # an empty subfolder just gives us ``<root>/Towfish/`` which is
                # exactly what we want for files that live at the session root.
            return rec_dir, True
        except Exception as e:
            logger.warning(
                f"USB resolve failed ({e}); falling back to local storage"
            )

    if storage_preference == "usb" and not force_local:
        logger.info(
            "USB preferred but not usable (mounted=%s, fstype=%s, free_mb=%s); "
            "falling back to local storage at %s",
            usb_storage.is_mounted(),
            usb_storage.get_fstype() or None,
            usb_storage.get_free_mb(),
            LOCAL_RECORDING_DIR,
        )

    os.makedirs(LOCAL_RECORDING_DIR, exist_ok=True)
    if subfolder:
        local = os.path.join(LOCAL_RECORDING_DIR, subfolder)
        os.makedirs(local, exist_ok=True)
        return local, False
    return LOCAL_RECORDING_DIR, False


# ── Mid-recording USB failover ───────────────────────────────────────────
# A background daemon watches the USB drive while a session is writing to
# it and moves the session to local storage on either failure mode:
#
#   "lost"  -- drive yanked, FS error: usb_storage.is_healthy() goes False.
#   "full"  -- drive ran out of room mid-mission. A full filesystem still
#              stats fine, so health never catches this; we watch free
#              space against usb_storage.USB_MIN_FREE_MB_RECORDING instead
#              and move while there is still room to finalise the file.
#
# Either way we kill the current session and immediately restart on local
# storage with force_local=True so we don't bounce straight back.

_USB_HEALTH_INTERVAL_S = 5.0
_usb_health_thread = None
_usb_health_stop = threading.Event()

#: Set by a capture path that has actually hit ENOSPC, so the watcher can
#: fail over on the next tick instead of waiting for free space to cross the
#: low-water mark. Belt-and-braces for a drive that fills faster than the
#: poll interval, or one whose free-space reporting we can't trust.
_usb_space_alarm = threading.Event()


def _raise_usb_space_alarm(where):
    """Flag that a write hit ENOSPC on the USB drive.

    Called from capture threads, which must not run the failover
    themselves: it stops and restarts the very session they belong to,
    so doing it inline would have a thread join itself. Handing the work
    to the watcher keeps all session teardown on one thread.
    """
    if not usb_recording:
        return
    if not _usb_space_alarm.is_set():
        logger.error("USB write hit ENOSPC in %s; requesting failover", where)
    _usb_space_alarm.set()


def _handle_usb_failover(reason="lost"):
    """Stop the active USB-backed session and restart it on local storage.

    Runs from the USB health watcher thread; takes ``_mode_lock`` so it
    can never race the Flask /start, /stop, /timelapse routes or the
    TransectMonitor's own start/stop calls.

    ``reason`` is ``"lost"`` (drive gone) or ``"full"`` (out of space), and
    is surfaced on /status so the operator can tell a yanked stick from one
    that simply filled up.
    """
    global usb_recording, usb_failover_count, usb_failover_reason
    with _mode_lock:
        if not usb_recording:
            return
        active_mode = mode
        detail = ("ran out of space" if reason == "full" else "was lost")
        logger.warning("USB failover: storage %s mid-recording "
                       "(mode=%s, free_mb=%s)",
                       detail, active_mode, usb_storage.get_free_mb())
        log_event("usb_failover",
                  f"USB storage {detail} during recording "
                  f"(mode={active_mode}, reason={reason})")
        usb_failover_count += 1
        usb_failover_reason = reason

        # Moving to a local disk that is itself nearly full just relocates
        # the problem, and the operator can only act on it if we say so.
        local_free = _read_disk_free_mb(LOCAL_RECORDING_DIR)
        if local_free is not None and local_free < _LOCAL_LOW_FREE_MB:
            logger.error("USB failover: local storage is also low "
                         "(%.0f MB free at %s) -- recording may stop shortly",
                         local_free, LOCAL_RECORDING_DIR)
            log_event("local_storage_low",
                      f"{local_free:.0f} MB free at {LOCAL_RECORDING_DIR}")

        try:
            if active_mode == MODE_VIDEO:
                _stop_video_session()
                _start_video_session(base_prefix="video_rtsp",
                                     target_mode=MODE_VIDEO,
                                     force_local=True)
            elif active_mode == MODE_TIMELAPSE:
                # Stop the manual timelapse session, then restart it on
                # local storage. Mirrors the dropcam failover path.
                global _timelapse
                session = _timelapse
                _timelapse = None
                if session is not None:
                    session.stop()
                _set_mode(MODE_IDLE)
                # Re-create on local storage, continuing the day's folder
                # and global sequence (start() re-scans it) under a fresh
                # source_tag so the failover frames stay attributable.
                subfolder = _survey_day_subfolder()
                source_tag = _make_source_tag("tl")
                out_dir, _ = _resolve_recording_dir(
                    subfolder=subfolder, force_local=True,
                )
                new_session = TimelapseSession(snap_url=snapshot_url,
                                               out_dir=out_dir,
                                               source_tag=source_tag,
                                               new_csv_part=True)
                new_session.on_usb = False
                new_session.start()
                _timelapse = new_session
                _set_mode(MODE_TIMELAPSE)
            elif active_mode == MODE_TRANSECT:
                # Transect is the mode an actual survey runs in, so tearing
                # it down on a storage problem means abandoning the mission
                # the boat is still flying. Ask the monitor to swap the
                # in-flight capture onto local storage and stay in
                # "recording" instead; it re-opens the session at the
                # current waypoint so the leg continues.
                swapped = False
                if _transect_monitor is not None:
                    try:
                        swapped = _transect_monitor.swap_to_local_storage()
                    except Exception:
                        logger.exception("transect storage swap failed")
                if not swapped:
                    # Swap failed, so fall back to the old behaviour: stop
                    # everything rather than let a session keep writing at
                    # a drive that is gone or full. The operator can
                    # re-enable, which will start on local storage.
                    logger.warning(
                        "transect storage swap unavailable; disabling monitor")
                    if _transect_monitor is not None:
                        try:
                            _transect_monitor.disable()
                        except Exception:
                            logger.exception("transect monitor disable failed")
                    if _session is not None:
                        try:
                            _stop_video_session()
                        except Exception:
                            logger.exception("post-disable video stop failed")
                    if _timelapse is not None:
                        try:
                            _stop_transect_timelapse()
                        except Exception:
                            logger.exception("post-disable timelapse stop failed")
                    _set_mode(MODE_IDLE)
            else:
                logger.warning("USB failover: unexpected mode=%s, no-op",
                               active_mode)
                usb_recording = False
                return
        except Exception:
            logger.exception("USB failover: restart on local storage failed")
            usb_recording = False
            return

        # The mode-specific branches above either restarted on local
        # storage (MODE_VIDEO / MODE_TIMELAPSE) and reset usb_recording
        # via _start_*/_stop_*, or tore everything down (MODE_TRANSECT).
        # Clear the flag explicitly to be safe.
        if mode == MODE_IDLE:
            usb_recording = False

        logger.info("USB failover complete: now recording to local storage "
                    "(mode=%s, failovers=%d)", mode, usb_failover_count)
        log_event("usb_failover_complete",
                  f"resumed mode={mode} on local storage")


def _gst_error_is_no_space(err):
    """Is this GStreamer GError a "disk is full" from a sink?

    Prefer the typed domain/code so we aren't matching on message text,
    which is translated; fall back to a substring only if the typed check
    isn't available on this GStreamer build.
    """
    try:
        if err.matches(Gst.ResourceError.quark(), Gst.ResourceError.NO_SPACE_LEFT):
            return True
    except Exception:
        pass
    return "no space left" in (getattr(err, "message", "") or "").lower()


def _usb_health_loop():
    """Trigger failover when the USB drive is lost or fills up mid-recording."""
    while not _usb_health_stop.is_set():
        try:
            if usb_recording:
                reason = None
                if not usb_storage.is_healthy():
                    reason = "lost"
                elif _usb_space_alarm.is_set():
                    reason = "full"
                elif not usb_storage.has_recording_headroom():
                    reason = "full"
                if reason is not None:
                    _handle_usb_failover(reason)
                    # Clear only after the swap, so a capture thread that
                    # trips ENOSPC again on the new target can re-arm it.
                    _usb_space_alarm.clear()
        except Exception:
            logger.exception("USB health watcher raised")
        _usb_health_stop.wait(_USB_HEALTH_INTERVAL_S)


def _start_usb_health_watcher():
    """Start the USB health watcher thread (idempotent)."""
    global _usb_health_thread
    if _usb_health_thread and _usb_health_thread.is_alive():
        return
    _usb_health_stop.clear()
    _usb_health_thread = threading.Thread(
        target=_usb_health_loop, name="usb-health", daemon=True,
    )
    _usb_health_thread.start()
    logger.info("USB health watcher started (interval=%.1fs)",
                _USB_HEALTH_INTERVAL_S)

# ---------------------------------------------------------------------------
# In-process GStreamer recording with auto-restart watchdog.
#
# Replaces the legacy ``subprocess.Popen(["gst-launch-1.0", ...])`` path.
# The pipeline shape itself mirrors the hauv-v2 branch's RTSP recorder
# (UDP transport, latency=5000, h264parse config-interval=-1, big leaky
# queue between parser and muxer); the only structural addition here is
# ``splitmuxsink`` so the watchdog can roll a new on-disk part on each
# pipeline rebuild without losing what was already recorded. Key
# motivations:
#
# * RTSP drops at 4K bitrates silently kill the recorder. The watchdog
#   here detects ERROR/EOS on the GStreamer bus *and* file-stall and
#   restarts the pipeline automatically; per-restart files are written
#   via ``splitmuxsink`` so we never lose the previously-recorded data.
#   Only the /stop Flask route ever sets the stop event -- everything
#   else respawns.
# * Codec is whatever the camera serves, H.264 or H.265, found by asking
#   the stream (_probe_rtsp_codec). An earlier H.265 setup dropped the RTSP
#   session at random large file sizes at 4K; with fragmented MP4 a drop now
#   only starts a new part that plays, and the watchdog's restart count in
#   /status shows whether H.265 drops more than H.264 did.
# * Only the video stream is taken (rtspsrc ``select-stream``): the camera
#   can also offer audio, and an audio pad left unlinked stops the pipeline
#   ("Delayed linking failed", then "Internal data stream error").
# * The 1-hour MPEG-TS PTS offset that breaks VLC playback comes from
#   ``mpegtsmux`` reusing rtspsrc's first PTS. ``splitmuxsink`` opens a
#   fresh muxer per fragment (PTS resets to zero) so every part plays
#   straight away.
# * ``wait-for-keyframe=true`` + ``alignment=au`` + ``config-interval=-1``
#   guarantee every part starts at a decodable SPS+PPS+IDR.
# * ``async-finalize=false`` per the doris h265 docstring: their tests
#   showed ``async-finalize=true`` could silently freeze splitmuxsink
#   mid-rotation while the bus continued to report the pipeline healthy.
# ---------------------------------------------------------------------------

_RESTART_BACKOFF_S = 1.0
_MIN_GOOD_RUNTIME_S = 3.0
_MAX_BACKOFF_S = 5.0
_STOP_EOS_TIMEOUT_S = 5.0

# How many consecutive 5-second polls with no file growth count as a
# stall (and thus a hung pipeline that needs respawning).
_STALL_POLLS_BEFORE_RESTART = 3

_gst_init_lock = threading.Lock()
_gst_initialized = False

def _ensure_gst_init():
    global _gst_initialized
    with _gst_init_lock:
        if not _gst_initialized:
            Gst.init(None)
            _gst_initialized = True
            logger.info("GStreamer initialized (version %s)", Gst.version_string())

#: ``splitmuxsink max-size-bytes`` value used when recording to a vfat USB.
#: FAT32 caps single files at 4 GiB; rolling at 3.5 GiB leaves headroom for
#: muxer overhead so the active fragment can finalise before the cap hits.
FAT32_MAX_PART_BYTES = int(3.5 * 1024 * 1024 * 1024)

#: MP4 recordings are written as fragmented MP4: the header (``moov``) goes
#: out first and a self-contained fragment every MP4_FRAGMENT_MS after it,
#: so a part cut short by a watchdog restart, a Pi freeze or a power cut
#: still plays up to its last fragment. A plain mp4mux writes its index only
#: at a clean EOS; every part of the 4 Dec sea trial was left as a bare
#: ``mdat`` no player would open. splitmuxsink on GStreamer 1.16 drops the
#: muxer's fragmentation (tested on the fish, 4 Dec), so MP4 parts are one
#: pipeline each: mp4mux straight into a filesink, and a new part is a new
#: pipeline (a split costs the ~1-2 s the RTSP source takes to restart).
MP4_FRAGMENT_MS = 1000


def _mp4mux_can_fragment():
    return _element_has_property("mp4mux", "fragment-duration")


#: RTP depayloader and parser per video codec. Both muxers (mp4mux,
#: mpegtsmux) take either codec.
VIDEO_CODECS = {
    "h264": ("rtph264depay", "h264parse"),
    "h265": ("rtph265depay", "h265parse"),
}
#: Used when the stream can't be asked (camera slow to answer): the
#: camera's current setting, H.265 since 5 Dec 2026.
DEFAULT_VIDEO_CODEC = "h265"
_FFPROBE_CODECS = {"h264": "h264", "hevc": "h265", "h265": "h265"}
_CODEC_PROBE_TIMEOUT_S = 10.0


def _probe_rtsp_codec(rtsp_url, timeout_s=_CODEC_PROBE_TIMEOUT_S):
    """The video codec ``rtsp_url`` serves: "h264", "h265", or None.

    Asks the stream itself with ffprobe (already in the image for the
    sidecar durations), over TCP so one lost UDP packet can't fail it.
    None when ffprobe is missing, times out, or reports something else;
    the caller then keeps its last known codec.
    """
    try:
        out = subprocess.run(
            ["ffprobe", "-v", "error", "-rtsp_transport", "tcp",
             "-select_streams", "v:0", "-show_entries", "stream=codec_name",
             "-of", "csv=p=0", rtsp_url],
            capture_output=True, text=True, timeout=timeout_s,
        )
    except (OSError, subprocess.TimeoutExpired) as e:
        logger.warning("codec probe failed: %s", e)
        return None
    name = (out.stdout or "").strip().splitlines()
    codec = _FFPROBE_CODECS.get(name[0].strip().lower()) if name else None
    if codec is None:
        logger.warning("codec probe: unrecognised answer rc=%s out=%r err=%r",
                       out.returncode, out.stdout, (out.stderr or "")[-200:])
    return codec


def _rtsp_select_video(_src, _num, caps):
    """rtspsrc ``select-stream``: take the video stream only, never audio."""
    try:
        media = caps.get_structure(0).get_string("media")
    except Exception:
        return True
    return media is None or media == "video"

_element_prop_cache = {}


def _element_has_property(factory_name, prop_name):
    """Whether the installed ``factory_name`` element exposes ``prop_name``.

    Element properties come and go between GStreamer releases and the
    BlueOS base image is not pinned to one, so anything version-dependent
    has to be probed rather than assumed. This matters because
    ``Gst.parse_launch`` treats an unknown property as a *fatal* parse
    error: a single flag the runtime doesn't recognise takes out the whole
    recorder rather than degrading. Cached because it's asked once per
    pipeline build and the answer can't change while we're running.
    """
    key = (factory_name, prop_name)
    if key not in _element_prop_cache:
        present = False
        try:
            _ensure_gst_init()
            element = Gst.ElementFactory.make(factory_name, None)
            if element is None:
                logger.warning("property probe: element %s unavailable", factory_name)
            else:
                present = element.find_property(prop_name) is not None
        except Exception:
            logger.exception("property probe failed for %s %s",
                             factory_name, prop_name)
        _element_prop_cache[key] = present
        logger.info("property probe: %s has %s = %s",
                    factory_name, prop_name, present)
    return _element_prop_cache[key]


def _build_pipeline_description(rtsp_url, container_fmt, proto,
                                mux_name="muxsink", max_size_bytes=0,
                                fragmented_mp4=False, codec="h264"):
    """Build the gst-parse_launch description for one RTSP session.

    ``codec`` ("h264" or "h265") picks the depayloader and parser; the rest
    of the pipeline is the same for both. ``rtspsrc`` is named ``src`` so
    the caller can restrict it to the video stream (_rtsp_select_video).

    Mirrors the hauv-v2 branch's RTSP recording pipeline (UDP transport,
    latency=5000, h264parse config-interval=-1, big leaky queue between
    parser and muxer) but swaps the single ``filesink`` for a
    ``splitmuxsink`` so the watchdog can roll a new on-disk part on each
    pipeline rebuild without losing what was already recorded.

    History: an earlier H.265 setup dropped the RTSP session at random
    large file sizes at 4K, leaving short parts that wouldn't play. Parts
    are now fragmented MP4, so a drop costs a second or two of video, not
    the part.

    Per-fragment PTS reset by splitmuxsink also keeps VLC happy (the
    old single-mpegtsmux path produced a 1-hour PTS offset that broke
    playback until you scrubbed past it).

    ``max_size_bytes`` (default 0 = unlimited) asks splitmuxsink to roll
    a new part once the current file reaches the byte threshold. Used
    when the resolved target lives on a vfat USB stick to stay under
    the FAT32 4 GiB per-file cap.

    ``fragmented_mp4`` (MP4 only) replaces the splitmuxsink with a
    fragmenting ``mp4mux`` into a ``filesink`` named ``fsink`` whose
    ``location`` the caller sets: one file per pipeline, playable however
    it ends (see MP4_FRAGMENT_MS).

    Deliberately *no* ``stream-format`` capsfilter ahead of the muxer:
    the two containers disagree (``mp4mux`` only accepts ``avc``, while
    ``mpegtsmux`` only accepts ``byte-stream``), so pinning either one
    makes the other container fail to link at parse time. Leaving it out
    lets ``h264parse`` negotiate whatever the configured muxer asks for.
    """
    if container_fmt == "mpegts":
        muxer_factory = "mpegtsmux"
    else:
        muxer_factory = "mp4mux"
    proto = proto if proto in VALID_STREAM_PROTOCOLS else DEFAULT_STREAM_PROTOCOL
    # Starting a part mid-GOP yields a leading burst of undecodable
    # frames, which "wait-for-keyframe" avoids -- but it only exists from
    # GStreamer 1.20, and asking for it on 1.16 is a fatal parse error.
    # splitmuxsink still gates each fragment on a keyframe regardless, so
    # omitting it on older runtimes costs nothing at a file boundary.
    depay_name, parse_name = VIDEO_CODECS.get(codec, VIDEO_CODECS["h264"])
    depay = depay_name
    if _element_has_property(depay_name, "wait-for-keyframe"):
        depay += " wait-for-keyframe=true"
    head = (
        f"rtspsrc name=src location={rtsp_url} latency=5000 "
        f"protocols={proto} retry=5 timeout=5000000 "
        f"! {depay} "
        f"! {parse_name} config-interval=-1 "
        # hauv-v2 leaky queue: absorbs RTSP jitter so a brief mux stall
        # never back-pressures the depayloader (which would otherwise
        # drop the RTP session). 30 s of headroom, no byte/buffer cap,
        # leak the oldest frames downstream if anything ever wedges.
        f"! queue max-size-time=30000000000 max-size-bytes=0 max-size-buffers=0 "
        f"leaky=downstream silent=true "
    )
    if fragmented_mp4 and container_fmt != "mpegts":
        return (head + f"! mp4mux name={mux_name} fragment-duration={MP4_FRAGMENT_MS} "
                f"! filesink name=fsink")
    return (
        head +
        f"! splitmuxsink name={mux_name} max-size-time=0 "
        f"max-size-bytes={int(max_size_bytes)} "
        f"muxer-factory={muxer_factory} send-keyframe-requests=true "
        f"async-finalize=false"
    )

def _finalize_leg_sidecars(srt_path, ass_path, csv_path, ts_path):
    """Rescale a closed leg's SRT/ASS/CSV to that leg's encoded duration.

    Runs in a short-lived daemon thread. ``splitmuxsink`` finalises the
    ``.ts`` around the time the next fragment opens, so we briefly poll
    for a stable, non-empty file before asking ffprobe for its duration.
    A missing duration leaves the (unscaled, wall-clock-timed) sidecars
    in place rather than corrupting them.
    """
    try:
        duration = None
        deadline = time.monotonic() + 8.0
        last_size = -1
        while time.monotonic() < deadline:
            if ts_path and os.path.exists(ts_path):
                sz = os.path.getsize(ts_path)
                if sz > 0 and sz == last_size:
                    duration = get_video_duration(ts_path)
                    if duration:
                        break
                last_size = sz
            time.sleep(0.5)
        if not duration and ts_path and os.path.exists(ts_path):
            duration = get_video_duration(ts_path)
        if duration:
            if srt_path and os.path.exists(srt_path):
                adjust_srt_timing(srt_path, duration)
            if ass_path and os.path.exists(ass_path):
                adjust_ass_timing(ass_path, duration)
            if csv_path and os.path.exists(csv_path):
                adjust_video_csv_timing(csv_path, duration)
            logger.info("Per-leg sidecars finalised for %s (%.2fs)",
                        os.path.basename(ts_path) if ts_path else "?", duration)
        else:
            logger.warning("Per-leg finalise: no duration for %s, sidecars left unscaled",
                           ts_path)
    except Exception:
        logger.exception("Per-leg sidecar finalise failed")


def _rotate_leg_sidecars(prev_ts_path, new_ts_path):
    """Swap SRT/ASS/CSV to a new leg file, finalising the previous leg's set.

    Called from the ``splitmuxsink`` format-location callback (GStreamer
    streaming thread) when a new leg ``.ts`` opens. Kept cheap: creates
    the new empty sidecars, repoints the globals under ``_sidecar_lock``
    (resetting counters + ``sidecar_epoch`` so the new leg starts at
    00:00), and hands the just-closed set to a background finaliser so
    ffprobe never blocks the streaming thread.
    """
    global current_srt_file_rtsp, current_ass_file
    global current_video_csv_file, current_video_csv_wp
    global srt_subtitle_counter, ass_subtitle_counter, sidecar_epoch

    with _sidecar_lock:
        old_srt = current_srt_file_rtsp
        old_ass = current_ass_file
        old_csv = current_video_csv_file

    new_srt = create_srt_file(new_ts_path)
    new_ass = create_ass_file(new_ts_path)
    new_csv, new_wp = create_video_telemetry_csv(new_ts_path)

    with _sidecar_lock:
        current_srt_file_rtsp = new_srt
        current_ass_file = new_ass
        current_video_csv_file = new_csv
        current_video_csv_wp = new_wp
        srt_subtitle_counter = 0
        ass_subtitle_counter = 0
        sidecar_epoch = datetime.now()

    threading.Thread(
        target=_finalize_leg_sidecars,
        args=(old_srt, old_ass, old_csv, prev_ts_path),
        name="leg-sidecar-finalise", daemon=True,
    ).start()
    log_event("leg_sidecars_rotated", os.path.basename(new_ts_path))


class RecordingSession:
    """One logical recording (one /start ... /stop call).

    Owns a background thread that keeps a GStreamer pipeline alive,
    rebuilding it on RTSP drops or file stalls. Each rebuild produces
    a new on-disk part via ``splitmuxsink`` so we never lose what was
    already written.
    """

    def __init__(self, rtsp_url, out_dir, base_filename, ext,
                 container_fmt, proto, per_leg_sidecars=False,
                 fat_size_cap=False):
        self._rtsp_url = rtsp_url
        self._out_dir = out_dir
        self._base_filename = base_filename  # "video_rtsp_<TS>" or "transect_<TS>"
        self._ext = ext  # ".ts" or ".mp4"
        self._container_fmt = container_fmt
        self._proto = proto
        # When True (transect mode), every fragment after the first gets
        # its own fresh SRT/ASS sidecar named to match, and the previous
        # fragment's sidecars are finalised to that file's duration. When
        # False (manual recording), one sidecar set spans the whole
        # session and is rescaled over the sum of part durations at /stop.
        self.per_leg_sidecars = per_leg_sidecars
        # When True, splitmuxsink will roll a new part at FAT32_MAX_PART_BYTES
        # so a long recording on a vfat USB never trips the FAT 4 GiB cap.
        self._fat_size_cap = fat_size_cap
        # Set by the caller after start() to remember which storage tier
        # this session is currently writing to. Read by the watchdog loop
        # so a USB drive that disappears mid-recording can trigger failover.
        self.on_usb = False
        # Counts fragments splitmuxsink has opened this session; the first
        # already has sidecars created at /start, so rotation only kicks
        # in from the second fragment onward.
        self._fragment_count = 0

        self._stop_event = threading.Event()
        self._thread = None
        self._lock = threading.Lock()

        self._pipeline = None
        self._muxsink = None
        self._current_part = 0
        # Optional label appended to the next fragment filename. The
        # TransectMonitor flips this via :meth:`split_now` to tag each
        # leg's .ts file with its WP index, e.g. ``_wp03``. None means
        # "no extra label", which preserves the historical naming for
        # the manual /start path.
        self._next_label = None
        # MP4 parts are fragmented, one pipeline per file (MP4_FRAGMENT_MS);
        # a split is then a pipeline restart, requested through this flag.
        self._fragmented = container_fmt != "mpegts" and _mp4mux_can_fragment()
        self._split_requested = False
        # Video codec, asked of the stream when the session starts and again
        # after a failed pipeline (the camera may have been reconfigured),
        # never on a planned split.
        self.codec = None
        self._probe_codec = True
        self.restart_count = 0
        self.last_pattern = None
        self.last_exit = None
        # First on-disk part (used by /filesize, sidecar timing, etc.)
        self.first_part_path = None
        # Diagnostic counters surfaced via /status
        self.gst_errors = 0
        self.gst_warnings = 0
        self.file_stalls = 0
        # Counts splitmuxsink ``split-now`` invocations so /status can
        # show how many legs a transect session has rolled.
        self.split_count = 0

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def start(self):
        if self._thread is not None:
            raise RuntimeError("RecordingSession already started")
        _ensure_gst_init()
        self._thread = threading.Thread(
            target=self._watchdog, name="rec-watchdog", daemon=True,
        )
        self._thread.start()

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self, timeout_s=12.0):
        """Request stop; wait for the pipeline thread to finalise."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            if self._thread.is_alive():
                logger.warning("RecordingSession watchdog did not exit in %.1fs", timeout_s)

    def split_now(self, label=None):
        """Roll a fresh fragment immediately, stamping the next file with ``label``.

        Used by :class:`TransectMonitor` at each waypoint boundary so the
        upcoming ``.ts`` file carries the new WP index in its filename
        (e.g. ``transect_<TS>_part03_00000_wp03.ts``). The existing
        ``splitmuxsink`` keeps the RTSP pipeline alive across the split,
        so the only "missing" footage is the few hundred ms the muxer
        spends rotating to the next file at an IDR boundary.

        Safe to call from any thread: ``_next_label`` is set under the
        same lock the format-location callback observes, and the
        ``split-now`` action signal is async (the muxer dispatches it
        to its streaming thread, which then calls back into
        ``_on_format_location``).

        No-op if the pipeline isn't running yet (the very first part
        comes up naturally on PLAYING).
        """
        with self._lock:
            self._next_label = label
            mux = self._muxsink
            if self._fragmented and mux is not None:
                self._split_requested = True
        if mux is None:
            return False
        if self._fragmented:
            # The watchdog ends this pipeline and the next one opens the
            # labelled file (``_on_format_location`` reads the label).
            self.split_count += 1
            log_event("split_now", f"label={label}")
            return True
        try:
            mux.emit("split-now")
            self.split_count += 1
            log_event("split_now", f"label={label}")
            return True
        except Exception:
            logger.exception("splitmuxsink split-now emit failed")
            return False

    # ------------------------------------------------------------------
    # splitmuxsink format-location callback
    # ------------------------------------------------------------------
    def _on_format_location(self, _splitmux, fragment_id):
        """Compose the on-disk path for the next .ts/.mp4 fragment.

        Honours ``self._next_label`` -- set by :meth:`split_now` from the
        transect monitor -- so each leg's file is named with its WP
        index (``..._wp03.ts``). Reads-and-clears the label atomically
        under the same lock ``split_now`` uses, so a second split that
        fires while we're still composing this path can't lose its label.
        """
        with self._lock:
            label = self._next_label
            self._next_label = None
        label_part = f"_{label}" if label else ""
        path = os.path.join(
            self._out_dir,
            f"{self._base_filename}_part{self._current_part:02d}_"
            f"{int(fragment_id):05d}{label_part}{self._ext}",
        )
        prev_path = self.last_pattern
        self.last_pattern = path
        if self.first_part_path is None:
            self.first_part_path = path
        self._fragment_count += 1
        log_event("part_opened", path)
        # Per-leg sidecar rotation (transect only): when a new leg file
        # opens, hand the just-closed file's SRT/ASS to a background
        # finaliser and start fresh sidecars matching the new file. The
        # first fragment is skipped -- its sidecars were created at /start.
        if self.per_leg_sidecars and self._fragment_count > 1:
            try:
                _rotate_leg_sidecars(prev_path, path)
            except Exception:
                logger.exception("per-leg sidecar rotation failed")
        return path

    # ------------------------------------------------------------------
    # Pipeline build / run
    # ------------------------------------------------------------------
    def _resolve_codec(self):
        if self._probe_codec:
            self._probe_codec = False
            found = _probe_rtsp_codec(self._rtsp_url)
            if found:
                if found != self.codec:
                    log_event("video_codec", f"{found} part={self._current_part}")
                self.codec = found
            elif self.codec is None:
                self.codec = DEFAULT_VIDEO_CODEC
                log_event("video_codec", f"{self.codec} (default; probe failed)")
        return self.codec or DEFAULT_VIDEO_CODEC

    def _build_pipeline(self):
        desc = _build_pipeline_description(
            self._rtsp_url, self._container_fmt, self._proto,
            max_size_bytes=(FAT32_MAX_PART_BYTES if self._fat_size_cap else 0),
            fragmented_mp4=self._fragmented, codec=self._resolve_codec(),
        )
        logger.info("RECORD building pipeline part=%d: %s",
                    self._current_part, desc)
        pipeline = Gst.parse_launch(desc)
        if not isinstance(pipeline, Gst.Pipeline):
            raise RuntimeError("Gst.parse_launch returned non-pipeline")
        muxsink = pipeline.get_by_name("muxsink")
        if muxsink is None:
            raise RuntimeError("muxer 'muxsink' not found in pipeline")
        src = pipeline.get_by_name("src")
        if src is not None:
            src.connect("select-stream", _rtsp_select_video)
        if self._fragmented:
            fsink = pipeline.get_by_name("fsink")
            if fsink is None:
                raise RuntimeError("filesink 'fsink' not found in pipeline")
            fsink.set_property("location", self._on_format_location(None, 0))
        else:
            muxsink.connect("format-location", self._on_format_location)
        with self._lock:
            self._pipeline = pipeline
            self._muxsink = muxsink
        return pipeline

    def _run_one(self):
        """Run one pipeline instance until stop / ERROR / EOS / stall.

        Returns ``(exit_reason, runtime_s)``.
        """
        t0 = time.monotonic()
        try:
            pipeline = self._build_pipeline()
        except Exception as e:
            logger.exception("RECORD pipeline build failed")
            log_event("pipeline_build_failed", str(e))
            return "build_failed", time.monotonic() - t0

        bus = pipeline.get_bus()
        ret = pipeline.set_state(Gst.State.PLAYING)
        if ret == Gst.StateChangeReturn.FAILURE:
            logger.warning("RECORD set_state(PLAYING) returned FAILURE")
            log_event("set_state_failure", f"part={self._current_part}")
            self._teardown_pipeline()
            return "set_state_failure", time.monotonic() - t0

        exit_reason = "unknown"
        last_size_check_t = time.monotonic()
        last_size = 0
        stall_polls = 0
        try:
            while not self._stop_event.is_set():
                if self._split_requested:
                    with self._lock:
                        self._split_requested = False
                    exit_reason = "split"
                    break
                msg = bus.timed_pop_filtered(
                    0, Gst.MessageType.ERROR | Gst.MessageType.EOS
                    | Gst.MessageType.WARNING,
                )
                if msg is not None:
                    if msg.type == Gst.MessageType.ERROR:
                        err, dbg = msg.parse_error()
                        self.gst_errors += 1
                        logger.warning("gst[part=%d] error: %s (%s)",
                                       self._current_part, err.message, dbg)
                        log_event("gst_error", f"{err.message} | {dbg}")
                        exit_reason = f"error:{err.message}"
                        # A full disk otherwise looks like any other sink
                        # error, and the watchdog would rebuild the pipeline
                        # against the same full drive forever. Flag it so the
                        # health watcher moves us to local storage instead.
                        if _gst_error_is_no_space(err):
                            _raise_usb_space_alarm("gstreamer sink")
                        break
                    if msg.type == Gst.MessageType.EOS:
                        logger.info("gst[part=%d] unexpected EOS", self._current_part)
                        log_event("unexpected_eos", f"part={self._current_part}")
                        exit_reason = "unexpected_eos"
                        break
                    if msg.type == Gst.MessageType.WARNING:
                        warn, dbg = msg.parse_warning()
                        self.gst_warnings += 1
                        logger.warning("gst[part=%d] warning: %s (%s)",
                                       self._current_part, warn.message, dbg)
                        log_event("gst_warning", f"{warn.message} | {dbg}")

                # File-stall poll (every 5 s).
                now = time.monotonic()
                if now - last_size_check_t >= 5.0:
                    last_size_check_t = now
                    cur_path = self.last_pattern
                    if cur_path and os.path.exists(cur_path):
                        cur_size = os.path.getsize(cur_path)
                        if (self._fragmented and self._fat_size_cap
                                and cur_size >= FAT32_MAX_PART_BYTES):
                            exit_reason = "split"         # FAT32 4 GiB cap
                            break
                        if last_size > 0 and cur_size == last_size:
                            stall_polls += 1
                            self.file_stalls += 1
                            log_event("file_stall",
                                      f"part={self._current_part} no growth for "
                                      f"{stall_polls} polls ({cur_size} bytes)")
                            if stall_polls >= _STALL_POLLS_BEFORE_RESTART:
                                logger.warning(
                                    "RECORD part=%d stall threshold hit; restarting",
                                    self._current_part,
                                )
                                exit_reason = "file_stall"
                                break
                        else:
                            stall_polls = 0
                        last_size = cur_size

                time.sleep(0.1)

            # Clean stop requested by /stop.
            if self._stop_event.is_set() and exit_reason == "unknown":
                logger.info("RECORD part=%d stopping (user); sending EOS",
                            self._current_part)
                exit_reason = self._send_eos_with_timeout(pipeline, bus)
        finally:
            self._teardown_pipeline()

        return exit_reason, time.monotonic() - t0

    def _send_eos_with_timeout(self, pipeline, bus):
        """Send EOS in a worker thread and wait, falling back to NULL.

        On a live ``rtspsrc protocols=udp`` pipeline the
        ``send_event(EOS)`` call has been observed to block for many
        minutes, starving the rest of the process. Run it in a thread
        and bound it with a wall-clock timeout so we always reach the
        ``set_state(NULL)`` in :meth:`_teardown_pipeline`.
        """
        done = threading.Event()

        def _send():
            try:
                pipeline.send_event(Gst.Event.new_eos())
            except Exception:
                logger.exception("RECORD send_event(EOS) raised")
            finally:
                done.set()

        threading.Thread(target=_send, daemon=True).start()
        if not done.wait(timeout=_STOP_EOS_TIMEOUT_S):
            logger.warning(
                "RECORD part=%d send_event(EOS) blocked > %.1fs; forcing NULL",
                self._current_part, _STOP_EOS_TIMEOUT_S,
            )
            return "stopped_forced_send"

        deadline = time.monotonic() + _STOP_EOS_TIMEOUT_S
        while time.monotonic() < deadline:
            msg = bus.timed_pop_filtered(
                0, Gst.MessageType.ERROR | Gst.MessageType.EOS,
            )
            if msg is not None and msg.type in (
                Gst.MessageType.EOS, Gst.MessageType.ERROR,
            ):
                return "stopped_clean"
            time.sleep(0.05)
        logger.warning("RECORD part=%d EOS not observed within %.1fs",
                       self._current_part, _STOP_EOS_TIMEOUT_S)
        return "stopped_forced"

    def _teardown_pipeline(self):
        """NULL-state the pipeline in a worker thread with a timeout.

        ``set_state(NULL)`` can block on a misbehaving rtspsrc; bound
        it so the watchdog can always make forward progress.
        """
        with self._lock:
            pipeline = self._pipeline
            self._pipeline = None
            self._muxsink = None
        if pipeline is None:
            return
        done = threading.Event()

        def _null():
            try:
                pipeline.set_state(Gst.State.NULL)
            except Exception:
                logger.exception("RECORD set_state(NULL) raised")
            finally:
                done.set()

        threading.Thread(target=_null, daemon=True).start()
        if not done.wait(timeout=10.0):
            logger.error(
                "RECORD set_state(NULL) blocked > 10s; abandoning pipeline reference",
            )

    # ------------------------------------------------------------------
    # Watchdog loop
    # ------------------------------------------------------------------
    def _watchdog(self):
        backoff = _RESTART_BACKOFF_S
        while not self._stop_event.is_set():
            try:
                exit_reason, runtime_s = self._run_one()
            except Exception as e:
                logger.exception("RECORD pipeline run raised")
                exit_reason, runtime_s = f"exception:{e}", 0.0
            self.last_exit = {
                "part": self._current_part,
                "reason": exit_reason,
                "runtime_s": round(runtime_s, 2),
                "pattern": self.last_pattern,
            }
            if self._stop_event.is_set():
                logger.info(
                    "RECORD pipeline part=%d exited reason=%s runtime=%.1fs (user stop)",
                    self._current_part, exit_reason, runtime_s,
                )
                log_event("recording_stopped",
                          f"part={self._current_part} reason={exit_reason}")
                break
            if exit_reason == "split":
                # A planned new part (fragmented MP4): not a failure, no backoff.
                log_event("part_split", f"part={self._current_part}")
                self._current_part += 1
                continue
            logger.warning(
                "RECORD pipeline part=%d exited reason=%s runtime=%.1fs - restarting",
                self._current_part, exit_reason, runtime_s,
            )
            log_event("watchdog_restart",
                      f"part={self._current_part} reason={exit_reason} "
                      f"runtime_s={runtime_s:.1f}")
            self.restart_count += 1
            self._probe_codec = True
            if runtime_s >= _MIN_GOOD_RUNTIME_S:
                backoff = _RESTART_BACKOFF_S
            else:
                backoff = min(_MAX_BACKOFF_S, backoff * 1.5)
            if self._stop_event.wait(timeout=backoff):
                break
            self._current_part += 1
        logger.info("RECORD watchdog exiting; total parts=%d, restarts=%d",
                    self._current_part + 1, self.restart_count)

# ---------------------------------------------------------------------------
# Timelapse mode: 2 Hz HTTP snapshot loop.
#
# Uses the camera's built-in snapshot CGI (default
# http://192.168.2.10/cgi-bin/onesnap.cgi -- same path the doris
# tony-video branch hits) so we don't have to share the camera's
# single RTSP session with the recorder. Mode is mutually exclusive
# with video; the operator picks one mode at /start time.
# ---------------------------------------------------------------------------

_TIMELAPSE_PERIOD_S = 0.5  # 2 Hz
_TIMELAPSE_HTTP_TIMEOUT_S = 1.5

# New columns are appended rather than slotted in beside related ones so
# readers that index this CSV positionally keep working against surveys
# recorded before those columns existed.
#
# ``altitude_m`` is the tow vehicle's GPS altitude above MSL.
# ``towfish_altitude_m`` is the towfish height above the seabed -- the
# value written to EXIF GPSAltitude -- and ``sonar_bottom_depth_m`` plus
# ``depth_m`` are the two measurements it was derived from, kept so any
# altitude can be audited (or recomputed with a corrected offset)
# afterwards. ``tow_delay_s`` records how far back the sounding was
# replayed to line the two instruments up over the same ground.
_TIMELAPSE_CSV_HEADER = [
    'timestamp', 'seq', 'filename', 'source_tag', 'wp', 'frame', 'size_bytes',
    'lat', 'lon', 'altitude_m', 'towfish_heading_deg',
    'towfish_roll_deg', 'towfish_pitch_deg',
    'depth_m', 'temperature_c', 'camera_tilt_deg',
    'snap_ms', 'telem_ms', 'sync_skew_ms', 'towfish_altitude_m',
    'camera_mount_pitch_body_deg', 'sonar_bottom_depth_m', 'tow_delay_s',
    'camera_zoom_pct',
    # Surf-track loop side of the frame. See ``_VIDEO_CSV_HEADER`` for
    # what each column means; the two sidecars share the same schema.
    'surf_state', 'surf_target_altitude_m',
    'surf_commanded_depth_m', 'surf_error_m',
]


def _survey_day_subfolder():
    """One folder per survey day: ``survey_YYYYMMDD`` (local date).

    All timelapse/transect image captures for the day land here, so the
    photogrammetry workflow gets a single folder of uniquely-named,
    chronologically-sortable JPEGs instead of nested per-leg subfolders.
    """
    return f"survey_{datetime.now():%Y%m%d}"


def _make_source_tag(prefix):
    """Short per-session tag: ``tr``/``tl`` + ``HHMMSS`` of session start.

    Embedded in every filename so frames from different capture runs on
    the same day never collide and stay attributable to their session.
    """
    return f"{prefix}{datetime.now():%H%M%S}"


# ``telemetry.csv`` is the first part; a USB failover (or any restart that
# lands in an empty folder on the other disk) increments to telemetry_2.csv
# so copying USB + SD into one survey folder cannot clobber either file.
_TELEMETRY_CSV_RE = re.compile(r'^telemetry(?:_(\d+))?\.csv$', re.IGNORECASE)


def _telemetry_csv_index(name):
    """Part number for a survey telemetry filename, or None if not one.

    ``telemetry.csv`` is part 1; ``telemetry_2.csv`` is part 2.
    """
    m = _TELEMETRY_CSV_RE.match(name)
    if not m:
        return None
    return int(m.group(1)) if m.group(1) else 1


def _telemetry_csv_name(index):
    if index <= 1:
        return "telemetry.csv"
    return f"telemetry_{index}.csv"


def _max_telemetry_csv_index(folder):
    mx = 0
    try:
        for name in os.listdir(folder):
            idx = _telemetry_csv_index(name)
            if idx is not None:
                mx = max(mx, idx)
    except FileNotFoundError:
        pass
    except Exception:
        logger.exception("telemetry CSV scan failed: %s", folder)
    return mx


def _survey_sibling_dirs(out_dir):
    """Yield the same survey_* folder on every storage tier.

    USB failover writes into an empty SD copy of ``survey_YYYYMMDD``.
    Callers that need the day's existing files (CSV parts, JPEG seq)
    have to look at the USB folder too, not just the new target.
    """
    survey = os.path.basename(out_dir.rstrip(os.sep))
    seen = set()
    candidates = [out_dir]
    try:
        for _label, root in _recording_roots():
            candidates.append(os.path.join(root, survey))
    except Exception:
        pass
    for path in candidates:
        try:
            real = os.path.realpath(path)
        except OSError:
            real = path
        if real in seen:
            continue
        seen.add(real)
        yield path


def _resolve_survey_csv_path(out_dir, new_csv_part=False):
    """Pick ``telemetry.csv`` or the next ``telemetry_N.csv`` for ``out_dir``.

    Same-storage restarts append to the highest part already in this
    folder. A failover lands in an empty folder, so we also look at the
    matching survey_* folder on the other storage tier. ``new_csv_part``
    is set by the failover path so a yanked USB stick (unmounted, so
    invisible) still increments rather than writing a second
    ``telemetry.csv``.
    """
    local_max = _max_telemetry_csv_index(out_dir)
    if local_max > 0:
        return os.path.join(out_dir, _telemetry_csv_name(local_max))

    other_max = 0
    for path in _survey_sibling_dirs(out_dir):
        other_max = max(other_max, _max_telemetry_csv_index(path))
    nxt = max(other_max, 1 if new_csv_part else 0) + 1
    return os.path.join(out_dir, _telemetry_csv_name(nxt))


class TimelapseSession:
    """Background thread that GETs JPEGs from the camera's snap CGI.

    Single-folder survey layout (see ``SURVEY_IMAGE_NAMING.md``): every
    frame lands directly in ``out_dir`` (the ``survey_YYYYMMDD`` day
    folder) with a globally-unique, chronologically-sortable name:

      * Transect (``per_leg=True``):
        ``{seq:06d}_{source_tag}_{wp}_{frame:05d}.jpg``
      * Manual timelapse (``per_leg=False``):
        ``{seq:06d}_{source_tag}_{frame:05d}.jpg``

    ``seq`` is a global counter across the whole survey day (continued
    from any images already in the folder *or* the same survey_* folder
    on the other storage tier, so a USB failover onto an empty SD card
    keeps climbing). ``frame`` is per-waypoint (or per-session) and
    resets on each :meth:`set_leg`. One ``telemetry.csv`` in the day
    folder gets a row per frame, keyed by the final filename; a failover
    onto the other disk increments to ``telemetry_2.csv`` so the two
    files can be copied together without colliding. For ``per_leg`` the
    loop captures nothing until the monitor calls :meth:`set_leg`.
    """

    @staticmethod
    def _scan_max_seq(folder):
        """Highest existing ``NNNNNN_`` filename prefix for this survey day.

        Looks at ``folder`` and the same survey_* name on the other
        storage tier, so a USB failover onto an empty SD card continues
        the day's sequence instead of restarting at 000001.
        """
        mx = 0
        for path in _survey_sibling_dirs(folder):
            try:
                for name in os.listdir(path):
                    if (name.endswith('.jpg') and len(name) >= 6
                            and name[:6].isdigit()):
                        mx = max(mx, int(name[:6]))
            except FileNotFoundError:
                pass
            except Exception:
                logger.exception("TIMELAPSE seq scan failed: %s", path)
        return mx

    def __init__(self, snap_url, out_dir, per_leg=False, source_tag=None,
                 new_csv_part=False):
        self._snap_url = snap_url
        self._survey_dir = out_dir
        self._csv_path = _resolve_survey_csv_path(
            out_dir, new_csv_part=new_csv_part,
        )
        self._per_leg = per_leg
        # Fallback tag if a caller forgets one, so filenames stay valid.
        self.source_tag = source_tag or _make_source_tag("tl")
        self._stop_event = threading.Event()
        self._thread = None
        self.start_time = None
        self.snap_count = 0          # frames this session
        self.miss_count = 0
        self.bytes_written = 0       # cumulative JPEG bytes this session
        self.last_snap_size_bytes = 0
        self.last_snap_path = None
        self.last_snap_at = None
        # Overwritten by whoever resolved the recording directory. Defaulted
        # here so the capture loop can always test it: it is read on the
        # ENOSPC path, which is exactly when we can least afford an
        # AttributeError from a caller that forgot to set it.
        self.on_usb = False
        # Wall-clock gap (ms) between the most recent snap finishing
        # and its parallel telemetry fetch finishing. Surfaces the
        # tightness of snap/GPS sync on /status so a field operator
        # can spot mavlink2rest going slow without scraping the CSV.
        self.last_sync_skew_ms = -1.0

        self._leg_lock = threading.Lock()
        # Global day sequence (seeded from the folder in start()), the
        # current waypoint label, and the per-waypoint frame counter.
        self._global_seq = 0
        # Manual timelapse has no waypoint and is ready immediately;
        # transect waits for the first set_leg() before capturing.
        self._wp_label = None
        self._frame = 0
        self.leg_count = 0

    def _write_csv_header(self, csv_path):
        try:
            with open(csv_path, 'w', newline='') as f:
                csv.writer(f).writerow(_TIMELAPSE_CSV_HEADER)
        except Exception:
            logger.exception("TIMELAPSE failed to write CSV header: %s", csv_path)

    def start(self):
        if self._thread is not None:
            raise RuntimeError("TimelapseSession already started")
        os.makedirs(self._survey_dir, exist_ok=True)
        # Continue the day's global sequence from whatever's already on
        # disk in the survey folder.
        self._global_seq = self._scan_max_seq(self._survey_dir)
        # Append to the part already in this folder; write a header only
        # when creating a new telemetry_N.csv (typical USB failover).
        if not os.path.exists(self._csv_path):
            self._write_csv_header(self._csv_path)
        logger.info("TIMELAPSE telemetry CSV: %s (seq start %d)",
                    self._csv_path, self._global_seq)
        self.start_time = datetime.now()
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._loop, name="timelapse-loop", daemon=True,
        )
        self._thread.start()

    def set_leg(self, label):
        """Begin a new waypoint leg (per_leg only) within the same folder.

        Only flips the current waypoint label and resets the per-waypoint
        ``frame`` counter -- no new subfolder, no new CSV. The global day
        sequence keeps climbing. Safe to call from the monitor thread
        while the capture loop runs.
        """
        if not self._per_leg:
            return None
        with self._leg_lock:
            self._wp_label = label
            self._frame = 0
            self.leg_count += 1
        return self._survey_dir

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self, timeout_s=5.0):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)

    def _fetch_jpeg(self):
        try:
            resp = requests.get(self._snap_url, timeout=_TIMELAPSE_HTTP_TIMEOUT_S)
        except Exception as e:
            return None, f"http_error: {e}"
        if resp.status_code != 200:
            return None, f"http_status_{resp.status_code}"
        ctype = resp.headers.get("content-type", "")
        if not ctype.startswith("image"):
            return None, f"unexpected_content_type: {ctype!r}"
        body = resp.content
        if not body or not body.startswith(b"\xff\xd8"):
            return None, "not_jpeg_magic"
        return body, "ok"

    def _fetch_telemetry_block(self):
        """Read the full telemetry block in one shot.

        Called from a worker thread that runs in parallel with
        ``_fetch_jpeg`` so the GPS / heading / altitude samples share the
        same wall-clock window as the camera shutter (the snap CGI takes
        ~200 ms, each mavlink2rest GET ~10-300 ms; in parallel they
        overlap). The sampling itself lives at module scope so the video
        sidecar writer records an identical field set.
        """
        return fetch_telemetry_block()

    def _loop(self):
        next_fire = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            if now < next_fire:
                if self._stop_event.wait(timeout=next_fire - now):
                    break
            next_fire = max(next_fire + _TIMELAPSE_PERIOD_S, time.monotonic())

            # Per-leg mode: until the monitor sets the first waypoint
            # there's nothing to tag frames with, so idle without burning
            # the snap budget.
            with self._leg_lock:
                leg_ready = self._wp_label is not None
            if self._per_leg and not leg_ready:
                continue

            # ---- Synchronised capture ------------------------------
            # Stamp wall-clock ONCE, then fire JPEG + telemetry in
            # parallel so the GPS sample is taken in the same wall-
            # clock window as the camera shutter. Without this the
            # mavlink2rest GETs add 200-500 ms of skew on top of the
            # camera's own ~200 ms snap latency, which at typical tow
            # speeds (1-2 m/s) is already 0.2-1 m of position error.
            ts_local = datetime.now()
            ts_utc = datetime.now(tz=timezone.utc)
            t_start = time.monotonic()

            telem_holder = {'data': None, 'done_at': None}

            def _telem_worker():
                telem_holder['data'] = self._fetch_telemetry_block()
                telem_holder['done_at'] = time.monotonic()

            telem_thread = threading.Thread(
                target=_telem_worker, name="tl-telem", daemon=True,
            )
            telem_thread.start()

            jpeg, reason = self._fetch_jpeg()
            snap_done_at = time.monotonic()

            # Allow the telemetry fetch up to one full snap period
            # past the JPEG response before we give up. In the typical
            # case both finish within ~300 ms of each other so this
            # join returns immediately.
            telem_thread.join(timeout=_TIMELAPSE_PERIOD_S)
            telemetry = telem_holder['data']
            telem_done_at = telem_holder['done_at']

            snap_ms = round((snap_done_at - t_start) * 1000, 1)
            telem_ms = (telemetry or {}).get('fetch_ms', -1.0)
            sync_skew_ms = (
                round(abs(snap_done_at - telem_done_at) * 1000, 1)
                if telem_done_at is not None else -1.0
            )

            if jpeg is None:
                self.miss_count += 1
                logger.warning(
                    "TIMELAPSE snap miss (%s) snap_ms=%.1f telem_ms=%.1f",
                    reason, snap_ms, telem_ms,
                )
                continue

            if telemetry is None:
                logger.warning(
                    "TIMELAPSE telemetry timed out (snap_ms=%.1f, "
                    "limit=%.0f ms); EXIF will lack GPS this frame",
                    snap_ms, _TIMELAPSE_PERIOD_S * 1000,
                )
                bb_lat = bb_lon = bb_alt = None
                gps_lat = gps_lon = None
                heading = None
                roll = None
                pitch = None
                tow_alt = None
                depth = None
                temp = None
                tilt = None
                mount_pitch = None
                sonar_depth = None
                tow_delay_s = None
                zoom_frac = None
                surf_state = None
                surf_target = None
                surf_command = None
                surf_error = None
            else:
                bb_lat = telemetry['bb_lat']
                bb_lon = telemetry['bb_lon']
                bb_alt = telemetry['bb_alt']
                gps_lat = telemetry['gps_lat']
                gps_lon = telemetry['gps_lon']
                heading = telemetry['heading']
                roll = telemetry.get('roll')
                pitch = telemetry.get('pitch')
                tow_alt = telemetry['tow_alt']
                depth = telemetry['depth']
                temp = telemetry['temp']
                tilt = telemetry['tilt']
                mount_pitch = telemetry.get('mount_pitch')
                sonar_depth = telemetry.get('sonar_depth')
                tow_delay_s = telemetry.get('tow_delay_s')
                zoom_frac = telemetry.get('zoom_frac')
                surf_state = telemetry.get('surf_state')
                surf_target = telemetry.get('surf_target_altitude_m')
                surf_command = telemetry.get('surf_commanded_depth_m')
                surf_error = telemetry.get('surf_error_m')
            xy_acc, z_acc = photogrammetry_meta.reference_accuracy_m(
                tow_offset_m, tow_alt)
            if tow_position_mode == "model":
                modelled_acc = _towfish_position.uncertainty_m()
                if modelled_acc is not None:
                    xy_acc = modelled_acc

            # Embed GPS+heading+tilt+timestamp into EXIF and the camera
            # orientation into Pix4D-namespace XMP before writing, so the
            # on-disk JPEG is self-describing (geotagged in any standard
            # map / photo viewer, and orientable by Metashape/Pix4D/WebODM).
            # Shared with extract_geotagged_frames.py so video-derived
            # frames carry an identical tag set. Failure is non-fatal:
            # the raw JPEG and the CSV row still get written.
            jpeg = photogrammetry_meta.embed_metadata(
                jpeg, gps_lat, gps_lon, tow_alt, heading, ts_local, ts_utc,
                tilt_deg=tilt, depth_m=depth, temp_c=temp,
                roll_deg=roll, pitch_deg=pitch,
                mount_pitch_deg=mount_pitch, sonar_depth_m=sonar_depth,
                xy_accuracy_m=xy_acc, z_accuracy_m=z_acc,
                zoom_frac=zoom_frac,
            )

            # Claim the global day sequence + per-waypoint frame number
            # atomically so a concurrent set_leg() can't reuse a frame
            # index or straddle a leg boundary.
            with self._leg_lock:
                wp = self._wp_label
                if self._per_leg and wp is None:
                    self.miss_count += 1
                    continue
                self._global_seq += 1
                seq = self._global_seq
                self._frame += 1
                frame = self._frame
            self.snap_count += 1
            if wp:
                filename = f"{seq:06d}_{self.source_tag}_{wp}_{frame:05d}.jpg"
            else:
                filename = f"{seq:06d}_{self.source_tag}_{frame:05d}.jpg"
            path = os.path.join(self._survey_dir, filename)
            csv_path = self._csv_path
            try:
                with open(path, 'wb') as f:
                    f.write(jpeg)
            except OSError as e:
                # A frame that ran out of room part-way through leaves a
                # truncated JPEG behind. Drop it rather than leave a corrupt
                # image in the survey folder for the photogrammetry run to
                # trip over; the CSV row is skipped below with it.
                if e.errno == errno.ENOSPC:
                    logger.error("TIMELAPSE out of space writing %s", path)
                    try:
                        os.unlink(path)
                    except OSError:
                        pass
                    if self.on_usb:
                        _raise_usb_space_alarm("timelapse frame")
                else:
                    logger.exception("TIMELAPSE write failed: %s", path)
                self.miss_count += 1
                continue
            except Exception:
                logger.exception("TIMELAPSE write failed: %s", path)
                self.miss_count += 1
                continue
            self.bytes_written += len(jpeg)
            self.last_snap_path = path
            self.last_snap_size_bytes = len(jpeg)
            self.last_snap_at = ts_local
            self.last_sync_skew_ms = sync_skew_ms

            # CSV sidecar keeps its historical schema and adds three
            # timing columns at the end so you can audit per-frame
            # snap-vs-telemetry sync after the fact:
            #   altitude_m    = BlueBoat GPS altitude above MSL (bb_alt)
            #   depth_m       = towfish depth (positive)
            #   snap_ms       = JPEG HTTP round-trip
            #   telem_ms      = parallel mavlink2rest round-trip
            #   sync_skew_ms  = wall-clock gap between snap done /
            #                   telemetry done (small = tight sync)
            try:
                with open(csv_path, 'a', newline='') as f:
                    w = csv.writer(f)
                    w.writerow([
                        ts_local.strftime('%Y-%m-%d %H:%M:%S.%f')[:-3],
                        seq, filename, self.source_tag, wp or "", frame,
                        len(jpeg),
                        f"{gps_lat:.6f}" if gps_lat is not None else "",
                        f"{gps_lon:.6f}" if gps_lon is not None else "",
                        f"{bb_alt:.2f}" if bb_alt is not None else "",
                        f"{heading:.1f}" if heading is not None else "",
                        f"{roll:.1f}" if roll is not None else "",
                        f"{pitch:.1f}" if pitch is not None else "",
                        f"{depth:.2f}" if depth is not None else "",
                        f"{temp:.2f}" if temp is not None else "",
                        f"{tilt:.1f}" if tilt is not None else "",
                        f"{snap_ms:.1f}",
                        f"{telem_ms:.1f}" if telem_ms >= 0 else "",
                        f"{sync_skew_ms:.1f}" if sync_skew_ms >= 0 else "",
                        f"{tow_alt:.2f}" if tow_alt is not None else "",
                        f"{mount_pitch:.1f}" if mount_pitch is not None else "",
                        f"{sonar_depth:.2f}" if sonar_depth is not None else "",
                        f"{tow_delay_s:.1f}" if tow_delay_s is not None else "",
                        f"{zoom_frac * 100.0:.1f}" if zoom_frac is not None else "",
                        surf_state or "",
                        f"{surf_target:.2f}" if surf_target is not None else "",
                        f"{surf_command:.2f}" if surf_command is not None else "",
                        f"{surf_error:.2f}" if surf_error is not None else "",
                    ])
            except Exception:
                logger.exception("TIMELAPSE CSV write failed")
        logger.info("TIMELAPSE loop exiting (snaps=%d, misses=%d)",
                    self.snap_count, self.miss_count)

# ---------------------------------------------------------------------------
# Flask routes
# ---------------------------------------------------------------------------

@app.route('/')
def index():
    return app.send_static_file('index.html')

@app.route('/register_service')
def register_service():
    return '''
    {
        "name": "SubReels: TowFish",
        "description": "Towed-body video survey: RTSP recording, geotagged 2 Hz stills, and mission-triggered transect capture",
        "icon": "mdi-fish",
        "company": "Blue Robotics",
        "version": "0.99",
        "webpage": "https://github.com/vshie/SubReels_TowFish",
        "api": "https://github.com/bluerobotics/BlueOS-docker",
        "extras": {"cockpit": "/cockpit_extras.json"}
    }
    '''


@app.route('/cockpit_extras.json')
def cockpit_extras():
    """Offer the widget to a Cockpit connected to this vehicle.

    The widget fetches root paths (``/status``, ``/config``), so it must
    load from this service's own port rather than through BlueOS's
    ``/extensionv2/`` proxy. Cockpit used ``vehicle:5423`` to reach this
    file, so ``request.host_url`` is an address it can also iframe.
    Cockpit's page is served from port 80, which makes this fetch
    cross-origin, hence the CORS header.
    """
    base = request.host_url.rstrip('/')
    resp = jsonify({
        "targetCockpitApiVersion": "1.0.0",
        "targetSystem": "Cockpit",
        "widgets": [{
            "name": "SubReels TowFish",
            "iframeUrl": f"{base}/widget",
            "iconUrl": f"{base}/static/logo.png",
        }],
    })
    resp.headers['Access-Control-Allow-Origin'] = '*'
    return resp

@app.route('/config', methods=['GET', 'POST'])
def config():
    global tow_vehicle_ip, container_format, stream_protocol, snapshot_url
    global transect_capture_type, storage_preference, awb_loop_enabled
    global tow_offset_m, tow_heading_source, altitude_offset_m
    global tow_position_mode, transect_spacing_m
    global jog_up_pwm, jog_down_pwm
    global surf_target_altitude_m, surf_deadband_m, surf_full_scale_error_m
    global surf_max_depth_m, tether_length_m, autopilot_position_feed
    global delphis_port, delphis_peer, delphis_rate_hz, water_salinity_psu
    global boat_modem_depth_m
    global optics_default, optics_presets

    if request.method == 'POST':
        # The AWB-loop toggle is safe to change while a mode is active
        # (it only affects a 2-min background HTTP timer). The jog/surf
        # tuning knobs are equally safe: they only shape the RC3 override
        # the operator or the surf-track loop is *about* to write, they
        # do not touch the recorder or the transect state machine. So a
        # config touch made up entirely of those keys skips the
        # mode-idle guard, and the widget can save the jog PWMs from the
        # VEHICLE tab while a survey is in progress.
        data = request.get_json(silent=True) or {}
        _live_editable_keys = {
            "awb_loop_enabled",
            # Only gates the GPS_INPUT sender; safe mid-survey.
            "autopilot_position_feed",
            # Acoustic ranging settings only shape what the ranger logs.
            "delphis_port", "delphis_peer", "delphis_rate_hz",
            "water_salinity_psu", "boat_modem_depth_m",
            "jog_up_pwm",
            "jog_down_pwm",
            "surf_target_altitude_m",
            "surf_deadband_m",
            "surf_full_scale_error_m",
            "surf_max_depth_m",
            "tether_length_m",
            # Optics presets are just persisted numbers -- saving a chip
            # or overwriting the boot default has no effect on the running
            # recorder, so they can be updated mid-survey.
            "optics_default",
            "optics_presets",
        }
        touches_only_live_editable = (
            bool(data) and set(data.keys()) <= _live_editable_keys
        )
        if not touches_only_live_editable:
            if mode != MODE_IDLE:
                return jsonify({"success": False,
                                "message": f"Cannot change config while {mode} active"}), 400
            # The transect monitor owns the recorder even while sitting in
            # its "waiting" state, so block capture-type changes then too.
            if _transect_monitor is not None and _transect_monitor.state != "disabled":
                return jsonify({"success": False,
                                "message": "Cannot change config while transect monitor is enabled"}), 400

        changed = False

        new_ip = data.get('tow_vehicle_ip', '').strip()
        if new_ip:
            tow_vehicle_ip = new_ip
            changed = True
            _invalidate_boat_ids()

        new_capture = data.get('transect_capture_type')
        if new_capture is not None:
            new_capture = str(new_capture).strip().lower()
            if new_capture not in VALID_TRANSECT_CAPTURE_TYPES:
                return jsonify({"success": False,
                                "message": f"transect_capture_type must be one of {VALID_TRANSECT_CAPTURE_TYPES}"}), 400
            transect_capture_type = new_capture
            changed = True

        new_awb = data.get('awb_loop_enabled')
        if new_awb is not None:
            new_awb_bool = bool(new_awb) if isinstance(new_awb, bool) else str(new_awb).lower() in ("1", "true", "yes", "on")
            if new_awb_bool != awb_loop_enabled:
                awb_loop_enabled = new_awb_bool
                changed = True
                _apply_awb_loop_state_change()

        delphis_keys = ("delphis_port", "delphis_peer", "delphis_rate_hz",
                        "water_salinity_psu", "boat_modem_depth_m")
        if any(k in data for k in delphis_keys):
            current = {"delphis_port": delphis_port, "delphis_peer": delphis_peer,
                       "delphis_rate_hz": delphis_rate_hz,
                       "water_salinity_psu": water_salinity_psu,
                       "boat_modem_depth_m": boat_modem_depth_m}
            current.update({k: data[k] for k in delphis_keys if k in data})
            clean = _sanitize_delphis_config(current)
            delphis_port = clean["delphis_port"]
            delphis_peer = clean["delphis_peer"]
            delphis_rate_hz = clean["delphis_rate_hz"]
            water_salinity_psu = clean["water_salinity_psu"]
            boat_modem_depth_m = clean["boat_modem_depth_m"]
            changed = True

        new_feed = data.get('autopilot_position_feed')
        if new_feed is not None:
            new_feed_bool = (new_feed if isinstance(new_feed, bool)
                             else str(new_feed).lower() in ("1", "true", "yes", "on"))
            if new_feed_bool != autopilot_position_feed:
                autopilot_position_feed = new_feed_bool
                changed = True

        new_fmt = data.get('container_format', '').strip().lower()
        if new_fmt:
            if new_fmt not in VALID_CONTAINER_FORMATS:
                return jsonify({"success": False,
                                "message": f"container_format must be one of {VALID_CONTAINER_FORMATS}"}), 400
            container_format = new_fmt
            changed = True

        new_proto = data.get('stream_protocol', '').strip().lower()
        if new_proto:
            if new_proto not in VALID_STREAM_PROTOCOLS:
                return jsonify({"success": False,
                                "message": f"stream_protocol must be one of {VALID_STREAM_PROTOCOLS}"}), 400
            stream_protocol = new_proto
            changed = True

        new_snap = data.get('snapshot_url')
        if new_snap is not None:
            new_snap = str(new_snap).strip()
            if not new_snap.startswith(('http://', 'https://')):
                return jsonify({"success": False,
                                "message": "snapshot_url must start with http:// or https://"}), 400
            snapshot_url = new_snap
            changed = True

        new_storage = data.get('storage_preference')
        if new_storage is not None:
            new_storage = str(new_storage).strip().lower()
            if new_storage not in VALID_STORAGE_PREFERENCES:
                return jsonify({"success": False,
                                "message": f"storage_preference must be one of {VALID_STORAGE_PREFERENCES}"}), 400
            storage_preference = new_storage
            changed = True

        new_offset = data.get('tow_offset_m')
        if new_offset is not None:
            try:
                offset_val = float(new_offset)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "tow_offset_m must be a number"}), 400
            if not (TOW_OFFSET_MIN_M <= offset_val <= TOW_OFFSET_MAX_M):
                return jsonify({"success": False,
                                "message": f"tow_offset_m must be between {TOW_OFFSET_MIN_M} and {TOW_OFFSET_MAX_M} m"}), 400
            tow_offset_m = _sanitize_tow_offset_m(offset_val)
            changed = True

        new_alt_offset = data.get('altitude_offset_m')
        if new_alt_offset is not None:
            try:
                alt_offset_val = float(new_alt_offset)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "altitude_offset_m must be a number"}), 400
            if not (ALTITUDE_OFFSET_MIN_M <= alt_offset_val <= ALTITUDE_OFFSET_MAX_M):
                return jsonify({"success": False,
                                "message": f"altitude_offset_m must be between {ALTITUDE_OFFSET_MIN_M} and {ALTITUDE_OFFSET_MAX_M} m"}), 400
            altitude_offset_m = _sanitize_altitude_offset_m(alt_offset_val)
            changed = True

        new_heading_src = data.get('tow_heading_source')
        if new_heading_src is not None:
            new_heading_src = str(new_heading_src).strip().lower()
            if new_heading_src not in VALID_TOW_HEADING_SOURCES:
                return jsonify({"success": False,
                                "message": f"tow_heading_source must be one of {VALID_TOW_HEADING_SOURCES}"}), 400
            tow_heading_source = new_heading_src
            changed = True

        new_pos_mode = data.get('tow_position_mode')
        if new_pos_mode is not None:
            new_pos_mode = str(new_pos_mode).strip().lower()
            if new_pos_mode not in VALID_TOW_POSITION_MODES:
                return jsonify({"success": False,
                                "message": f"tow_position_mode must be one of {VALID_TOW_POSITION_MODES}"}), 400
            tow_position_mode = new_pos_mode
            changed = True

        new_spacing = data.get('transect_spacing_m')
        if new_spacing is not None:
            try:
                spacing_val = float(new_spacing)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "transect_spacing_m must be a number"}), 400
            if not (0.0 <= spacing_val <= TRANSECT_SPACING_MAX_M):
                return jsonify({"success": False,
                                "message": f"transect_spacing_m must be between 0 (automatic) and {TRANSECT_SPACING_MAX_M} m"}), 400
            transect_spacing_m = _sanitize_transect_spacing_m(spacing_val)
            changed = True

        # Jog PWM authority: persisted so the arrows *and* the surf-track
        # loop pull from the same two numbers. Bounds match _sanitize.
        new_up_pwm = data.get('jog_up_pwm')
        if new_up_pwm is not None:
            try:
                float(new_up_pwm)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "jog_up_pwm must be numeric"}), 400
            if not (JOG_UP_PWM_MIN <= float(new_up_pwm) <= JOG_UP_PWM_MAX):
                return jsonify({"success": False,
                                "message": f"jog_up_pwm must be between {JOG_UP_PWM_MIN} and {JOG_UP_PWM_MAX} us"}), 400
            jog_up_pwm = _sanitize_jog_up_pwm(new_up_pwm)
            changed = True

        new_down_pwm = data.get('jog_down_pwm')
        if new_down_pwm is not None:
            try:
                float(new_down_pwm)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "jog_down_pwm must be numeric"}), 400
            if not (JOG_DOWN_PWM_MIN <= float(new_down_pwm) <= JOG_DOWN_PWM_MAX):
                return jsonify({"success": False,
                                "message": f"jog_down_pwm must be between {JOG_DOWN_PWM_MIN} and {JOG_DOWN_PWM_MAX} us"}), 400
            jog_down_pwm = _sanitize_jog_down_pwm(new_down_pwm)
            changed = True

        # Surf-track tuning knobs. Each has a hard clamp so a stale tab
        # or a hand-edited config file cannot push a value that makes
        # the loop dangerous.
        new_target_alt = data.get('surf_target_altitude_m')
        if new_target_alt is not None:
            try:
                v = float(new_target_alt)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "surf_target_altitude_m must be a number"}), 400
            if not (SURF_TARGET_ALTITUDE_MIN_M <= v <= SURF_TARGET_ALTITUDE_MAX_M):
                return jsonify({"success": False,
                                "message": f"surf_target_altitude_m must be between {SURF_TARGET_ALTITUDE_MIN_M} and {SURF_TARGET_ALTITUDE_MAX_M} m"}), 400
            surf_target_altitude_m = _sanitize_surf_target_altitude_m(v)
            changed = True

        new_deadband = data.get('surf_deadband_m')
        if new_deadband is not None:
            try:
                v = float(new_deadband)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "surf_deadband_m must be a number"}), 400
            if not (SURF_DEADBAND_MIN_M <= v <= SURF_DEADBAND_MAX_M):
                return jsonify({"success": False,
                                "message": f"surf_deadband_m must be between {SURF_DEADBAND_MIN_M} and {SURF_DEADBAND_MAX_M} m"}), 400
            surf_deadband_m = _sanitize_surf_deadband_m(v)
            changed = True

        new_full_scale = data.get('surf_full_scale_error_m')
        if new_full_scale is not None:
            try:
                v = float(new_full_scale)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "surf_full_scale_error_m must be a number"}), 400
            if not (SURF_FULL_SCALE_ERROR_MIN_M <= v <= SURF_FULL_SCALE_ERROR_MAX_M):
                return jsonify({"success": False,
                                "message": f"surf_full_scale_error_m must be between {SURF_FULL_SCALE_ERROR_MIN_M} and {SURF_FULL_SCALE_ERROR_MAX_M} m"}), 400
            surf_full_scale_error_m = _sanitize_surf_full_scale_error_m(v)
            changed = True

        new_max_depth = data.get('surf_max_depth_m')
        if new_max_depth is not None:
            try:
                v = float(new_max_depth)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "surf_max_depth_m must be a number"}), 400
            if not (SURF_MAX_DEPTH_MIN_M <= v <= SURF_MAX_DEPTH_MAX_M):
                return jsonify({"success": False,
                                "message": f"surf_max_depth_m must be between {SURF_MAX_DEPTH_MIN_M} and {SURF_MAX_DEPTH_MAX_M} m"}), 400
            surf_max_depth_m = _sanitize_surf_max_depth_m(v)
            changed = True

        new_tether = data.get('tether_length_m')
        if new_tether is not None:
            try:
                v = float(new_tether)
            except (TypeError, ValueError):
                return jsonify({"success": False,
                                "message": "tether_length_m must be a number"}), 400
            if not (TETHER_LENGTH_MIN_M <= v <= TETHER_LENGTH_MAX_M):
                return jsonify({"success": False,
                                "message": f"tether_length_m must be between {TETHER_LENGTH_MIN_M} and {TETHER_LENGTH_MAX_M} m"}), 400
            tether_length_m = _sanitize_tether_length_m(v)
            changed = True

        # Optics defaults + user presets. Both accept whole-object writes
        # from the widget; ``_sanitize_*`` clamps pcts and drops junk, so
        # a bad payload cannot poison the CAM tab's chip row.
        new_optics_default = data.get('optics_default')
        if new_optics_default is not None:
            optics_default = _sanitize_optics_default(new_optics_default)
            changed = True

        new_optics_presets = data.get('optics_presets')
        if new_optics_presets is not None:
            optics_presets = _sanitize_optics_presets(new_optics_presets)
            changed = True

        if not changed:
            return jsonify({"success": False, "message": "No valid fields provided"}), 400

        _persist_config()
        logger.info(
            "Config updated: tow_vehicle_ip=%s, container_format=%s, "
            "stream_protocol=%s, snapshot_url=%s, transect_capture_type=%s, "
            "storage_preference=%s, awb_loop_enabled=%s, tow_offset_m=%s, "
            "tow_heading_source=%s, altitude_offset_m=%s, "
            "jog_up_pwm=%s, jog_down_pwm=%s, "
            "surf_target_altitude_m=%s, surf_deadband_m=%s, "
            "surf_full_scale_error_m=%s, surf_max_depth_m=%s, "
            "tether_length_m=%s, depth_ceiling_m=%.2f",
            tow_vehicle_ip, container_format, stream_protocol, snapshot_url,
            transect_capture_type, storage_preference, awb_loop_enabled,
            tow_offset_m, tow_heading_source, altitude_offset_m,
            jog_up_pwm, jog_down_pwm,
            surf_target_altitude_m, surf_deadband_m,
            surf_full_scale_error_m, surf_max_depth_m,
            tether_length_m, _effective_depth_ceiling_m(),
        )
        return jsonify({"success": True,
                        "tow_vehicle_ip": tow_vehicle_ip,
                        "container_format": container_format,
                        "stream_protocol": stream_protocol,
                        "snapshot_url": snapshot_url,
                        "transect_capture_type": transect_capture_type,
                        "storage_preference": storage_preference,
                        "awb_loop_enabled": awb_loop_enabled,
                        "autopilot_position_feed": autopilot_position_feed,
                        "delphis_port": delphis_port,
                        "delphis_peer": delphis_peer,
                        "delphis_rate_hz": delphis_rate_hz,
                        "water_salinity_psu": water_salinity_psu,
                        "boat_modem_depth_m": boat_modem_depth_m,
                        "tow_offset_m": tow_offset_m,
                        "tow_heading_source": tow_heading_source,
                        "tow_position_mode": tow_position_mode,
                        "transect_spacing_m": transect_spacing_m,
                        "altitude_offset_m": altitude_offset_m,
                        "jog_up_pwm": jog_up_pwm,
                        "jog_down_pwm": jog_down_pwm,
                        "surf_target_altitude_m": surf_target_altitude_m,
                        "surf_deadband_m": surf_deadband_m,
                        "surf_full_scale_error_m": surf_full_scale_error_m,
                        "surf_max_depth_m": surf_max_depth_m,
                        "tether_length_m": tether_length_m,
                        "optics_default": optics_default,
                        "optics_presets": optics_presets,
                        "depth_ceiling_m": round(_effective_depth_ceiling_m(), 2)})

    resp = jsonify({
        "rtsp_endpoint": RTSP_ENDPOINT,
        "tow_vehicle_ip": tow_vehicle_ip,
        "container_format": container_format,
        "stream_protocol": stream_protocol,
        "snapshot_url": snapshot_url,
        "transect_capture_type": transect_capture_type,
        "storage_preference": storage_preference,
        "awb_loop_enabled": awb_loop_enabled,
        "autopilot_position_feed": autopilot_position_feed,
        "delphis_port": delphis_port,
        "delphis_peer": delphis_peer,
        "delphis_rate_hz": delphis_rate_hz,
        "water_salinity_psu": water_salinity_psu,
        "boat_modem_depth_m": boat_modem_depth_m,
        "tow_offset_m": tow_offset_m,
        "tow_heading_source": tow_heading_source,
        "tow_heading_sources": list(VALID_TOW_HEADING_SOURCES),
        "tow_position_mode": tow_position_mode,
        "tow_position_modes": list(VALID_TOW_POSITION_MODES),
        "transect_spacing_m": transect_spacing_m,
        "tow_offset_min_m": TOW_OFFSET_MIN_M,
        "tow_offset_max_m": TOW_OFFSET_MAX_M,
        "altitude_offset_m": altitude_offset_m,
        "altitude_offset_min_m": ALTITUDE_OFFSET_MIN_M,
        "altitude_offset_max_m": ALTITUDE_OFFSET_MAX_M,
        "jog_up_pwm": jog_up_pwm,
        "jog_up_pwm_min": JOG_UP_PWM_MIN,
        "jog_up_pwm_max": JOG_UP_PWM_MAX,
        "jog_down_pwm": jog_down_pwm,
        "jog_down_pwm_min": JOG_DOWN_PWM_MIN,
        "jog_down_pwm_max": JOG_DOWN_PWM_MAX,
        "surf_target_altitude_m": surf_target_altitude_m,
        "surf_target_altitude_min_m": SURF_TARGET_ALTITUDE_MIN_M,
        "surf_target_altitude_max_m": SURF_TARGET_ALTITUDE_MAX_M,
        "surf_deadband_m": surf_deadband_m,
        "surf_deadband_min_m": SURF_DEADBAND_MIN_M,
        "surf_deadband_max_m": SURF_DEADBAND_MAX_M,
        "surf_full_scale_error_m": surf_full_scale_error_m,
        "surf_full_scale_error_min_m": SURF_FULL_SCALE_ERROR_MIN_M,
        "surf_full_scale_error_max_m": SURF_FULL_SCALE_ERROR_MAX_M,
        "surf_max_depth_m": surf_max_depth_m,
        "surf_max_depth_min_m": SURF_MAX_DEPTH_MIN_M,
        "surf_max_depth_max_m": SURF_MAX_DEPTH_MAX_M,
        "tether_length_m": tether_length_m,
        "tether_length_min_m": TETHER_LENGTH_MIN_M,
        "tether_length_max_m": TETHER_LENGTH_MAX_M,
        "tether_safe_scope_frac": TETHER_SAFE_SCOPE_FRAC,
        "depth_ceiling_m": round(_effective_depth_ceiling_m(), 2),
        "optics_default": optics_default,
        "optics_presets": optics_presets,
    })
    resp.headers['Cache-Control'] = 'no-store'
    return resp

# ── Shared video-session lifecycle helpers ───────────────────────────────
# Used by both the manual ``/start`` & ``/stop`` Flask routes *and* the
# automatic ``TransectMonitor``. Both helpers assume the caller already
# holds ``_mode_lock`` so the transect monitor and HTTP routes can never
# race each other into a half-open state.
def _start_video_session(base_prefix, target_mode, initial_label=None,
                         per_leg_sidecars=False, force_local=False):
    """Stand up a new RecordingSession + sidecars; flip ``mode`` to ``target_mode``.

    Returns the anchor path of the (yet-to-exist) first part. Raises on
    failure, after cleaning up any partial state the caller would
    otherwise have to undo. ``base_prefix`` is the filename root (e.g.
    ``video_rtsp`` for manual recording or ``transect_<TS>`` for the
    monitor); ``target_mode`` is the mode the caller wants to be in once
    the session is live (``MODE_VIDEO`` or ``MODE_TRANSECT``).

    ``initial_label`` (optional) is the first leg label the transect
    monitor wants stamped onto the very first .ts file -- e.g. ``wp01``.
    Without it the historical "no label" naming is preserved for the
    manual recording path.

    ``per_leg_sidecars`` (transect only): when True each leg .ts gets its
    own matching .srt/.ass/_telemetry.csv, rotated automatically when
    splitmuxsink opens each new fragment.

    ``force_local`` is set by the failover path so a session that just
    lost the USB drive doesn't immediately re-pick it on restart.
    """
    global recording, start_time, sidecar_epoch
    global srt_thread, stop_srt_thread, current_srt_file_rtsp, current_video_file_rtsp, srt_subtitle_counter
    global current_video_csv_file, current_video_csv_wp
    global isp_log_thread, stop_isp_log_thread, current_isp_log_file
    global current_events_file
    global ass_thread, stop_ass_thread, current_ass_file, ass_subtitle_counter
    global _session, usb_recording

    out_dir, on_usb = _resolve_recording_dir(force_local=force_local)
    os.makedirs(out_dir, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    ext = ".ts" if container_format == "mpegts" else ".mp4"

    # FAT32 (vfat) caps single files at 4 GiB. When we land on a vfat
    # USB stick, ask splitmuxsink to roll a new on-disk part well below
    # that limit so a long manual recording can never trip the cap.
    fat_cap = on_usb and usb_storage.is_fat_like()

    base_filename = f"{base_prefix}_{timestamp}"
    label_suffix = f"_{initial_label}" if initial_label else ""
    # Sidecars are named off the *first* part path so the existing
    # post-processing helpers (adjust_srt_timing, etc.) keep their
    # historical pair-by-name relationship.
    anchor_path = os.path.join(out_dir,
                               f"{base_filename}_part00_00000{label_suffix}{ext}")
    current_video_file_rtsp = anchor_path

    current_srt_file_rtsp = create_srt_file(anchor_path)
    srt_subtitle_counter = 0
    current_video_csv_file, current_video_csv_wp = create_video_telemetry_csv(anchor_path)
    current_isp_log_file = create_isp_log_file(anchor_path)
    current_ass_file = create_ass_file(anchor_path)
    ass_subtitle_counter = 0
    current_events_file = create_events_file(anchor_path)

    log_event("recording_starting",
              f"container={container_format} proto={stream_protocol} "
              f"mode={target_mode} prefix={base_prefix} "
              f"storage={'usb' if on_usb else 'local'}"
              f"{' (fat_cap=3.5GiB)' if fat_cap else ''}")

    session = RecordingSession(
        rtsp_url=RTSP_ENDPOINT,
        out_dir=out_dir,
        base_filename=base_filename,
        ext=ext,
        container_fmt=container_format,
        proto=stream_protocol,
        per_leg_sidecars=per_leg_sidecars,
        fat_size_cap=fat_cap,
    )
    session.on_usb = on_usb
    # Pre-seed the first leg's label so the very first ``_on_format_location``
    # callback (which happens before the monitor sees its first state
    # transition) already names the file with the WP index.
    if initial_label:
        session._next_label = initial_label
    try:
        session.start()
    except Exception:
        logger.exception("Failed to start RecordingSession")
        _set_mode(MODE_IDLE)
        _session = None
        current_srt_file_rtsp = None
        current_video_file_rtsp = None
        current_video_csv_file = None
        current_video_csv_wp = None
        current_isp_log_file = None
        current_ass_file = None
        current_events_file = None
        raise

    _session = session
    usb_recording = on_usb
    _set_mode(target_mode)
    recording = True
    start_time = datetime.now()
    # Subtitle epoch starts with the session; transect leg rotations
    # reset it per leg via _rotate_leg_sidecars.
    sidecar_epoch = start_time

    stop_srt_thread = False
    srt_thread = threading.Thread(target=update_geo_sidecars, daemon=True)
    srt_thread.start()

    stop_isp_log_thread = False
    isp_log_thread = threading.Thread(target=update_isp_log, daemon=True)
    isp_log_thread.start()

    stop_ass_thread = False
    ass_thread = threading.Thread(target=update_ass_file, daemon=True)
    ass_thread.start()

    storage_label = "USB" if on_usb else "local"
    log_event("recording_started",
              f"anchor={anchor_path} storage={storage_label}")
    logger.info("Recording started: anchor=%s storage=%s",
                anchor_path, storage_label)
    return anchor_path

def _stop_video_session():
    """Tear down the active RecordingSession + sidecars; flip ``mode`` to IDLE.

    Drives the same post-processing the legacy ``/stop`` route did
    (sidecar joins, splitmuxsink finalise wait, SRT/ASS timing rescale
    over the *sum* of part durations so the timeline still matches the
    on-disk video even if the watchdog rebuilt the pipeline mid-session).
    Always leaves the recorder in MODE_IDLE on exit, even when the
    post-processing step itself raises -- so a hung helper can never
    wedge the mode state.
    """
    global recording, start_time
    global srt_thread, stop_srt_thread, current_srt_file_rtsp, current_video_file_rtsp
    global current_video_csv_file, current_video_csv_wp
    global isp_log_thread, stop_isp_log_thread, current_isp_log_file
    global current_events_file
    global ass_thread, stop_ass_thread, current_ass_file
    global _session, usb_recording

    log_event("recording_stopping", "Stop requested")

    video_anchor = current_video_file_rtsp
    srt_path = current_srt_file_rtsp
    ass_path = current_ass_file
    telemetry_csv_path = current_video_csv_file
    isp_log_path = current_isp_log_file
    events_path = current_events_file

    stop_srt_thread = True
    if srt_thread:
        srt_thread.join(timeout=2)
    stop_isp_log_thread = True
    if isp_log_thread:
        isp_log_thread.join(timeout=2)
    stop_ass_thread = True
    if ass_thread:
        ass_thread.join(timeout=2)

    session = _session
    _session = None
    per_leg = getattr(session, "per_leg_sidecars", False) if session else False
    last_leg_ts = None
    if session is not None:
        session.stop()
        # Prefer the actual first part path the splitmuxsink callback
        # observed; falls back to the anchor we composed at /start.
        if session.first_part_path:
            video_anchor = session.first_part_path
        last_leg_ts = session.last_pattern

    recording = False
    usb_recording = False
    start_time = None
    current_srt_file_rtsp = None
    current_video_file_rtsp = None
    current_video_csv_file = None
    current_video_csv_wp = None
    current_isp_log_file = None
    current_ass_file = None
    current_events_file = None
    _set_mode(MODE_IDLE)

    if isp_log_path and os.path.exists(isp_log_path):
        logger.info("ISP log file saved: %s", isp_log_path)
    if ass_path and os.path.exists(ass_path):
        logger.info("ASS telemetry file saved: %s", ass_path)
    if telemetry_csv_path and os.path.exists(telemetry_csv_path):
        logger.info("Telemetry CSV saved: %s", telemetry_csv_path)
    if events_path and os.path.exists(events_path):
        logger.info("Events log saved: %s", events_path)

    if per_leg:
        # Transect: earlier legs were already finalised on rotation; only
        # the *final* leg's sidecars remain, rescaled to that one leg's
        # encoded duration (NOT the session sum). Done in the background
        # so /transect/disable and the monitor's exit return promptly.
        if (srt_path or ass_path or telemetry_csv_path) and last_leg_ts:
            threading.Thread(
                target=_finalize_leg_sidecars,
                args=(srt_path, ass_path, telemetry_csv_path, last_leg_ts),
                name="leg-sidecar-finalise", daemon=True,
            ).start()
    elif video_anchor and srt_path and os.path.exists(srt_path):
        logger.info("Starting SRT timing adjustment post-processing...")
        time.sleep(3)  # let splitmuxsink finalise the trailing part
        video_duration = sum_session_video_duration(video_anchor)
        if video_duration:
            parts = list_session_parts(video_anchor)
            logger.info(
                "Session video duration: %.2fs across %d part(s)",
                video_duration, len(parts),
            )
            adjust_srt_timing(srt_path, video_duration)
            if ass_path and os.path.exists(ass_path):
                adjust_ass_timing(ass_path, video_duration)
            if telemetry_csv_path and os.path.exists(telemetry_csv_path):
                adjust_video_csv_timing(telemetry_csv_path, video_duration)
        else:
            logger.warning(
                "Could not determine session video duration, "
                "subtitle timing not adjusted",
            )

    logger.info("Recording stopped successfully")

def _start_transect_timelapse(initial_label, force_local=False):
    """Stand up a per-leg TimelapseSession; flip ``mode`` to MODE_TRANSECT.

    Mirror of :func:`_start_video_session` for the image capture type.
    Returns the survey-day folder (``survey_YYYYMMDD/``), which doubles
    as the manifest's parent. Caller must hold ``_mode_lock``.

    ``force_local`` is set by the failover path so a session that just
    lost the USB drive doesn't immediately re-pick it on restart.
    """
    global _timelapse, usb_recording
    subfolder = _survey_day_subfolder()
    source_tag = _make_source_tag("tr")
    out_dir, on_usb = _resolve_recording_dir(
        subfolder=subfolder, force_local=force_local,
    )

    session = TimelapseSession(snap_url=snapshot_url, out_dir=out_dir,
                               per_leg=True, source_tag=source_tag,
                               new_csv_part=force_local)
    session.on_usb = on_usb
    try:
        session.start()
        session.set_leg(initial_label)
    except Exception:
        logger.exception("Failed to start transect TimelapseSession")
        _set_mode(MODE_IDLE)
        _timelapse = None
        raise

    _timelapse = session
    usb_recording = on_usb
    _set_mode(MODE_TRANSECT)
    storage_label = "USB" if on_usb else "local"
    log_event("transect_timelapse_started",
              f"{out_dir} storage={storage_label}")
    logger.info("Transect timelapse started: %s (snap_url=%s, storage=%s)",
                out_dir, snapshot_url, storage_label)
    return out_dir

def _stop_transect_timelapse():
    """Tear down the transect TimelapseSession; flip ``mode`` to IDLE."""
    global _timelapse, usb_recording
    session = _timelapse
    _timelapse = None
    if session is not None:
        session.stop()
    usb_recording = False
    _set_mode(MODE_IDLE)
    logger.info("Transect timelapse stopped")

# ── Transect monitor ─────────────────────────────────────────────────────
# Background thread that polls the tow vehicle's mavlink2rest for mission
# state and drives the existing RecordingSession lifecycle automatically.
# State machine:
#
#   disabled  --enable--> waiting
#   waiting   --armed+AUTO+navigating--> recording
#   recording --MISSION_CURRENT.seq change (forward)--> recording (split_now)
#   recording --Mission Complete STATUSTEXT / seq jumps backward--> waiting
#   recording --left AUTO / disarmed / stopped, sustained 60s--> waiting
#   *         --disable--> disabled (stops any in-flight session)
#
# IMPORTANT -- record regardless of reachability: once recording, the
# session is NEVER torn down because the tow vehicle became unreachable.
# Only *positive*, freshly-observed evidence ends a session: a
# mission-complete STATUSTEXT, a backward seq jump (new mission loaded),
# or the vehicle being seen (fresh HEARTBEAT/NAV) to have left AUTO /
# disarmed / stopped navigating for a sustained grace window. Missing or
# stale telemetry is treated as "unknown", not "stop".
#
# Per-leg .ts files are produced by emitting splitmuxsink's "split-now"
# action signal with the new WP index stamped as the file label, so the
# RTSP pipeline stays alive across leg boundaries -- only the few
# hundred ms it takes the muxer to rotate at an IDR boundary is "lost".
# ─────────────────────────────────────────────────────────────────────────

# How often the monitor wakes to re-read mission state. 3 Hz gives ~330ms
# worst-case latency between MISSION_CURRENT.seq changing and the file
# rolling, which is much smaller than typical leg durations (>10s).
_TRANSECT_POLL_INTERVAL_S = 0.33

# Once recording, a positive stop condition (left AUTO, disarmed, or
# stopped navigating -- all observed from FRESH telemetry) must persist
# continuously for this long before we finalise the session. This rides
# out GCS-failsafe "CONTINUING AUTO MODE" events, brief mode-flicker, and
# telemetry blips. A mission-complete STATUSTEXT or a backward seq jump
# is definitive and bypasses this grace.
_TRANSECT_STOP_GRACE_S = 60.0

# Some mission items (DO_CHANGE_SPEED, condition commands, NAV_DELAY)
# advance MISSION_CURRENT.seq without changing the navigation target.
# If the prior "leg" was shorter than this, we don't emit a real
# split-now; instead we just relabel the in-flight file so the WP index
# still catches up. This avoids a long string of fractional-second
# .ts files at mission start.
_TRANSECT_MIN_LEG_DURATION_S = 1.0

# Below this groundspeed AND when wp_dist is missing, we treat the
# vehicle as "not navigating" -- avoids starting a session when the
# operator armed in AUTO but the mission hasn't moved yet.
_TRANSECT_NAV_SPEED_THRESHOLD = 0.2  # m/s


def _transect_manifest_path(anchor_path):
    """Sibling path of the session anchor: ``<prefix>_manifest.ndjson``.

    Lives next to the leg .ts files in the same recording directory so
    a single rsync brings the whole session.
    """
    base = os.path.basename(anchor_path)
    # Strip the ``_part00_NNNNN[_wpNN].ts`` suffix off the anchor name to
    # get a stable session prefix.
    stem = base.split("_part00_")[0] if "_part00_" in base else os.path.splitext(base)[0]
    return os.path.join(os.path.dirname(anchor_path), f"{stem}_manifest.ndjson")


def _manifest_write_header(path, anchor):
    """Truncate-and-write a one-row session header into the manifest file."""
    with open(path, "w") as f:
        f.write(json.dumps({
            "ts": time.time(),
            "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            "event": "session_start",
            "anchor": os.path.basename(anchor),
            "tow_vehicle_ip": tow_vehicle_ip,
        }) + "\n")


def _manifest_append(path, row):
    """Append one JSON row (newline-terminated) to the manifest, swallowing IO errors."""
    try:
        with open(path, "a") as f:
            f.write(json.dumps(row) + "\n")
    except Exception:
        logger.exception("Could not append row to transect manifest")


class TransectMonitor:
    """Background poller that drives one RecordingSession per AUTO mission.

    Designed to be cheap when idle: when ``state == "waiting"`` it just
    GETs five mavlink2rest messages at ~3 Hz. Only flips into
    ``"recording"`` once the tow vehicle is armed, in AUTO, and actually
    moving toward a waypoint.

    Thread safety:
      - Mode transitions (start/stop session) are wrapped in
        ``_mode_lock`` so they cannot interleave with the manual
        /start, /stop, /timelapse routes.
      - Reads of the shared ``_session`` global outside the lock are
        only used for diagnostics or to emit ``split-now`` (the muxer
        itself is reference-counted by GStreamer; emit-on-stale is safe).
    """

    def __init__(self):
        self._stop_event = threading.Event()
        self._thread = None

        # Public, surfaced on /status
        self.state = "disabled"  # disabled | waiting | recording
        self.last_event = ""
        self.last_event_at = None
        self.last_state = None  # last get_mission_state() snapshot
        self.current_seq = None
        self.leg_count = 0
        self.session_started_at = None
        # Capture type for the in-flight session, snapshotted from the
        # global config when the session starts ("video" or "timelapse")
        # so a mid-mission config change can't split one session across
        # both capture backends.
        self._capture_type = None

        # Per-leg bookkeeping
        self._leg_started_at = None
        self._leg_started_seq = None
        self._leg_started_position = (None, None, None)
        self._leg_started_heading = None
        self._leg_started_groundspeed = None
        self._leg_started_wp_dist = None
        self._manifest_path = None

        # STATUSTEXT dedup: mavlink2rest holds only the latest msg, so
        # the same payload can be replayed for many seconds. We use the
        # ``last_update`` timestamp on the wrapper as the dedup key.
        self._last_statustext_time = None

        # Monotonic timestamp at which a positive stop condition was first
        # observed continuously; None whenever the latest fresh telemetry
        # shows the vehicle still running the mission. Drives the 60s
        # stop grace.
        self._stop_evidence_since = None

        # Set when a "Mission Complete" STATUSTEXT arrives; consumed by
        # the next _tick to finalise the session. Cleared on enter/exit.
        self._mission_complete_latch = False

    # -- lifecycle ----------------------------------------------------
    def swap_to_local_storage(self):
        """Move the in-flight capture to local storage, staying in "recording".

        Called by the USB failover path (which already holds ``_mode_lock``)
        when the drive is lost or fills up mid-survey. The boat is still
        flying the mission, so the useful response is to reopen the capture
        on the SD card at the current waypoint rather than abandon the leg:
        the recording is interrupted for as long as the restart takes and
        picks up under a new file, but the survey keeps going and the
        manifest follows it.

        Returns True when the capture is running again on local storage.
        A False return means the caller should tear the monitor down.
        """
        if self.state != "recording":
            return False
        capture = self._capture_type
        seq = self.current_seq if self.current_seq is not None else 0
        wp_label = f"wp{int(seq):02d}"

        try:
            if capture == "timelapse":
                _stop_transect_timelapse()
            else:
                _stop_video_session()
        except Exception:
            logger.exception("transect swap: stopping the USB session failed")
            # Keep going regardless: whatever state the old session is in,
            # leaving the monitor wedged on a dead drive is worse.

        try:
            if capture == "timelapse":
                anchor = _start_transect_timelapse(wp_label, force_local=True)
            else:
                anchor = _start_video_session(
                    base_prefix="transect",
                    target_mode=MODE_TRANSECT,
                    initial_label=wp_label,
                    per_leg_sidecars=True,
                    force_local=True,
                )
        except Exception:
            logger.exception("transect swap: restart on local storage failed")
            return False

        # Point the manifest at the new session. The old one stays on the
        # USB drive describing the frames that made it there.
        try:
            if capture == "timelapse":
                tl = _timelapse
                tag = tl.source_tag if tl is not None else _make_source_tag("tr")
                self._manifest_path = os.path.join(anchor, f"{tag}_manifest.ndjson")
            else:
                self._manifest_path = _transect_manifest_path(anchor)
            _manifest_write_header(self._manifest_path, anchor)
        except Exception:
            logger.exception("transect swap: manifest re-open failed")

        self.leg_count += 1
        self.session_started_at = datetime.now()
        self._note_event(f"storage swapped to local at {wp_label}")
        logger.warning("Transect %s capture swapped to local storage at %s",
                       capture, wp_label)
        return True

    def enable(self):
        """Spin up the poll thread and arm the state machine."""
        if self._thread is not None and self._thread.is_alive():
            raise RuntimeError("TransectMonitor already enabled")
        self._stop_event.clear()
        self.state = "waiting"
        self._note_event("monitor enabled")
        self._thread = threading.Thread(
            target=self._poll, name="transect-monitor", daemon=True,
        )
        self._thread.start()

    def disable(self):
        """Stop the poll thread and tear down any in-flight session."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=8.0)
        self._thread = None
        # If we were mid-recording, close it cleanly. Done under lock to
        # avoid racing the Flask routes.
        with _mode_lock:
            if mode == MODE_TRANSECT:
                try:
                    self._close_leg(self.last_state, "monitor_disabled")
                except Exception:
                    logger.exception("close_leg on disable failed")
                try:
                    if self._capture_type == "timelapse":
                        _stop_transect_timelapse()
                    else:
                        _stop_video_session()
                except Exception:
                    logger.exception("stop capture on disable failed")
        self.state = "disabled"
        self._note_event("monitor disabled")

    # -- poll loop ----------------------------------------------------
    def _poll(self):
        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception:
                logger.exception("TransectMonitor tick failed")
            # Use Event.wait so disable() can interrupt the sleep
            # immediately instead of waiting up to _POLL_INTERVAL_S.
            self._stop_event.wait(_TRANSECT_POLL_INTERVAL_S)

    def _tick(self):
        state = get_mission_state()
        self.last_state = state

        # STATUSTEXT: only the "new" payload matters (mavlink2rest holds
        # last value across many polls).
        if (state['statustext_time'] is not None
                and state['statustext_time'] != self._last_statustext_time):
            self._last_statustext_time = state['statustext_time']
            self._handle_statustext(state['statustext'])

        # Did we get a fresh HEARTBEAT this tick? (mode_num is None when
        # the vehicle is unreachable / mavlink2rest had no data.) We only
        # ever act on stop conditions when telemetry is fresh.
        hb_present = state['mode_num'] is not None
        is_auto = (state['mode_num'] == ROVER_MODE_AUTO)
        is_armed = bool(state['armed'])

        # "Navigating" = positive evidence of motion toward a waypoint.
        navigating = (
            (state['wp_dist'] is not None and state['wp_dist'] > 0)
            or (state['groundspeed'] is not None
                and state['groundspeed'] > _TRANSECT_NAV_SPEED_THRESHOLD)
        )
        # "Stopped" requires positive evidence too: at least one nav field
        # present AND showing no motion. If both nav fields are missing we
        # treat motion as UNKNOWN (not stopped), so flaky NAV/VFR telemetry
        # can't trigger a false stop.
        nav_known = (state['wp_dist'] is not None
                     or state['groundspeed'] is not None)
        nav_stopped = nav_known and not navigating

        if self.state == "waiting":
            if is_auto and is_armed and navigating:
                self._enter_recording(state)
            return

        if self.state == "recording":
            # 1) Definitive end: mission-complete STATUSTEXT latched.
            if self._mission_complete_latch:
                self._exit_recording(state, "mission_complete")
                return

            # 2) Definitive end: MISSION_CURRENT.seq jumped *backwards*,
            #    i.e. a new mission was loaded/restarted (your BIN log:
            #    WP#12 complete -> next mission starts at WP#1). Finalise
            #    this session cleanly; the waiting->recording path then
            #    starts a fresh transect_<TS>_... session for the new one.
            if (state['mission_seq'] is not None and self.current_seq is not None
                    and state['mission_seq'] < self.current_seq):
                self._exit_recording(
                    state,
                    f"mission_restart(seq {self.current_seq}->{state['mission_seq']})",
                )
                return

            # 3) Positive, fresh stop evidence -- and ONLY positive. No
            #    HEARTBEAT (unreachable) is "unknown", never a stop.
            stop_reason = None
            if hb_present:
                if not is_auto:
                    stop_reason = f"mode!=AUTO({state['mode_num']})"
                elif not is_armed:
                    stop_reason = "disarmed"
                elif nav_stopped:
                    stop_reason = "nav_stopped"
            if stop_reason is None:
                # Mission still running (or telemetry unknown) -> clear the
                # grace timer; we are emphatically still recording.
                self._stop_evidence_since = None
            else:
                now = time.monotonic()
                if self._stop_evidence_since is None:
                    self._stop_evidence_since = now
                    self._note_event(
                        f"stop evidence: {stop_reason} "
                        f"(grace {int(_TRANSECT_STOP_GRACE_S)}s)"
                    )
                elif (now - self._stop_evidence_since) > _TRANSECT_STOP_GRACE_S:
                    self._exit_recording(state, stop_reason)
                    return

            # 4) Leg boundary -- forward MISSION_CURRENT.seq change.
            if (state['mission_seq'] is not None
                    and state['mission_seq'] != self.current_seq):
                self._roll_leg(state)

    # -- state machine transitions -----------------------------------
    def _handle_statustext(self, txt):
        """React to a freshly-arrived STATUSTEXT line.

        Matching is case-insensitive -- ArduPilot emits mixed-case
        ``Mission Complete``, but log viewers (and some firmware builds)
        upper-case it. We only *latch* here; the next _tick consumes the
        latch and finalises, so the work always happens on the monitor
        thread under the normal flow.
        """
        if not txt:
            return
        self._note_event(f"statustext: {txt}")
        if "mission complete" in txt.lower():
            self._mission_complete_latch = True

    def _enter_recording(self, state):
        seq = state['mission_seq'] if state['mission_seq'] is not None else 0
        wp_label = f"wp{int(seq):02d}"
        # Snapshot the capture type once for the whole session.
        capture = transect_capture_type
        self._capture_type = capture
        try:
            with _mode_lock:
                if mode != MODE_IDLE:
                    self._note_event(f"cannot enter: mode={mode}")
                    return
                if capture == "timelapse":
                    anchor = _start_transect_timelapse(wp_label)
                else:
                    anchor = _start_video_session(
                        base_prefix="transect",
                        target_mode=MODE_TRANSECT,
                        initial_label=wp_label,
                        per_leg_sidecars=True,
                    )
        except Exception as e:
            logger.exception("TransectMonitor: start (%s) failed", capture)
            self._note_event(f"start failed: {e}")
            return

        # Manifest lives beside the session: a sibling .ndjson for video
        # parts, or a per-session ``<source_tag>_manifest.ndjson`` inside
        # the shared survey-day image folder (keyed by source_tag so two
        # runs on the same day don't overwrite each other's manifest).
        if capture == "timelapse":
            tl = _timelapse
            tag = tl.source_tag if tl is not None else _make_source_tag("tr")
            self._manifest_path = os.path.join(anchor, f"{tag}_manifest.ndjson")
        else:
            self._manifest_path = _transect_manifest_path(anchor)
        try:
            _manifest_write_header(self._manifest_path, anchor)
        except Exception:
            logger.exception("Manifest header write failed")

        self.state = "recording"
        self.current_seq = seq
        self.leg_count = 1
        self.session_started_at = datetime.now()
        # Fresh session -> clear any stale stop/complete bookkeeping.
        self._stop_evidence_since = None
        self._mission_complete_latch = False
        self._begin_leg(state, seq)
        self._note_event(f"started {capture} session at wp{seq:02d}")

    def _exit_recording(self, state, reason):
        try:
            self._close_leg(state, reason)
        except Exception:
            logger.exception("close_leg on exit failed")
        try:
            with _mode_lock:
                if mode == MODE_TRANSECT:
                    if self._capture_type == "timelapse":
                        _stop_transect_timelapse()
                    else:
                        _stop_video_session()
        except Exception:
            logger.exception("stop capture on exit failed")
        self.state = "waiting"
        self.current_seq = None
        self._leg_started_at = None
        self._leg_started_seq = None
        self.session_started_at = None
        self._manifest_path = None
        # Reset stop/complete bookkeeping so the next mission starts clean.
        self._stop_evidence_since = None
        self._mission_complete_latch = False
        self._note_event(f"stopped session: {reason}")

    def _roll_leg(self, state):
        """Close the previous leg and roll to a new file/folder for the new WP."""
        prior_leg_dur = 0.0
        if self._leg_started_at is not None:
            prior_leg_dur = (datetime.now() - self._leg_started_at).total_seconds()

        try:
            self._close_leg(state, "next_wp")
        except Exception:
            logger.exception("close_leg in roll_leg failed")

        new_seq = state['mission_seq']
        wp_label = f"wp{int(new_seq):02d}"

        short_leg = prior_leg_dur < _TRANSECT_MIN_LEG_DURATION_S
        if self._capture_type == "timelapse":
            tl = _timelapse  # snapshot for thread-safety
            if short_leg:
                # Bursty seq advance -> don't spin up a tiny leg folder;
                # let frames keep landing in the current one.
                self._note_event(
                    f"seq -> {new_seq} (no new folder, prior leg {prior_leg_dur:.1f}s)"
                )
            else:
                if tl is not None:
                    tl.set_leg(wp_label)
                self._note_event(f"seq -> {new_seq} (new leg folder)")
        else:
            session = _session  # snapshot for thread-safety
            if short_leg:
                # Don't emit a split-now -- just relabel the in-flight
                # file's *next* rollover so the WP catches up later.
                if session is not None:
                    with session._lock:
                        session._next_label = wp_label
                self._note_event(
                    f"seq -> {new_seq} (no split, prior leg {prior_leg_dur:.1f}s)"
                )
            else:
                if session is not None:
                    session.split_now(wp_label)
                self._note_event(f"seq -> {new_seq} (split)")

        self.current_seq = new_seq
        self.leg_count += 1
        self._begin_leg(state, new_seq)

    # -- per-leg manifest --------------------------------------------
    def _begin_leg(self, state, seq):
        self._leg_started_at = datetime.now()
        self._leg_started_seq = seq
        self._leg_started_position = get_blueboat_gps_position()
        self._leg_started_heading = state.get('heading')
        self._leg_started_groundspeed = state.get('groundspeed')
        self._leg_started_wp_dist = state.get('wp_dist')

    def _close_leg(self, state, reason):
        if self._leg_started_seq is None or not self._manifest_path:
            return
        end_lat, end_lon, _end_alt = get_blueboat_gps_position()
        end_time = datetime.now()
        end_state = state or {}
        row = {
            "ts": time.time(),
            "event": "leg_close",
            "seq": self._leg_started_seq,
            "start_time": (self._leg_started_at.strftime(
                "%Y-%m-%d %H:%M:%S.%f")[:-3] if self._leg_started_at else None),
            "end_time": end_time.strftime("%Y-%m-%d %H:%M:%S.%f")[:-3],
            "duration_s": (round((end_time - self._leg_started_at).total_seconds(), 2)
                           if self._leg_started_at else None),
            "start_lat": self._leg_started_position[0],
            "start_lon": self._leg_started_position[1],
            "end_lat": end_lat,
            "end_lon": end_lon,
            "heading_start": self._leg_started_heading,
            "groundspeed_start": self._leg_started_groundspeed,
            "wp_dist_start": self._leg_started_wp_dist,
            "wp_dist_end": end_state.get('wp_dist'),
            "close_reason": reason,
            "capture_type": self._capture_type,
        }
        if self._capture_type == "timelapse":
            tl = _timelapse
            # Single-folder layout: identify the leg by its waypoint label
            # and record how many frames it captured (per-waypoint count).
            row["leg_wp"] = tl._wp_label if tl is not None else None
            row["leg_images"] = tl._frame if tl is not None else None
        else:
            # ``last_pattern`` is the most recent path splitmuxsink
            # opened; for the closing row this is the file the leg
            # actually wrote to. None if the session has already torn
            # down (shouldn't happen here, but defended).
            row["leg_file"] = (os.path.basename(_session.last_pattern)
                               if _session is not None and _session.last_pattern else None)
        _manifest_append(self._manifest_path, row)

    # -- diagnostics --------------------------------------------------
    def _note_event(self, text):
        self.last_event = text
        self.last_event_at = datetime.now()
        try:
            log_event("transect", text)
        except Exception:
            pass
        logger.info("TRANSECT: %s", text)

    def snapshot(self):
        """Pull a JSON-serialisable status snapshot for /status."""
        last = self.last_state or {}
        # Current leg artifact + (for images) frame count, depending on
        # the active capture backend.
        current_leg_file = None
        leg_images = None
        if self._capture_type == "timelapse":
            tl = _timelapse
            if tl is not None and tl._wp_label:
                current_leg_file = tl._wp_label
                leg_images = tl._frame
        else:
            if _session and _session.last_pattern:
                current_leg_file = os.path.basename(_session.last_pattern)
        return {
            "enabled": self.state != "disabled",
            "state": self.state,
            # Active session's capture type, plus the configured default
            # so the UI can show the toggle even while idle/waiting.
            "capture_type": self._capture_type,
            "configured_capture_type": transect_capture_type,
            "mode_num": last.get('mode_num'),
            "armed": last.get('armed'),
            "mission_seq": last.get('mission_seq'),
            "wp_dist": last.get('wp_dist'),
            "groundspeed": last.get('groundspeed'),
            "heading": last.get('heading'),
            "leg_count": self.leg_count,
            "current_leg_file": current_leg_file,
            "leg_images": leg_images,
            "session_started_at": (self.session_started_at.isoformat()
                                    if self.session_started_at else None),
            "last_event": self.last_event,
            "last_event_at": (self.last_event_at.isoformat()
                              if self.last_event_at else None),
            "statustext": last.get('statustext'),
        }


# Singleton handle, populated by /transect/enable.
_transect_monitor = None

# ---------------------------------------------------------------------------
# Vehicle / optics helpers
# ---------------------------------------------------------------------------
#
# ArduSub custom_mode enum (see ``MODE_STABILIZE`` etc. imported at the
# top of the file). Only stabilize/althold are wired through the widget;
# manual is exposed as a special case for the "restore" button used
# during testing.
_ALLOWED_MODE_NAMES = {
    "stabilize": MODE_STABILIZE,
    "althold": MODE_ALT_HOLD,
    "alt_hold": MODE_ALT_HOLD,
    "manual": MODE_MANUAL,
}

# Optics survey defaults verified against the RadCam on this vehicle:
#   Zoom  -> RANGE 0   -> SERVO11 = ZOOM_PWM_MIN  (fully out, 3.6 mm)
#   Zoom  -> RANGE 50  -> SERVO11 ~ 1392 (half)
#   Zoom  -> RANGE 100 -> SERVO11 = ZOOM_PWM_MAX (fully in, 11 mm)
# Focus  -> RANGE 61.03 -> SERVO12 = 1639 (survey trim)
ZOOM_PRESETS_PCT = {"out": 0.0, "half": 50.0, "full": 100.0}
FOCUS_TRIM_PCT = 61.03  # matches SERVO12_TRIM=1639 the operator set


def _current_servo_pwm(channel: int) -> int | None:
    """Read ``SERVO_OUTPUT_RAW.servo{ch}_raw`` from local mavlink2rest.

    Same URL the tilt reader uses. Returns None on error or when the
    channel is not driven (mavlink2rest reports 0 while disarmed for
    motor outputs -- for the optics/mount channels this stays populated).
    """
    try:
        response = _HTTP.get(servo_output_url, timeout=1)
        if response.status_code == 200:
            message = response.json().get('message', {})
            pwm = message.get(f'servo{int(channel)}_raw', None)
            if pwm is None:
                return None
            return int(pwm)
    except Exception as e:
        logger.debug("servo%s read failed: %s", channel, e)
    return None


def get_optics_snapshot(attitude=None) -> dict:
    """Return the raw PWM for the tilt / focus / zoom outputs.

    Cheap enough to call from /status without saturating mavlink2rest.
    Missing channels come back as None. ``attitude`` lets /status pass
    the ATTITUDE it already read so the vehicle pitch is not fetched twice.
    """
    tilt_pwm = _current_servo_pwm(TILT_SERVO_CHANNEL)
    focus_pwm = _current_servo_pwm(12)
    zoom_pwm = _current_servo_pwm(ZOOM_SERVO_CHANNEL)
    focus_pct = focus_pwm_to_pct(focus_pwm) if focus_pwm else None
    # World-relative (earth-frame) camera pitch: reuse the tilt PWM we
    # just read, then add the vehicle pitch from ATTITUDE.
    tilt_body = tilt_pwm_to_body_deg(tilt_pwm)
    if tilt_body is None:
        tilt_deg = None
    else:
        att = attitude if attitude is not None else get_towfish_attitude()
        veh_pitch = att.get('pitch') or 0.0
        tilt_deg = round(tilt_body + veh_pitch, 1)
    return {
        "tilt_pwm": tilt_pwm,
        "tilt_deg": tilt_deg,
        # Held mount command from the tilt arrows / TILT DOWN.
        "tilt_cmd_deg": camera_tilt_deg,
        "tilt_cmd_min_deg": CAMERA_TILT_MIN_DEG,
        "tilt_cmd_max_deg": CAMERA_TILT_MAX_DEG,
        "focus_pwm": focus_pwm,
        "focus_pct": (round(focus_pct, 2) if focus_pct is not None else None),
        "focus_pwm_min": MAV_FOCUS_PWM_MIN,
        "focus_pwm_max": MAV_FOCUS_PWM_MAX,
        "focus_trim_pct": FOCUS_TRIM_PCT,
        "zoom_pwm": zoom_pwm,
    }


def _get_towfish_depth_m():
    """Depth (metres, positive-down) the ArduSub autopilot estimates from
    the barometer/pressure sensor -- i.e. the same value ALT_HOLD closes
    the loop on and QGroundControl shows as "Depth".

    Sourced from ``VFR_HUD.alt`` (negative underwater). NOTE: AHRS2.altitude
    is *not* populated on this towfish (reads a constant 0.0), so VFR_HUD is
    the reliable baro-depth feed even though the SRT overlay path still uses
    AHRS2.

    Returns ``None`` when mavlink2rest is unreachable so the widget can
    show ``--`` rather than a misleading 0.0 m.
    """
    try:
        r = _HTTP.get(vfr_hud_url, timeout=1)
        if r.status_code == 200:
            alt = r.json().get('message', {}).get('alt', None)
            if alt is not None:
                return round(-alt, 2) if alt < 0 else 0.0
    except Exception as e:
        logger.debug("depth read failed: %s", e)
    return None


# HEARTBEAT is published at ~1 Hz. Cache it here so the surf-track tick
# (up to 10 Hz) does not re-read the mode and armed bit ten times a
# second for a value that only changes once per second. Only the tick
# uses the cache; the widget path bypasses it via ``depth_m`` so it
# still sees a fresh HEARTBEAT on every poll.
_HEARTBEAT_CACHE_TTL_S = 0.9  # slightly under 1 Hz so a fresh HEARTBEAT
                              # is never skipped by more than one tick
_heartbeat_cache_lock = threading.Lock()
_heartbeat_cache = {"custom_mode": None, "armed": None,
                    "mode_label": None, "ts": 0.0}


def _note_commanded_vehicle_state(*, armed=None, custom_mode=None) -> None:
    """Keep the short-lived heartbeat cache coherent with accepted commands.

    Without this hint, the launch guard can replay an armed-MANUAL snapshot
    for almost a second after a mode/disarm command and briefly reassert the
    full-up override in the new state. A real HEARTBEAT replaces this hint
    when the cache TTL expires.
    """
    with _heartbeat_cache_lock:
        if armed is not None:
            _heartbeat_cache["armed"] = bool(armed)
        if custom_mode is not None:
            _heartbeat_cache["custom_mode"] = int(custom_mode)
            _heartbeat_cache["mode_label"] = {
                MODE_STABILIZE: "STABILIZE",
                MODE_ALT_HOLD: "ALT_HOLD",
                MODE_MANUAL: "MANUAL",
            }.get(int(custom_mode))
        _heartbeat_cache["ts"] = time.monotonic()


def _cached_heartbeat_snapshot() -> dict:
    """Return the last HEARTBEAT within ``_HEARTBEAT_CACHE_TTL_S``, or refetch.

    Concurrent callers may race on the refetch itself, which is fine --
    both will produce equivalent snapshots and update the cache with the
    same value. The lock only guards the cache dict swap so a partial
    write cannot leak.
    """
    now = time.monotonic()
    with _heartbeat_cache_lock:
        if (now - _heartbeat_cache["ts"]) < _HEARTBEAT_CACHE_TTL_S:
            return {k: _heartbeat_cache[k]
                    for k in ("custom_mode", "armed", "mode_label")}
    fresh = _fetch_heartbeat_snapshot()
    with _heartbeat_cache_lock:
        _heartbeat_cache.update(fresh)
        _heartbeat_cache["ts"] = time.monotonic()
    return {k: fresh[k] for k in ("custom_mode", "armed", "mode_label")}


def _fetch_heartbeat_snapshot() -> dict:
    """One HEARTBEAT read, returning the same keys the cache holds."""
    try:
        r = _HTTP.get(
            'http://host.docker.internal/mavlink2rest/mavlink/vehicles/1/components/1/messages/HEARTBEAT',
            timeout=1,
        )
        if r.status_code == 200:
            msg = r.json().get('message') or {}
            base_bits = ((msg.get('base_mode') or {}).get('bits')) or 0
            custom_mode = msg.get('custom_mode')
            armed = bool(base_bits & MAV_MODE_FLAG_SAFETY_ARMED)
            mode_label = None
            if custom_mode == MODE_STABILIZE:
                mode_label = "STABILIZE"
            elif custom_mode == MODE_ALT_HOLD:
                mode_label = "ALT_HOLD"
            elif custom_mode == MODE_MANUAL:
                mode_label = "MANUAL"
            return {"custom_mode": custom_mode, "armed": armed,
                    "mode_label": mode_label}
    except Exception as e:
        logger.debug("HEARTBEAT read failed: %s", e)
    return {"custom_mode": None, "armed": None, "mode_label": None}


# Sentinel default for :func:`get_vehicle_status_snapshot` so a caller
# can distinguish "did not pass depth_m" from an intentional None (e.g. a
# caller that already observed a failed depth read and does not want the
# snapshot helper to try VFR_HUD again this tick).
_DEPTH_UNSET = object()


def get_vehicle_status_snapshot(depth_m=_DEPTH_UNSET, *,
                                use_heartbeat_cache: bool = False) -> dict:
    """Return current ArduSub custom_mode + armed bit + depth for the widget.

    ``depth_m`` is optional so a caller that already read
    :func:`_get_towfish_depth_m` this tick can pass it in and skip a
    redundant ``VFR_HUD`` fetch. Widget callers omit the argument and
    still get a fresh depth. The sentinel default distinguishes "no
    argument passed" from an intentional ``depth_m=None``.

    ``use_heartbeat_cache`` lets the surf-track tick reuse a HEARTBEAT
    within :data:`_HEARTBEAT_CACHE_TTL_S` -- HEARTBEAT is a 1 Hz message
    so a 10 Hz tick refetching it every time is pure waste. The widget
    path leaves it False so every poll is honest.
    """
    if depth_m is _DEPTH_UNSET:
        depth_m = _get_towfish_depth_m()
    hb = (_cached_heartbeat_snapshot() if use_heartbeat_cache
          else _fetch_heartbeat_snapshot())
    return {
        "armed": hb["armed"],
        "custom_mode": hb["custom_mode"],
        "mode_label": hb["mode_label"],
        "depth_m": depth_m,
    }


# --- one-push AWB (RadCam) -------------------------------------------
_awb_last_success_at: datetime | None = None
_awb_last_error: str | None = None


def trigger_awb_once() -> bool:
    """Fire one 'onceAWB=1' at the RadCam via setImageAdjustmentEx.

    Runs in whatever thread called us -- both the manual /optics/awb
    route and the AWB loop take advantage of that: they intentionally
    block for the full HTTP round-trip so a failure surfaces in the
    caller's log/http response. Never raises.

    The camera returns 200 with a JSON body containing ``code``; 0 is
    OK, non-zero (e.g. bad auth) is surfaced as an error string.
    """
    global _awb_last_success_at, _awb_last_error
    try:
        r = requests.post(RADCAM_AWB_URL, json=RADCAM_AWB_BODY, timeout=3)
        if r.status_code == 200:
            # Firmware always returns 200; look at the JSON body's code.
            body_text = (r.text or "").strip()
            code = None
            try:
                code = (r.json() or {}).get("code")
            except Exception:
                pass
            if code is None or code == 0:
                _awb_last_success_at = datetime.now()
                _awb_last_error = None
                logger.info("RadCam AWB (onceAWB=1) OK")
                return True
            _awb_last_error = f"code {code}: {body_text[:120]}"
        else:
            _awb_last_error = f"HTTP {r.status_code}"
    except Exception as e:
        _awb_last_error = str(e)
    logger.warning("RadCam AWB failed: %s", _awb_last_error)
    return False


# Background 2-minute AWB loop that only runs while the transect
# monitor is enabled AND awb_loop_enabled is true.
_awb_thread: threading.Thread | None = None
_awb_stop_event = threading.Event()


def _awb_loop_worker() -> None:
    """Fire AWB once now, then every AWB_LOOP_INTERVAL_S until stopped."""
    logger.info("AWB loop started (interval %.0fs)", AWB_LOOP_INTERVAL_S)
    trigger_awb_once()
    while not _awb_stop_event.wait(AWB_LOOP_INTERVAL_S):
        # Re-check the toggle + monitor state each tick so a config
        # change immediately halts the timer.
        if not awb_loop_enabled:
            break
        if _transect_monitor is None or _transect_monitor.state == "disabled":
            break
        trigger_awb_once()
    logger.info("AWB loop stopped")


def _start_awb_loop_if_wanted() -> None:
    """Spin up the AWB loop iff transect is enabled + toggle is on."""
    global _awb_thread
    if not awb_loop_enabled:
        return
    if _transect_monitor is None or _transect_monitor.state == "disabled":
        return
    if _awb_thread is not None and _awb_thread.is_alive():
        return
    _awb_stop_event.clear()
    _awb_thread = threading.Thread(
        target=_awb_loop_worker, name="radcam-awb-loop", daemon=True,
    )
    _awb_thread.start()


def _stop_awb_loop() -> None:
    """Signal the AWB loop to exit. Idempotent."""
    global _awb_thread
    if _awb_thread is None:
        return
    _awb_stop_event.set()
    _awb_thread.join(timeout=3.0)
    _awb_thread = None


def _apply_awb_loop_state_change() -> None:
    """React to a config change or transect state change.

    Called from three places: /config POST, /transect/enable, /transect/
    disable. Starts or stops the background timer to match the new
    (awb_loop_enabled, transect state) tuple.
    """
    if awb_loop_enabled and (
        _transect_monitor is not None and _transect_monitor.state != "disabled"
    ):
        _start_awb_loop_if_wanted()
    else:
        _stop_awb_loop()


# --- depth-jog thrust hold thread ------------------------------------
#
# ArduSub's RC3 override needs to be refreshed at ~5 Hz or the autopilot
# considers the override stale. We front the widget's button holds with a
# backend thread so a dropped browser event still times out (i.e. the
# thrust stops even if the client goes away).
#
# Three writers share this path: the widget's operator hold (source
# ``"operator"``), the surf-track controller (source ``"surftrack"``),
# and the MANUAL-mode launch guard (source ``"launch_guard"``).
# The launch guard has highest priority because its full-up command is a
# bottom-strike interlock. Otherwise operator wins outright -- any operator
# hit while surf-track is
# commanding RC3 replaces the command and starts the operator cooldown,
# during which surf-track refuses to write. This means the arrows can
# always take back the stick, and it means a brushed button briefly
# suspends surf-track rather than silently disengaging it mid-survey.
_thrust_thread: threading.Thread | None = None
_thrust_stop_event = threading.Event()
_thrust_direction: str | None = None
_thrust_deadline: float | None = None
_thrust_pwm: int = Z_PWM_NEUTRAL
_thrust_source: str | None = None  # operator | surftrack | autoright | launch_guard | None
# RC2 (roll stick) override held alongside RC3, or None to leave RC2
# alone. Only the auto-righting drill sets it.
_thrust_roll_pwm: int | None = None
# Monotonic timestamp of the last operator hit. Surf-track refuses to
# write for ``SURF_OPERATOR_COOLDOWN_S`` after this, so an operator
# UP/DOWN gets a clean handoff back to ALT_HOLD before the controller
# tries to grab the stick again.
_thrust_operator_last_hit: float | None = None
_thrust_lock = threading.Lock()
# Rolling release watchdog. Every /vehicle/thrust POST pushes the deadline
# this many seconds into the future; the frontend re-hits the route every
# ~200 ms while a button is held, so a live hold keeps extending itself
# indefinitely. If the posts stop -- released button, tab close, or a
# flaky link that swallowed the stop -- the override falls back to neutral
# within this window and AltHold retakes depth. 3 s tolerates a brief comms
# gap without pinning the vehicle in descend the way the 651 s hold in the
# towfish 00000061 log did.
_THRUST_KEEPALIVE_S = 3.0
# The RC3 override needs at least ~5 Hz to stay fresh from the
# autopilot's point of view, but writing at 10 Hz matches the
# controller's tick rate so a 10 Hz update from :meth:`_tick` is not
# silently coalesced away by a slower sender. Manual jog holds are
# happy at the higher rate too -- ArduSub replaces the pending override
# on each write, so the extra frames are near-idempotent.
_THRUST_REFRESH_HZ = 10.0
# How many neutral frames to send before releasing the override. See
# _thrust_worker for why a bare release is not enough on this vehicle. More
# than one purely so a dropped packet can't leave the jog latched.
_THRUST_NEUTRAL_FRAMES = 3
_THRUST_NEUTRAL_GAP_S = 0.1


def _thrust_worker() -> None:
    """Push RC3 override at ~5 Hz until the deadline lapses or stop is set."""
    global _thrust_direction, _thrust_deadline, _thrust_source, _thrust_roll_pwm
    writer = get_default_writer()
    period = 1.0 / _THRUST_REFRESH_HZ
    logger.info("Thrust jog thread started")
    roll_used = False
    while not _thrust_stop_event.is_set():
        with _thrust_lock:
            deadline = _thrust_deadline
            pwm = _thrust_pwm
            roll_pwm = _thrust_roll_pwm
        if deadline is None or time.monotonic() >= deadline:
            # Clear the caller-facing state now that the override is
            # about to be released. Without this the /status snapshot
            # would keep reporting the last direction/source until the
            # next command arrived.
            with _thrust_lock:
                _thrust_direction = None
                _thrust_deadline = None
                _thrust_source = None
                _thrust_roll_pwm = None
            break
        channels = {Z_CHANNEL: pwm}
        if roll_pwm is not None:
            channels[AUTORIGHT_ROLL_CHANNEL] = roll_pwm
            roll_used = True
        writer.rc_channels_override(channels)
        _thrust_stop_event.wait(period)
    # Centre the stick *before* letting go of it. A bare release asks
    # ArduPilot to fall back to real RC input, but the towfish flies with no
    # receiver -- RC_CHANNELS reports chancount 0 -- so there is nothing to
    # fall back to and the channel just keeps whatever the override last
    # wrote. Releasing straight out of a jog therefore latched RC3 at the jog
    # PWM indefinitely: one button tap left the dive planes deflected and the
    # autopilot holding a descend command that outlived the button, the tab
    # and the keep-alive. Writing neutral first means the value left latched
    # is a centred stick; the release afterwards keeps us from owning the
    # channel forever.
    try:
        neutral = {Z_CHANNEL: Z_PWM_NEUTRAL}
        if roll_used:
            # Same latch problem on the roll stick the drill used.
            neutral[AUTORIGHT_ROLL_CHANNEL] = Z_PWM_NEUTRAL
        for _ in range(_THRUST_NEUTRAL_FRAMES):
            writer.rc_channels_override(neutral)
            time.sleep(_THRUST_NEUTRAL_GAP_S)
        writer.rc_channels_override({})
    except Exception:
        logger.debug("rc release on thrust exit failed", exc_info=True)
    logger.info("Thrust jog thread exited")


def _start_thrust_thread_if_needed() -> None:
    global _thrust_thread
    if _thrust_thread is not None and _thrust_thread.is_alive():
        return
    _thrust_stop_event.clear()
    _thrust_thread = threading.Thread(
        target=_thrust_worker, name="vehicle-thrust-jog", daemon=True,
    )
    _thrust_thread.start()


def _stop_thrust_thread() -> None:
    global _thrust_thread, _thrust_direction, _thrust_deadline, _thrust_source
    global _thrust_roll_pwm
    _thrust_stop_event.set()
    with _thrust_lock:
        _thrust_direction = None
        _thrust_deadline = None
        _thrust_source = None
        _thrust_roll_pwm = None
    if _thrust_thread is not None:
        # Long enough to cover the worker's neutral-then-release tail, so a
        # caller that returns from here knows the stick is actually centred.
        _thrust_thread.join(timeout=2.0)
    _thrust_thread = None


def _set_thrust_command(direction: str | None, pwm: int, source: str,
                        roll_pwm: int | None = None) -> bool:
    """Extend/refresh the RC3 override, or release it.

    ``direction`` is ``"up"``/``"down"``/``None``; ``None`` stops the
    override (short-circuits to ``_stop_thrust_thread``). ``source`` is
    ``"operator"``, ``"surftrack"``, ``"autoright"``, ``"launch_guard"`` or
    ``"calibration"`` (the autotune cards, which yield to every other
    source but surf-track).
    ``roll_pwm`` also holds RC2 (the roll stick); only the auto-righting
    drill uses it.

    The launch guard wins over the operator and surf-track whenever it is
    active, so an operator DOWN cannot defeat the shore-launch interlock.
    The one exception is auto-righting: its drill deliberately flies
    MANUAL with the stick at neutral plus roll stick, so the guard stands
    down for the whole rescue (it would otherwise pin full up and no roll,
    the drill the simulator found ~20x worse). Otherwise operator writes
    replace whatever the automatic loops were doing and stamp
    ``_thrust_operator_last_hit`` so the loops stay off the channel for
    ``SURF_OPERATOR_COOLDOWN_S`` afterwards; automatic writes are refused
    (returned as ``False``) while the operator is holding or in cooldown.
    Auto-righting outranks surf-track the same way.
    """
    global _thrust_direction, _thrust_deadline, _thrust_pwm
    global _thrust_source, _thrust_operator_last_hit, _thrust_roll_pwm
    if direction is None:
        # A source-tagged stop lets the operator's release land without
        # a stale surf-track write immediately reclaiming the channel;
        # surf-track releases only clear its own state.
        with _thrust_lock:
            active_source = _thrust_source
        if source == "operator":
            if active_source == "launch_guard":
                return False
            _stop_thrust_thread()
            with _thrust_lock:
                _thrust_operator_last_hit = time.monotonic()
        elif active_source == source:
            _stop_thrust_thread()
        return True
    if direction not in ("up", "down"):
        return False
    pwm = int(max(Z_PWM_MIN, min(Z_PWM_MAX, pwm)))
    now = time.monotonic()
    with _thrust_lock:
        if source == "operator":
            if (_thrust_source == "launch_guard"
                    and _thrust_deadline is not None
                    and now < _thrust_deadline):
                return False
            _thrust_operator_last_hit = now
            roll_pwm = None
        elif source in ("surftrack", "autoright", "calibration"):
            # An operator hit or cooldown blocks the loop entirely, so
            # it does not have to poll the state before writing -- the
            # write itself checks.
            if (_thrust_source == "operator"
                    and _thrust_deadline is not None
                    and now < _thrust_deadline):
                return False
            if (_thrust_operator_last_hit is not None
                    and now - _thrust_operator_last_hit
                    < SURF_OPERATOR_COOLDOWN_S):
                return False
            if (source in ("surftrack", "calibration")
                    and _thrust_source in ("autoright", "launch_guard")
                    and _thrust_deadline is not None
                    and now < _thrust_deadline):
                return False
            if (source == "surftrack" and _thrust_source == "calibration"
                    and _thrust_deadline is not None
                    and now < _thrust_deadline):
                return False
        elif source == "launch_guard":
            if _autoright.is_active():
                return False
            roll_pwm = None
        else:
            return False
        _thrust_direction = direction
        _thrust_pwm = pwm
        _thrust_source = source
        _thrust_roll_pwm = (None if roll_pwm is None else
                            int(max(Z_PWM_MIN, min(Z_PWM_MAX, roll_pwm))))
        _thrust_deadline = now + _THRUST_KEEPALIVE_S
    _start_thrust_thread_if_needed()
    return True


def _thrust_operator_holding() -> bool:
    """True while the operator holds RC3 or is inside the cooldown after
    their last input."""
    now = time.monotonic()
    with _thrust_lock:
        if (_thrust_source == "operator" and _thrust_deadline is not None
                and now < _thrust_deadline):
            return True
        return (_thrust_operator_last_hit is not None
                and now - _thrust_operator_last_hit < SURF_OPERATOR_COOLDOWN_S)


def get_thrust_status_snapshot() -> dict:
    """Report the depth-jog RC3 override the backend is currently pushing.

    The widget uses this for *live* feedback on the simulated pilot input
    -- it reflects what the autopilot is actually being told, so it stays
    honest even if the button press came from another client or the
    keep-alive is one poll away from timing out. ``direction``/``pwm`` are
    null whenever no override is live (autopilot has the stick back).
    ``source`` tells the widget whether the operator or the surf-track
    loop is driving, so the JOG readout can be prefixed with AUTO when
    it is the loop.
    """
    with _thrust_lock:
        direction = _thrust_direction
        deadline = _thrust_deadline
        pwm = _thrust_pwm
        source = _thrust_source
    active = bool(direction and deadline is not None
                  and time.monotonic() < deadline)
    return {
        "active": active,
        "direction": direction if active else None,
        "pwm": pwm if active else Z_PWM_NEUTRAL,
        "channel": Z_CHANNEL,
        "source": source if active else None,
    }


# --- MANUAL-mode shore-launch lift guard -----------------------------
#
# This winged towfish dives at its passive/disarmed surface position. During
# a shore launch MANUAL is the intentional transit mode, so an armed fish in
# MANUAL must never be allowed to retain neutral/down wing collective. Keep
# RC3 at its full-up endpoint until either condition clears. All writes use
# the shared thrust path above, giving this safety interlock priority over
# widget jog and surf-track commands without creating a second RC3 writer.
_LAUNCH_LIFT_POLL_S = 0.2
# Up, but not full up: in MANUAL RC3 drives the wings directly (1900 put
# both servos on their stops, about 45 deg of wing, far past stall). On
# 4 Dec that load -- and the same at full down -- browned the fish out
# over its 3-4 ohm tether supply. 1640 is about +-175 us at the servos,
# ~16 deg of wing: still a firm lift at the surface, a third of the travel.
LAUNCH_LIFT_PWM = 1640


class LaunchLiftGuard:
    def __init__(self):
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._active = False

    def _tick(self) -> None:
        hb = _cached_heartbeat_snapshot()
        # Auto-righting flies MANUAL on purpose (stick neutral + roll
        # stick); the guard stands down until the rescue is over.
        should_lift = (
            hb.get("armed") is True
            and hb.get("custom_mode") == MODE_MANUAL
            and not _autoright.is_active()
        )
        with self._lock:
            was_active = self._active

        if should_lift:
            _set_thrust_command("up", LAUNCH_LIFT_PWM, source="launch_guard")
            if not was_active:
                logger.warning(
                    "Launch lift guard active: armed MANUAL, RC3 lift (%d)",
                    LAUNCH_LIFT_PWM,
                )
            with self._lock:
                self._active = True
        elif was_active:
            _set_thrust_command(None, Z_PWM_NEUTRAL, source="launch_guard")
            logger.info("Launch lift guard released")
            with self._lock:
                self._active = False

    def _run(self) -> None:
        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception:
                logger.warning("Launch lift guard tick failed", exc_info=True)
            self._stop_event.wait(_LAUNCH_LIFT_POLL_S)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run, name="launch-lift-guard", daemon=True,
        )
        self._thread.start()

    def snapshot(self) -> dict:
        with self._lock:
            active = self._active
        return {
            "active": active,
            "pwm": LAUNCH_LIFT_PWM if active else Z_PWM_NEUTRAL,
            "condition": "armed_manual",
        }


_launch_lift_guard = LaunchLiftGuard()


# --- Surf-track altitude-hold controller -----------------------------
#
# A backend "flight mode" the widget can turn on. It reads the boat's Ping
# sounding as a lookahead (the boat leads the fish by the layback), computes
# the depth the fish should be at once it reaches that patch of bottom, and
# biases RC3 through the shared thrust path so the autopilot -- which must
# be in ALT_HOLD -- carries the fish to that depth. Inside the deadband it
# lets go of RC3 and ALT_HOLD's own depth hold keeps the fish put.
#
# The controller does *not* open its own RC3 override: everything goes
# through :func:`_set_thrust_command` with ``source="surftrack"``, which is
# how it stays cooperative with the operator's UP/DOWN buttons. An operator
# hit briefly suspends the loop rather than disengaging it, so a brushed
# touchscreen button cannot silently kill the mode mid-survey.


# Fixed on-disk cadence for the surf-track CSV. Two rows per second is
# enough to reconstruct the controller's behaviour after the fact
# without producing a 30 MB file per hour once the tick rate went to
# 10 Hz.
_SURF_LOG_HZ = 2.0
_SURF_LOG_DECIMATION = 5  # ticks per row at SURF_TICK_S = 0.1


# Columns for surftrack_YYYYMMDD.csv. Documented once so both the
# writer and the header line refer to the same list.
_SURF_LOG_HEADER = [
    'utc_iso', 'mono_s', 'tick_count', 'event', 'state', 'hold_reason',
    'target_altitude_m', 'altitude_m', 'fish_depth_m',
    'bottom_ahead_m', 'bottom_delayed_m', 'tow_delay_s',
    'commanded_depth_m', 'depth_ceiling_m', 'ceiling_limited', 'error_m',
    'rc3_pwm', 'rc3_frac', 'rc3_source',
    'boat_speed_ms', 'roll_deg', 'pitch_deg',
    'mode_label', 'armed',
    # Appended so positional readers of older files stay valid.
    'autoright_state', 'down_gate', 'wing_collective_us',
]


class SurfTrackLogger:
    """Time-stamped surf-track trace, one file per survey day.

    Decoupled from the tick rate: at 10 Hz control the tick fires 20
    ``log_tick`` calls a second but only every fifth one becomes a
    row, matching :data:`_SURF_LOG_HZ`. ``log_event`` writes
    unconditionally so an operator target nudge (or a state change)
    is always in the trace, even if it lands between two decimated
    rows.

    Not thread-safe against concurrent tick + event writers *inside a
    single logger*; the controller only calls one at a time (event on
    ``set_target_altitude_m``, tick under ``_lock`` in ``_tick``).
    """

    def __init__(self) -> None:
        self._file = None
        self._writer = None
        self._path: str | None = None
        self._on_usb = False
        self._tick_count = 0

    def _resolve_path(self) -> tuple[str | None, bool]:
        """Return ``(csv_path, on_usb)`` for today's log, or (None, False)."""
        try:
            out_dir, on_usb = _resolve_recording_dir(
                subfolder=_survey_day_subfolder())
        except Exception as e:
            logger.warning("Surf-track log dir resolve failed: %s", e)
            return None, False
        try:
            os.makedirs(out_dir, exist_ok=True)
        except Exception as e:
            logger.warning("Surf-track log dir create failed: %s", e)
            return None, on_usb
        path = os.path.join(out_dir,
                            f"surftrack_{datetime.now():%Y%m%d}.csv")
        return path, on_usb

    def start(self) -> None:
        if self._file is not None:
            return
        path, on_usb = self._resolve_path()
        if not path:
            return
        try:
            already = os.path.exists(path) and os.path.getsize(path) > 0
            self._file = open(path, 'a', newline='')
            self._writer = csv.writer(self._file)
            if not already:
                self._writer.writerow(_SURF_LOG_HEADER)
            self._path = path
            self._on_usb = on_usb
            self._tick_count = 0
            logger.info("Surf-track log opened at %s", path)
        except Exception as e:
            logger.warning("Surf-track log open failed: %s", e)
            self._file = None
            self._writer = None
            self._path = None

    def stop(self) -> None:
        f = self._file
        self._file = None
        self._writer = None
        self._path = None
        self._tick_count = 0
        if f is not None:
            try:
                f.flush()
                f.close()
            except Exception as e:
                logger.debug("Surf-track log close failed: %s", e)

    def _write(self, row: list) -> None:
        w = self._writer
        f = self._file
        if w is None or f is None:
            return
        try:
            w.writerow(row)
            f.flush()
        except Exception as e:
            logger.debug("Surf-track log write failed: %s", e)

    def _row(self, *, event: str, snap: dict, extras: dict) -> list:
        """Build one row from a controller snapshot + per-tick extras."""
        def num(value, fmt):
            return format(value, fmt) if isinstance(value, (int, float)) else ""
        now_utc = datetime.now(timezone.utc).isoformat()
        return [
            now_utc,
            f"{time.monotonic():.3f}",
            self._tick_count,
            event,
            snap.get('state') or "",
            snap.get('hold_reason') or "",
            num(snap.get('target_altitude_m'), '.2f'),
            num(snap.get('altitude_m'), '.2f'),
            num(snap.get('fish_depth_m'), '.2f'),
            num(snap.get('bottom_ahead_m'), '.2f'),
            num(snap.get('bottom_delayed_m'), '.2f'),
            num(extras.get('tow_delay_s'), '.2f'),
            num(snap.get('commanded_depth_m'), '.2f'),
            num(snap.get('depth_ceiling_m'), '.2f'),
            "1" if snap.get('ceiling_limited') else "0",
            num(snap.get('error_m'), '.3f'),
            num(extras.get('rc3_pwm'), 'd') if isinstance(extras.get('rc3_pwm'), int)
                else "",
            num(extras.get('rc3_frac'), '.3f'),
            extras.get('rc3_source') or "",
            num(extras.get('boat_speed_ms'), '.2f'),
            num(extras.get('roll_deg'), '.1f'),
            num(extras.get('pitch_deg'), '.1f'),
            extras.get('mode_label') or "",
            "1" if extras.get('armed') else "0",
            extras.get('autoright_state') or "",
            snap.get('down_gate') or "",
            num(snap.get('wing_collective_us'), '.0f'),
        ]

    def log_tick(self, snap: dict, extras: dict) -> None:
        """Called once per controller tick. Writes on the decimated cadence."""
        if self._writer is None:
            return
        self._tick_count += 1
        if self._tick_count % _SURF_LOG_DECIMATION == 0:
            self._write(self._row(event="", snap=snap, extras=extras))

    def log_event(self, event: str, snap: dict, extras: dict | None = None) -> None:
        """Write an off-cadence row: target change, state transition, ..."""
        if self._writer is None:
            return
        self._write(self._row(event=event, snap=snap, extras=extras or {}))


class SurfTrackController:
    """Altitude-over-bottom hold. States: disabled / tracking / holding.

    ``holding`` means every condition for automatic control is *not*
    currently satisfied. In that state the controller releases its
    surf-track RC3 override and leaves the vehicle in ALT_HOLD, so the
    autopilot holds whatever depth it last had. It resumes tracking only
    once every condition has been satisfied continuously for
    ``SURF_RESUME_DEBOUNCE_S`` -- flicker on the bottom-lock therefore
    cannot chatter the loop.

    Auto-righting is a separate controller (:class:`AutoRightController`)
    that runs whether or not this one is enabled. While it is flying the
    fish this loop holds with reason ``autoright`` and stays off RC3;
    afterwards it resumes on its own debounce. There is no attitude-
    triggered climb anywhere; attitude only ever blocks down commands
    (see the dive gates).
    """

    def __init__(self):
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        # Trace writer. Only writes while the controller is enabled;
        # a shared logger object across enable/disable cycles keeps the
        # file open for the whole survey day.
        self._logger = SurfTrackLogger()
        # Public snapshot fields (all read under _lock).
        self.state = "disabled"     # 'disabled' | 'tracking' | 'holding'
        self.hold_reason: str | None = None
        self.last_event: str | None = None
        self.last_event_at: datetime | None = None
        # Rolling readouts for the widget so it can display what the
        # loop is *actually seeing* alongside the commanded target.
        self._last_fish_depth_m: float | None = None
        self._last_bottom_ahead_m: float | None = None
        self._last_bottom_delayed_m: float | None = None
        self._last_altitude_m: float | None = None
        self._last_error_m: float | None = None
        self._last_command: dict | None = None
        self._last_boat_speed_ms: float | None = None
        # Wing collective in us from neutral (+ = down), or None when
        # SERVO_OUTPUT_RAW is unavailable / the outputs read 0 (disarmed).
        self._last_wing_collective_us: float | None = None
        # Effective ceiling depth and whether the last raw target had
        # to be clamped by it. Exposed via the snapshot so the widget
        # can tell the operator "commanding shallower than the terrain
        # asked for" instead of quietly capping.
        self._last_depth_ceiling_m: float | None = None
        self._last_ceiling_limited: bool = False
        # Internal state.
        #
        # Two depths, split so the terrain and output halves of the
        # loop decouple: :data:`_raw_target_depth_m` is recomputed only
        # when a new sounding arrives (see :data:`_last_sounding_id`),
        # while :data:`_target_depth_m` slews toward it *every tick* at
        # :data:`SURF_TARGET_SLEW_MPS`. Before the split both depths
        # were the same field and every tick reran the geometry with
        # the same sounding, which either wasted work at 10 Hz or
        # produced a step change at 2 Hz.
        self._raw_target_depth_m: float | None = None
        self._target_depth_m: float | None = None
        # Freshness stamp of the sounding that fed ``_raw_target_depth_m``.
        # Compared against :meth:`SonarHistory.last_update_id` to decide
        # whether the terrain half of the tick has anything new to do.
        self._last_sounding_id = None
        self._last_tick_ts: float | None = None
        # Monotonic timestamp at which all hold conditions first cleared,
        # or None while any condition still fails. See _tick.
        self._hold_ok_since: float | None = None
        self._last_roll_deg: float | None = None
        self._last_pitch_deg: float | None = None  # logged only, never acted on
        # True once SURF TRACK has climbed the fish to the surface
        # because the terrain asked for less than SURF_SURFACE_DEPTH_M.
        self._parked_at_surface = False
        # Which dive gate (if any) refused a down command this tick.
        self._last_down_gate_reason: str | None = None
        # NAMED_VALUE_FLOAT mirror into the fish BIN. Posted from a
        # worker thread so a slow mavlink2rest cannot stretch the tick.
        self._bin_queue: queue.Queue = queue.Queue(maxsize=64)
        self._bin_thread: threading.Thread | None = None
        self._bin_tick = 0
        self._bin_last_state_code: int | None = None

    # -- lifecycle -----------------------------------------------------
    def enable(self) -> None:
        with self._lock:
            if self.state != "disabled":
                return
            self._stop_event.clear()
            # First tick will pick the real starting state based on
            # sonar/mode; entering as 'tracking' lets the loop engage
            # immediately when the conditions are already good, without
            # burning the 2 s debounce every time it is turned on.
            self.state = "tracking"
            self.hold_reason = None
            self._hold_ok_since = None
            self._raw_target_depth_m = None
            self._target_depth_m = None
            self._last_sounding_id = None
            self._last_tick_ts = None
            self._last_command = None
            self._last_down_gate_reason = None
            self._parked_at_surface = False
            self._note("enabled")
        # Open (or re-open) the trace file *before* starting the
        # thread so the very first tick has somewhere to log.
        self._logger.start()
        try:
            self._logger.log_event("enabled", self._snapshot_locked(), {})
        except Exception:
            logger.debug("Surf-track log event 'enabled' failed", exc_info=True)
        if self._bin_thread is None or not self._bin_thread.is_alive():
            self._bin_thread = threading.Thread(
                target=self._bin_worker, name="surftrack-nval", daemon=True,
            )
            self._bin_thread.start()
        self._thread = threading.Thread(
            target=self._run, name="surftrack", daemon=True,
        )
        self._thread.start()

    def disable(self) -> None:
        with self._lock:
            if self.state == "disabled":
                return
            self._stop_event.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        # Release any surf-track override we still hold. Operator
        # writes are untouched: _set_thrust_command with source
        # ``surftrack`` only clears state that also carries the
        # surftrack tag.
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="surftrack")
        with self._lock:
            self._thread = None
            self.state = "disabled"
            self.hold_reason = None
            self._raw_target_depth_m = None
            self._target_depth_m = None
            self._last_sounding_id = None
            self._last_command = None
            self._last_down_gate_reason = None
            self._parked_at_surface = False
            self._note("disabled")
            snap_for_log = self._snapshot_locked()
        self._queue_bin_values(snap_for_log, force=True)
        try:
            self._logger.log_event("disabled", snap_for_log, {})
        except Exception:
            logger.debug("Surf-track log event 'disabled' failed", exc_info=True)
        self._logger.stop()

    def set_target_altitude_m(self, target: float) -> float:
        """Persist a new goal altitude, clamped to the configured band."""
        global surf_target_altitude_m
        clamped = _sanitize_surf_target_altitude_m(target)
        surf_target_altitude_m = clamped
        _persist_config()
        with self._lock:
            self._note(f"target={clamped:.2f} m")
            snap = self._snapshot_locked()
        # Off-cadence trace row so the operator's nudge shows up
        # separately from the 2 Hz decimated stream. Only writes when
        # the logger is open (i.e. controller currently enabled) --
        # persisting the target while disabled still writes config.
        try:
            self._logger.log_event(
                f"target_set={clamped:.2f}", snap, {})
        except Exception:
            logger.debug("Surf-track log event 'target_set' failed",
                         exc_info=True)
        return clamped

    # -- background loop ----------------------------------------------
    def _run(self) -> None:
        logger.info("Surf-track controller started")
        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception:
                logger.exception("SurfTrackController tick failed")
            self._stop_event.wait(SURF_TICK_S)
        logger.info("Surf-track controller exited")

    def _tick(self) -> None:
        now = time.monotonic()

        fish_depth = _get_towfish_depth_m()
        # Attitude is read once per tick so the inversion watch, the
        # roll dive gate and the CSV trace share one fetch.
        attitude = get_towfish_attitude() or {}
        latest = _sonar_history.latest(SURF_SONAR_MAX_AGE_S)
        # Freshness stamp of the newest accepted sounding. Compared
        # against ``_last_sounding_id`` below so the terrain half of
        # the tick only recomputes when a new packet has actually
        # arrived; the attitude/output half still runs every tick.
        sounding_id = _sonar_history.last_update_id()
        # The seabed under the fish is only read here for the *reported*
        # altitude (the same lookup EXIF and the widget use); the control
        # loop itself steers on ``latest`` above, a look-ahead, not on
        # the fish's present altitude.
        reported_altitude, alt_detail = compute_towfish_altitude(fish_depth)
        speed = _sonar_history.latest_speed_ms()
        # Reuse ``fish_depth`` and let the snapshot reuse a cached
        # HEARTBEAT: the tick runs up to 10 Hz but HEARTBEAT is 1 Hz and
        # VFR_HUD was already fetched two lines up. Without these two
        # arguments every tick did two extra HTTP GETs.
        veh = get_vehicle_status_snapshot(depth_m=fish_depth,
                                          use_heartbeat_cache=True)
        armed = veh.get("armed")
        custom_mode = veh.get("custom_mode")
        wing_collective = _wing_collective_us(_servo_output_message())

        bottom_ahead: float | None = None
        if latest is not None:
            bottom_ahead = latest[0]
            if surf_lookahead == "shallowest":
                ahead = _sonar_history.shallowest_ahead(SURF_LOOKAHEAD_PAD_S)
                if ahead is not None:
                    bottom_ahead = min(bottom_ahead, ahead)
        delayed_bottom = alt_detail["sonar_depth_m"]

        # Which hold conditions are currently satisfied? Order matters
        # only for the reason string -- the earliest match wins so the
        # widget shows the most fundamental problem (no depth beats a
        # stale sonar, a disarmed vehicle beats a slow boat, etc).
        reason: str | None = None
        if _autoright.is_active():
            reason = "autoright"
        elif fish_depth is None:
            reason = "no_depth"
        elif (fish_depth <= SURF_SURFACE_DEPTH_M
              and not self._may_leave_surface(bottom_ahead)):
            reason = "at_surface"
        elif armed is not True:
            reason = "disarmed"
        elif custom_mode != MODE_ALT_HOLD:
            reason = "mode_not_alt_hold"
        elif latest is None:
            reason = "sonar_stale"
        elif speed is None or speed < SURF_MIN_TOW_SPEED_MS:
            reason = "not_underway"
        elif bottom_ahead is not None and bottom_ahead < fish_depth:
            reason = "geometry_insane"

        roll_deg = attitude.get('roll') if attitude else None
        pitch_deg = attitude.get('pitch') if attitude else None

        with self._lock:
            self._last_fish_depth_m = fish_depth
            self._last_bottom_ahead_m = bottom_ahead
            self._last_bottom_delayed_m = delayed_bottom
            self._last_altitude_m = reported_altitude
            self._last_roll_deg = roll_deg
            self._last_pitch_deg = pitch_deg
            self._last_boat_speed_ms = speed
            self._last_wing_collective_us = wing_collective

            do_release = False
            do_command = None
            if reason is not None:
                # Conditions failing: enter/stay in holding. Reset both
                # target depths and forget the last sounding id so a
                # resume starts from where the fish is with a fresh
                # geometry pass rather than a stale commanded depth.
                self._hold_ok_since = None
                if self.state != "holding":
                    self._note(f"hold: {reason}")
                self.state = "holding"
                self.hold_reason = reason
                self._raw_target_depth_m = None
                self._target_depth_m = None
                self._last_sounding_id = None
                self._last_command = None
                self._last_tick_ts = now
                self._last_down_gate_reason = None
                # Fall through to release RC3 outside the lock.
                do_release = True
            else:
                # Conditions ok. If we were holding, wait out the
                # debounce so a flickering bottom lock does not chatter.
                if self.state == "holding":
                    if self._hold_ok_since is None:
                        self._hold_ok_since = now
                    if now - self._hold_ok_since < SURF_RESUME_DEBOUNCE_S:
                        self._last_tick_ts = now
                        # Still debouncing; stay released.
                        do_release = True
                    else:
                        self._note("tracking")
                        self.state = "tracking"
                        self.hold_reason = None
                        self._hold_ok_since = None
                        # Seed the slew target from the fish's current
                        # depth so we ramp from where it is rather than
                        # from a stale commanded depth, and drop the
                        # sounding id so the terrain half refreshes on
                        # this same tick.
                        self._target_depth_m = fish_depth
                        self._last_sounding_id = None
                        do_release, do_command = self._plan_command(
                            now, fish_depth, bottom_ahead, sounding_id, speed)
                else:
                    # Steady state tracking.
                    self._hold_ok_since = None
                    do_release, do_command = self._plan_command(
                        now, fish_depth, bottom_ahead, sounding_id, speed)
                    self.hold_reason = self._last_down_gate_reason

        # RC3 writes happen outside the state lock so a slow HTTP call
        # cannot block the widget's status poll.
        if do_release:
            _set_thrust_command(None, Z_PWM_NEUTRAL, source="surftrack")
        elif do_command is not None:
            ok = _set_thrust_command(do_command["direction"],
                                     do_command["pwm"],
                                     source="surftrack")
            if not ok:
                # Operator has the stick (or cooldown active). Not an
                # error while tracking -- record it so the widget can
                # show why the loop's command is not landing.
                with self._lock:
                    self._last_command = None
                    self._note("suspended: operator")

        # Trace row. Snapshotted after the RC3 write so the row
        # reflects whether that write actually landed (an operator
        # veto has already flipped ``_last_command`` back to None).
        with self._lock:
            snap = self._snapshot_locked()
            last_cmd = self._last_command or {}
        self._queue_bin_values(snap)
        try:
            extras = {
                "tow_delay_s": alt_detail["tow_delay_s"],
                "rc3_pwm": last_cmd.get('pwm'),
                "rc3_frac": last_cmd.get('frac'),
                "rc3_source": ("surftrack" if last_cmd else
                               ("release" if do_release else None)),
                "boat_speed_ms": speed,
                "roll_deg": attitude.get('roll'),
                "pitch_deg": attitude.get('pitch'),
                "mode_label": veh.get('mode_label'),
                "armed": armed,
                "autoright_state": _autoright.snapshot().get("state"),
            }
            self._logger.log_tick(snap, extras)
        except Exception:
            logger.debug("Surf-track log_tick failed", exc_info=True)

    def _plan_command(self, now, fish_depth, bottom_ahead, sounding_id, speed):
        """Compute the RC3 command for this tick under normal tracking.

        Runs while holding ``self._lock``. Returns ``(do_release, command)``
        where ``command`` is ``None`` inside the deadband (RC3 released
        so ALT_HOLD does the fine hold) or ``{"direction","pwm","frac"}``
        outside it.

        The tick has two halves that run at different effective rates:

        * *Terrain half* -- recomputes :data:`_raw_target_depth_m` from
          the sounding, altitude offset and target altitude. Gated on
          ``sounding_id`` differing from the last one we consumed, so
          at 10 Hz on a ~5 Hz sounding stream (4 Nov boat log) this
          fires on roughly every other tick.
        * *Output half* -- slews :data:`_target_depth_m` toward the
          latest raw target at split up/down rates, computes the
          error against :data:`fish_depth`, and drives RC3. Runs
          every tick because attitude and depth do change at 10 Hz
          even when the sounding does not.

        Down commands pass through the dive gates (:meth:`_dive_gate`):
        a slow boat, a recent stall, saturated wings or a large roll
        each refuse *down* and pin the commanded depth to the fish. None
        of them ever commands up -- they only stop the loop asking for
        depth the vehicle cannot safely take.
        """
        dt = SURF_TICK_S
        if self._last_tick_ts is not None:
            dt = max(0.0, min(1.0, now - self._last_tick_ts))
        self._last_tick_ts = now
        self._last_down_gate_reason = None

        # Terrain half: recompute the raw target only when we have a
        # new sounding. ``sounding_id`` is None when the ring buffer
        # was empty at last accept -- in that case we keep whatever
        # raw target we had, which is fine because ``latest`` returned
        # a valid ``bottom_ahead`` above.
        ceiling = _effective_depth_ceiling_m()
        self._last_depth_ceiling_m = ceiling
        if (sounding_id is not None
                and sounding_id != self._last_sounding_id):
            raw_target = (bottom_ahead - altitude_offset_m
                          - surf_target_altitude_m)
            # Hard clamp. Even a wildly stale/insane sounding cannot
            # push the commanded depth past this envelope, and the
            # tether length now squeezes the operator's own cap.
            clamped = max(SURF_SURFACE_DEPTH_M, min(ceiling, raw_target))
            self._last_ceiling_limited = clamped < raw_target
            self._raw_target_depth_m = clamped
            self._last_sounding_id = sounding_id
            if raw_target <= SURF_SURFACE_DEPTH_M:
                self._parked_at_surface = True
            elif fish_depth > SURF_SURFACE_DEPTH_M + 1.0:
                self._parked_at_surface = False
        elif self._raw_target_depth_m is None:
            # First tick after enable, before a sounding has been
            # consumed. Seed from the current sounding without stamping
            # the id -- so the next fresh publication still triggers a
            # recompute.
            raw_target = (bottom_ahead - altitude_offset_m
                          - surf_target_altitude_m)
            clamped = max(SURF_SURFACE_DEPTH_M, min(ceiling, raw_target))
            self._last_ceiling_limited = clamped < raw_target
            self._raw_target_depth_m = clamped

        if self._target_depth_m is None:
            self._target_depth_m = fish_depth
        # Output half: slew-limit the commanded depth toward the raw
        # target every tick, at different rates for up vs down. Down
        # is the direction that fights drag and stalls the vehicle,
        # so it moves slower; up is essentially free.
        delta = self._raw_target_depth_m - self._target_depth_m
        if delta >= 0:
            max_step = SURF_TARGET_SLEW_DOWN_MPS * dt
        else:
            max_step = SURF_TARGET_SLEW_UP_MPS * dt
        if abs(delta) > max_step:
            delta = math.copysign(max_step, delta)
        self._target_depth_m += delta

        error = self._target_depth_m - fish_depth  # +ve => go deeper

        if error > 0:
            gate = self._dive_gate(now, speed)
            if gate is not None:
                self._last_down_gate_reason = gate
                if gate != "too_slow_to_dive":
                    # Pin the commanded depth to the fish so the slew
                    # restarts from here once the gate clears, rather
                    # than lunging at a target that ran ahead.
                    self._target_depth_m = min(self._target_depth_m,
                                               fish_depth)
                self._last_error_m = self._target_depth_m - fish_depth
                self._last_command = None
                return True, None
        self._last_error_m = error

        if abs(error) <= surf_deadband_m:
            self._last_command = None
            return True, None

        direction = "down" if error > 0 else "up"
        raw_frac = abs(error) / max(surf_full_scale_error_m, 1e-6)
        frac = max(SURF_MIN_FRAC, min(1.0, raw_frac))
        # Proportional from 1500, or from the edge of ArduSub's stick
        # dead zone (surf_stick_skip_deadzone), out to the jog PWM.
        dz = SURF_STICK_DEADZONE_US if surf_stick_skip_deadzone else 0
        if direction == "up":
            span = max(0, jog_up_pwm - Z_PWM_NEUTRAL - dz)
            pwm = int(round(Z_PWM_NEUTRAL + dz + span * frac))
        else:
            span = max(0, Z_PWM_NEUTRAL - jog_down_pwm - dz)
            pwm = int(round(Z_PWM_NEUTRAL - dz - span * frac))
        pwm = max(Z_PWM_MIN, min(Z_PWM_MAX, pwm))
        cmd = {"direction": direction, "pwm": pwm,
               "frac": round(frac, 3)}
        self._last_command = cmd
        return False, cmd

    def _may_leave_surface(self, bottom_ahead):
        """True when the bottom ahead is deep enough to track below the
        surface, however the fish came to be there."""
        if not surf_resume_from_surface:
            return False
        if bottom_ahead is None:
            return False
        want = bottom_ahead - altitude_offset_m - surf_target_altitude_m
        return want >= SURF_SURFACE_DEPTH_M + SURF_SURFACE_RESUME_MARGIN_M

    def _dive_gate(self, now, speed):
        """Return the reason a down command is refused right now, or None.

        Called while holding ``self._lock``. Every gate reads state
        already gathered this tick (boat speed, roll, wing collective).
        Pitch is deliberately not consulted.
        """
        if speed is None or speed < SURF_MIN_DOWN_SPEED_MS:
            return "too_slow_to_dive"
        if (self._last_wing_collective_us is not None
                and self._last_wing_collective_us >= SURF_WING_SAT_US):
            return "wings_saturated"
        roll = self._last_roll_deg
        if (isinstance(roll, (int, float))
                and abs(roll) > SURF_DIVE_BLOCK_ROLL_DEG):
            return "roll_dive_block"
        return None

    # -- dataflash mirror ----------------------------------------------
    def _queue_bin_values(self, snap: dict, force: bool = False) -> None:
        """Queue the NAMED_VALUE_FLOAT mirror: 2 Hz, plus every state change."""
        code = SURF_BIN_STATE_CODES.get(snap.get("state"), -1)
        self._bin_tick += 1
        changed = code != self._bin_last_state_code
        if not (force or changed
                or self._bin_tick % _SURF_LOG_DECIMATION == 0):
            return
        self._bin_last_state_code = code
        cmd = snap.get("command") or {}
        values = [
            ("ST_STATE", code),
            ("ST_GATE", SURF_BIN_GATE_CODES.get(snap.get("down_gate"), -1)),
            ("ST_TGT", snap.get("commanded_depth_m")),
            ("ST_ALT", snap.get("altitude_m")),
            ("ST_RC3", cmd.get("pwm", Z_PWM_NEUTRAL)),
        ]
        for name, value in values:
            if not isinstance(value, (int, float)):
                value = -1.0
            try:
                self._bin_queue.put_nowait((name, float(value)))
            except queue.Full:
                return

    def queue_named_values(self, values) -> None:
        """Queue ``(name, value)`` pairs on the NAMED_VALUE_FLOAT mirror.

        For other controllers (auto-righting) to share this rate-limited
        path. Starts the worker if this loop has never been enabled.
        """
        if self._bin_thread is None or not self._bin_thread.is_alive():
            self._bin_thread = threading.Thread(
                target=self._bin_worker, name="surftrack-nval", daemon=True,
            )
            self._bin_thread.start()
        for name, value in values:
            if not isinstance(value, (int, float)):
                value = -1.0
            try:
                self._bin_queue.put_nowait((name, float(value)))
            except queue.Full:
                return

    def _bin_worker(self) -> None:
        while True:
            name, value = self._bin_queue.get()
            try:
                if not get_default_writer().named_value_float(name, value):
                    logger.debug("Surf-track NVAL %s not accepted", name)
            except Exception:
                logger.debug("Surf-track NVAL %s failed", name, exc_info=True)

    # -- diagnostics ---------------------------------------------------
    def _note(self, event: str) -> None:
        """Record a diagnostic event; call while holding ``self._lock``."""
        self.last_event = event
        self.last_event_at = datetime.now()

    def _snapshot_locked(self) -> dict:
        """Same as :meth:`snapshot` but must be called under ``self._lock``.

        Kept separate so an event / tick log call inside the lock does
        not deadlock re-acquiring it. External callers should use
        :meth:`snapshot`.
        """
        def _round(v, n=2):
            return round(v, n) if isinstance(v, (int, float)) else None
        return {
            "enabled": self.state != "disabled",
            "state": self.state,
            "hold_reason": self.hold_reason,
            "down_gate": self._last_down_gate_reason,
            "target_altitude_m": round(surf_target_altitude_m, 2),
            "target_altitude_min_m": SURF_TARGET_ALTITUDE_MIN_M,
            "target_altitude_max_m": SURF_TARGET_ALTITUDE_MAX_M,
            "deadband_m": round(surf_deadband_m, 3),
            "full_scale_error_m": round(surf_full_scale_error_m, 2),
            "max_depth_m": round(surf_max_depth_m, 1),
            "tether_length_m": round(tether_length_m, 1),
            "depth_ceiling_m": _round(self._last_depth_ceiling_m),
            "ceiling_limited": bool(self._last_ceiling_limited),
            "fish_depth_m": _round(self._last_fish_depth_m),
            "bottom_ahead_m": _round(self._last_bottom_ahead_m),
            "bottom_delayed_m": _round(self._last_bottom_delayed_m),
            "altitude_m": _round(self._last_altitude_m),
            "commanded_depth_m": _round(self._target_depth_m),
            "error_m": _round(self._last_error_m, 3),
            "command": self._last_command,
            "roll_deg": _round(self._last_roll_deg, 1),
            "pitch_deg": _round(self._last_pitch_deg, 1),
            "boat_speed_ms": _round(self._last_boat_speed_ms),
            "wing_collective_us": _round(self._last_wing_collective_us, 0),
            "last_event": self.last_event,
            "last_event_at": (self.last_event_at.isoformat()
                              if self.last_event_at else None),
        }

    def snapshot(self) -> dict:
        """JSON-serialisable status for /status."""
        with self._lock:
            return self._snapshot_locked()


def _wing_collective_us(servo_msg: dict) -> float | None:
    """Wing collective in us from neutral (+ = down) from SERVO_OUTPUT_RAW.

    None when either wing output is missing or 0 -- mavlink2rest reports
    motor outputs as 0 while disarmed, which is "unknown", not "neutral".
    """
    if not servo_msg:
        return None
    a = servo_msg.get(f"servo{SURF_WING_SERVO_A}_raw")
    b = servo_msg.get(f"servo{SURF_WING_SERVO_B}_raw")
    if not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
        return None
    if a <= 0 or b <= 0:
        return None
    return ((a - Z_PWM_NEUTRAL) + (Z_PWM_NEUTRAL - b)) / 2.0


_surftrack = SurfTrackController()


def _resume_depth_for(turn_entry_depth_m: float | None) -> float:
    """Descent target after righting: the turn-entry depth, under the ceiling."""
    if not isinstance(turn_entry_depth_m, (int, float)):
        return SURF_RESUME_DEPTH_M
    return max(SURF_RESUME_DEPTH_MIN_M,
               min(_effective_depth_ceiling_m(), turn_entry_depth_m))


def _tow_mission_seq() -> int | None:
    """The tow boat's current mission item (MISSION_CURRENT.seq), or None."""
    mc = _mav_get_message(_tow_mavlink_url('MISSION_CURRENT'))
    seq = (mc or {}).get('seq')
    return seq if isinstance(seq, int) else None


def _wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _descent_min_boat_speed() -> float:
    cal = globals().get("_calibration")
    mission = getattr(cal, "mission_speed", None) if cal is not None else None
    if (isinstance(mission, (int, float)) and mission > 0
            and getattr(cal, "state", "off") not in ("off", "cancelled")):
        return min(SURF_DESCENT_MIN_BOAT_SPEED_MS, mission - CAL_BOAT_SLOW_MPS)
    return SURF_DESCENT_MIN_BOAT_SPEED_MS


def _at_surface(fish_depth) -> bool:
    return (isinstance(fish_depth, (int, float))
            and fish_depth < AUTORIGHT_SURFACE_DEPTH_M)


class AutoRightController:
    """Simulated pilot for an inverted fish, independent of SURF TRACK.

    States: ``disabled`` / ``idle`` / ``waiting`` (rolled past
    :data:`SURF_INVERT_ROLL_DEG`, not yet for :data:`SURF_INVERT_DWELL_S`)
    / ``manual`` (the drill: vertical stick plus roll stick toward upright,
    for a roll-over at depth) / ``stabilize`` (sticks centred: at once for a
    fish rolled over at the surface, or if the drill reaches the surface or
    has not worked in :data:`SURF_RIGHTING_TIMEOUT_S`) / ``descending`` (ALT_HOLD, a ramped
    descent back to the depth the fish had when the boat entered the
    turn). It never enables SURF TRACK: that loop holds while a rescue is
    active and resumes afterwards only if it was already on.

    It also counts tether twist -- the net full rolls -- whenever the
    vehicle is armed, whoever is flying.
    """

    def __init__(self):
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self.state = "disabled"
        self.last_event: str | None = None
        self.last_event_at: datetime | None = None
        self._inverted_since: float | None = None
        # False after a cancelled/failed rescue until the fish has been
        # seen upright again, so the watch does not fight an operator
        # who has taken over an inverted fish.
        self._armed_watch = True
        self._rescue_started_at: float | None = None
        self._phase_since: float | None = None
        self._righted_since: float | None = None
        # Mode the rescue last asked for, when it last sent it, and
        # whether HEARTBEAT has confirmed it yet. Once confirmed, any
        # other mode means the operator changed it.
        self._mode: int | None = None
        self._mode_first_sent: float | None = None
        self._mode_last_sent: float | None = None
        self._mode_confirmed = False
        self._descent_frac = 0.0
        self._resume_depth_m: float | None = None
        self._last_command: dict | None = None
        self._last_tick_ts: float | None = None
        self._last_down_gate_reason: str | None = None
        self._outcome: tuple[str, float] | None = None
        # Boat navigation, polled at AUTORIGHT_NAV_POLL_S.
        self._nav_polled_at: float | None = None
        self._boat_seq: int | None = None
        # Depth at the first waypoint of the latest turn, from the recent
        # upright depths (monotonic_ts, depth_m).
        self._turn_entry_depth_m: float | None = None
        self._turn_entry_at: float | None = None
        self._upright_history: collections.deque = collections.deque()
        # Roll stick direction (+1 right / -1 left), latched for one snap.
        self._roll_dir: int | None = None
        # The rescue has been at the surface (STABILIZE instead of the snap).
        self._surfaced = False
        # After a failed rescue, when the watch re-arms.
        self._retry_at: float | None = None
        # Tether twist.
        self._last_roll_deg: float | None = None
        self._twist_persisted = tether_twist_turns
        self._bin_tick = 0
        self._bin_last_code: int | None = None

    # -- lifecycle -----------------------------------------------------
    def enable(self) -> None:
        with self._lock:
            if self.state != "disabled":
                return
            self._stop_event.clear()
            self.state = "idle"
            self._armed_watch = True
            self._note("enabled")
        self._thread = threading.Thread(target=self._run, name="autoright",
                                        daemon=True)
        self._thread.start()

    def disable(self) -> None:
        with self._lock:
            if self.state == "disabled":
                return
            self._stop_event.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        # A rescue in progress is simply stopped; the flight mode is
        # left where it is for the operator.
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="autoright")
        with self._lock:
            self._thread = None
            self._reset_locked()
            self.state = "disabled"
            self._note("disabled")

    def is_active(self) -> bool:
        """True while the drill or its descent is flying the fish."""
        with self._lock:
            return self.state in ("manual", "stabilize", "descending")

    def reset_twist(self) -> None:
        global tether_twist_turns
        with self._lock:
            tether_twist_turns = 0.0
            self._twist_persisted = 0.0
            self._note("tether twist reset")
        _persist_config()

    def _run(self) -> None:
        logger.info("Auto-righting started")
        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception:
                logger.exception("AutoRightController tick failed")
            self._stop_event.wait(SURF_TICK_S)
        logger.info("Auto-righting exited")

    def _note(self, event: str) -> None:
        logger.info("Auto-righting: %s", event)
        self.last_event = event
        self.last_event_at = datetime.now()

    def _reset_locked(self) -> None:
        self._inverted_since = None
        self._rescue_started_at = None
        self._phase_since = None
        self._righted_since = None
        self._mode = None
        self._mode_first_sent = None
        self._mode_last_sent = None
        self._mode_confirmed = False
        self._descent_frac = 0.0
        self._resume_depth_m = None
        self._last_command = None
        self._last_down_gate_reason = None
        self._surfaced = False

    # -- inputs --------------------------------------------------------
    def _poll_nav(self, now, fish_depth, abs_roll) -> None:
        if (self._nav_polled_at is not None
                and now - self._nav_polled_at < AUTORIGHT_NAV_POLL_S):
            return
        self._nav_polled_at = now
        seq = _tow_mission_seq()
        with self._lock:
            if (seq is not None and self._boat_seq is not None
                    and seq != self._boat_seq):
                self._on_waypoint_locked(now, fish_depth, abs_roll)
            if seq is not None:
                self._boat_seq = seq

    def _on_waypoint_locked(self, now, fish_depth, abs_roll) -> None:
        """The boat reached a waypoint: remember the depth at turn entry."""
        if (self._turn_entry_at is not None
                and now - self._turn_entry_at < AUTORIGHT_TURN_WP_GROUP_S):
            return  # the hairpin's second corner
        if not self._upright_history:
            return
        self._turn_entry_depth_m = self._upright_history[-1][1]
        self._turn_entry_at = now

    def _note_upright_locked(self, now, fish_depth, abs_roll) -> None:
        if (fish_depth is not None and fish_depth > SURF_SURFACE_DEPTH_M
                and abs_roll is not None and abs_roll < SURF_RIGHTED_ROLL_DEG):
            self._upright_history.append((now, fish_depth))
        while (self._upright_history and self._upright_history[0][0]
                < now - AUTORIGHT_TURN_ENTRY_LOOKBACK_S):
            self._upright_history.popleft()

    def _update_twist(self, roll_deg, armed) -> None:
        global tether_twist_turns
        if armed is not True or not isinstance(roll_deg, (int, float)):
            self._last_roll_deg = None
            return
        if self._last_roll_deg is not None:
            tether_twist_turns += _wrap180(roll_deg - self._last_roll_deg) / 360.0
        self._last_roll_deg = roll_deg

    # -- loop ----------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        fish_depth = _get_towfish_depth_m()
        attitude = get_towfish_attitude() or {}
        roll = attitude.get('roll')
        abs_roll = abs(roll) if isinstance(roll, (int, float)) else None
        veh = get_vehicle_status_snapshot(depth_m=fish_depth,
                                          use_heartbeat_cache=True)
        armed = veh.get("armed")
        custom_mode = veh.get("custom_mode")
        speed = _sonar_history.latest_speed_ms()
        wing_collective = _wing_collective_us(_servo_output_message())
        with self._lock:
            self._note_upright_locked(now, fish_depth, abs_roll)
        self._poll_nav(now, fish_depth, abs_roll)

        mode_to_send = None
        send = None   # ('release',) or ('command', cmd)
        with self._lock:
            self._update_twist(roll, armed)
            if abs_roll is not None and abs_roll < SURF_RIGHTED_ROLL_DEG:
                self._armed_watch = True
                self._retry_at = None
            elif self._retry_at is not None and now >= self._retry_at:
                self._armed_watch = True
                self._retry_at = None
            watching = (armed is True and abs_roll is not None
                        and abs_roll > SURF_INVERT_ROLL_DEG
                        and (custom_mode == MODE_ALT_HOLD
                             or self.state == "descending"))
            if watching:
                if self._inverted_since is None:
                    self._inverted_since = now
            else:
                self._inverted_since = None

            if self.state == "disabled":
                pass
            elif armed is not True and self.is_rescue_locked():
                self._end_locked(now, "rescue_cancelled", "disarmed")
                send = ("release",)
            elif self.state in ("idle", "waiting", "descending"):
                fire = self._should_fire_locked(now)
                if fire and self._armed_watch:
                    mode_to_send = self._start_locked(now, fish_depth, abs_roll)
                    send = ("release",)
                elif self.state == "descending":
                    mode_to_send, send = self._plan_locked(
                        now, fish_depth, roll, abs_roll, custom_mode, speed,
                        wing_collective)
                else:
                    self.state = ("waiting" if self._inverted_since is not None
                                  and self._armed_watch else "idle")
            else:
                mode_to_send, send = self._plan_locked(
                    now, fish_depth, roll, abs_roll, custom_mode, speed,
                    wing_collective)
            if abs(tether_twist_turns - self._twist_persisted) >= AUTORIGHT_TWIST_PERSIST_STEP:
                self._twist_persisted = tether_twist_turns
                persist = True
            else:
                persist = False
            snap = self._snapshot_locked()

        if mode_to_send is not None:
            if not get_default_writer().set_mode(mode_to_send):
                logger.debug("Auto-righting set_mode(%s) failed; will retry",
                             mode_to_send)
        if send is not None and send[0] == "release":
            _set_thrust_command(None, Z_PWM_NEUTRAL, source="autoright")
        elif send is not None:
            cmd = send[1]
            ok = _set_thrust_command(cmd["direction"], cmd["pwm"],
                                     source="autoright",
                                     roll_pwm=cmd.get("roll_pwm"))
            if not ok:
                with self._lock:
                    if self.is_rescue_locked():
                        self._end_locked(time.monotonic(), "rescue_cancelled",
                                         "operator input")
        if persist:
            _persist_config()
        self._queue_bin_values(snap)

    def is_rescue_locked(self) -> bool:
        return self.state in ("manual", "stabilize", "descending")

    def _should_fire_locked(self, now) -> bool:
        if self._inverted_since is None:
            return False
        return now - self._inverted_since >= SURF_INVERT_DWELL_S

    def _start_locked(self, now, fish_depth=None, abs_roll=None) -> int:
        """Enter the MANUAL drill -- or STABILIZE, at the surface unless
        inverted -- and return the mode to request."""
        restart = self.is_rescue_locked()
        surface = (_at_surface(fish_depth)
                   and not (abs_roll is not None
                            and abs_roll > AUTORIGHT_SURFACE_SNAP_ROLL_DEG))
        self.state = "stabilize" if surface else "manual"
        if not restart:
            self._rescue_started_at = now
            fresh = (self._turn_entry_at is not None
                     and now - self._turn_entry_at <= AUTORIGHT_TURN_ENTRY_MAX_AGE_S)
            self._resume_depth_m = _resume_depth_for(
                self._turn_entry_depth_m if fresh else None)
        self._phase_since = now
        self._righted_since = None
        self._descent_frac = 0.0
        self._roll_dir = None
        self._last_command = None
        self._last_down_gate_reason = None
        self._surfaced = _at_surface(fish_depth)
        if surface:
            self._note(f"rolled over at the surface ({fish_depth:.1f} m): "
                       "STABILIZE, sticks centred")
            return self._request_mode_locked(now, MODE_STABILIZE)
        self._note("rolled over: MANUAL, vertical "
                   f"{autoright_vertical_pwm} us + roll toward upright")
        return self._request_mode_locked(now, MODE_MANUAL)

    def _request_mode_locked(self, now, mode) -> int:
        self._mode = mode
        self._mode_first_sent = now
        self._mode_last_sent = now
        self._mode_confirmed = False
        return mode

    def _end_locked(self, now, outcome, event) -> None:
        self._outcome = (outcome, now)
        self._reset_locked()
        self.state = "idle"
        if outcome != "rescued":
            # Do not re-trigger on the same inversion: the operator owns
            # it until the fish has been upright again -- unless nobody
            # cancelled it, in which case try again after a pause.
            self._armed_watch = False
            self._retry_at = (now + AUTORIGHT_RETRY_S
                              if outcome == "rescue_failed" else None)
        self._note(f"{outcome}: {event}")

    def _roll_stick(self, now, roll, fish_depth) -> int:
        """RC2 toward upright the short way; centred near level.

        The direction is latched for the whole snap: at +-180 deg "the
        short way" flips every tick, and a stick that chatters between
        the two never gets the fish moving.
        """
        if (not isinstance(roll, (int, float))
                or abs(roll) < AUTORIGHT_ROLL_STICK_CUTOFF_DEG):
            self._roll_dir = None
            return Z_PWM_NEUTRAL
        if (autoright_roll_min_depth_m > 0
                and (fish_depth is None or fish_depth < autoright_roll_min_depth_m)
                and now - self._phase_since < AUTORIGHT_ROLL_WAIT_MAX_S):
            return Z_PWM_NEUTRAL
        if self._roll_dir is None:
            self._roll_dir = -1 if roll > 0 else 1
        throw = AUTORIGHT_ROLL_FULL_THROW_US * autoright_roll_frac
        return int(round(Z_PWM_NEUTRAL + self._roll_dir * throw))

    def _plan_locked(self, now, fish_depth, roll, abs_roll, custom_mode,
                     speed, wing_collective):
        """One rescue tick. Returns ``(mode_to_send, send)``."""
        mode_to_send = None
        if custom_mode == self._mode:
            self._mode_confirmed = True
        elif self._mode_confirmed:
            self._end_locked(now, "rescue_cancelled", "operator changed mode")
            return None, ("release",)
        else:
            if now - self._mode_first_sent >= SURF_MODE_CONFIRM_S:
                self._end_locked(now, "rescue_failed",
                                 "mode change not confirmed")
                return None, ("release",)
            if now - self._mode_last_sent >= 1.0:
                self._mode_last_sent = now
                mode_to_send = self._mode
            # Nothing to drive until the vehicle is in the right mode.
            return mode_to_send, ("release",)

        if self.state in ("manual", "stabilize"):
            stabilize = self.state == "stabilize"
            if (now - self._rescue_started_at >= AUTORIGHT_RIGHTING_MAX_S):
                self._end_locked(now, "rescue_failed",
                                 f"not upright after {AUTORIGHT_RIGHTING_MAX_S:.0f} s")
                return None, ("release",)
            if (stabilize and _at_surface(fish_depth) and abs_roll is not None
                    and abs_roll > AUTORIGHT_SURFACE_SNAP_ROLL_DEG
                    and now - self._phase_since >= AUTORIGHT_SURFACE_STAB_S):
                self.state = "manual"
                self._phase_since = now
                self._righted_since = None
                self._roll_dir = None
                self._last_command = None
                self._note(f"still inverted at the surface ({abs_roll:.0f} deg): MANUAL snap")
                return self._request_mode_locked(now, MODE_MANUAL), ("release",)
            if (not stabilize and _at_surface(fish_depth)
                    and (abs_roll is None
                         or abs_roll <= AUTORIGHT_SURFACE_CATCH_ROLL_DEG)):
                self.state = "stabilize"
                self._surfaced = True
                self._phase_since = now
                self._righted_since = None
                self._last_command = None
                self._note(f"at the surface ({fish_depth:.1f} m): STABILIZE")
                return self._request_mode_locked(now, MODE_STABILIZE), \
                    ("release",)
            if (not stabilize
                    and now - self._phase_since >= SURF_RIGHTING_TIMEOUT_S):
                self.state = "stabilize"
                self._phase_since = now
                self._righted_since = None
                self._last_command = None
                self._note("not upright after "
                           f"{SURF_RIGHTING_TIMEOUT_S:.0f} s in MANUAL, "
                           "trying STABILIZE")
                return self._request_mode_locked(now, MODE_STABILIZE), \
                    ("release",)
            if (stabilize and now - self._phase_since
                    >= SURF_STABILIZE_RIGHTING_TIMEOUT_S):
                # Leave the operator a passive vehicle: stay in STABILIZE.
                self._end_locked(now, "rescue_failed",
                                 "not upright after "
                                 f"{SURF_STABILIZE_RIGHTING_TIMEOUT_S:.0f}"
                                 " s in STABILIZE")
                return None, ("release",)
            if abs_roll is not None and abs_roll < SURF_RIGHTED_ROLL_DEG:
                if self._righted_since is None:
                    self._righted_since = now
                if now - self._righted_since >= SURF_RIGHTED_HOLD_S:
                    self.state = "descending"
                    self._phase_since = now
                    self._descent_frac = (max(autoright_descent_start_frac,
                                              AUTORIGHT_SURFACE_DESCENT_START_FRAC)
                                          if self._surfaced
                                          else autoright_descent_start_frac)
                    self._last_tick_ts = now
                    # Roll stick centred before ALT_HOLD takes over.
                    cmd = {"direction": "up", "pwm": Z_PWM_NEUTRAL,
                           "roll_pwm": Z_PWM_NEUTRAL, "frac": 0.0}
                    self._last_command = cmd
                    self._note("upright: ALT_HOLD, descending to "
                               f"{self._resume_depth_m:.1f} m")
                    return self._request_mode_locked(now, MODE_ALT_HOLD), \
                        ("command", cmd)
            else:
                self._righted_since = None
            if stabilize:
                self._last_command = None
                return None, ("release",)
            vert = autoright_vertical_pwm
            cmd = {"direction": "up" if vert >= Z_PWM_NEUTRAL else "down",
                   "pwm": vert,
                   "roll_pwm": self._roll_stick(now, roll, fish_depth),
                   "frac": 1.0}
            self._last_command = cmd
            return None, ("command", cmd)

        # descending
        if now - self._phase_since >= SURF_DESCENT_TIMEOUT_S:
            self._end_locked(now, "rescue_failed",
                             "resume depth not reached in "
                             f"{SURF_DESCENT_TIMEOUT_S:.0f} s")
            return None, ("release",)
        if (fish_depth is not None and self._resume_depth_m is not None
                and fish_depth >= self._resume_depth_m):
            self._end_locked(now, "rescued", f"back at {fish_depth:.1f} m")
            return None, ("release",)
        dt = SURF_TICK_S
        if self._last_tick_ts is not None:
            dt = max(0.0, min(1.0, now - self._last_tick_ts))
        self._last_tick_ts = now
        # Ramp the down authority in while the boat holds its speed and
        # no dive gate objects; otherwise ramp it back out. Stepping
        # straight to full down is what dragged the boat's speed down on
        # 4 Nov.
        self._last_down_gate_reason = None
        if speed is None or speed < _descent_min_boat_speed():
            self._last_down_gate_reason = "too_slow_to_dive"
        elif (wing_collective is not None
                and wing_collective >= SURF_WING_SAT_US):
            self._last_down_gate_reason = "wings_saturated"
        elif abs_roll is not None and abs_roll > SURF_DIVE_BLOCK_ROLL_DEG:
            self._last_down_gate_reason = "roll_dive_block"
        step = SURF_DESCENT_RAMP_FRAC_PER_S * dt
        if self._last_down_gate_reason is None:
            self._descent_frac = min(SURF_DESCENT_MAX_FRAC,
                                     self._descent_frac + step)
        else:
            self._descent_frac = max(0.0, self._descent_frac - step)
        pwm = int(round(Z_PWM_NEUTRAL
                        - (Z_PWM_NEUTRAL - jog_down_pwm) * self._descent_frac))
        pwm = max(Z_PWM_MIN, min(Z_PWM_MAX, pwm))
        cmd = {"direction": "down", "pwm": pwm, "roll_pwm": Z_PWM_NEUTRAL,
               "frac": round(self._descent_frac, 3)}
        self._last_command = cmd
        return None, ("command", cmd)

    # -- reporting -----------------------------------------------------
    def _snapshot_locked(self) -> dict:
        def _round(v, n=2):
            return round(v, n) if isinstance(v, (int, float)) else None
        now = time.monotonic()
        outcome = None
        if self._outcome is not None:
            outcome = {"outcome": self._outcome[0],
                       "age_s": round(now - self._outcome[1], 1)}
        entry_age = (round(now - self._turn_entry_at, 0)
                     if self._turn_entry_at is not None else None)
        return {
            "enabled": self.state != "disabled",
            "state": self.state,
            "active": self.is_rescue_locked(),
            "elapsed_s": (round(now - self._rescue_started_at, 1)
                          if self._rescue_started_at is not None else None),
            "resume_depth_m": _round(self._resume_depth_m),
            "turn_entry_depth_m": _round(self._turn_entry_depth_m),
            "turn_entry_age_s": entry_age,
            "vertical_pwm": autoright_vertical_pwm,
            "roll_frac": round(autoright_roll_frac, 2),
            "command": self._last_command,
            "down_gate": self._last_down_gate_reason,
            "tether_twist_turns": round(tether_twist_turns, 2),
            "last": outcome,
            "last_event": self.last_event,
            "last_event_at": (self.last_event_at.isoformat()
                              if self.last_event_at else None),
        }

    def snapshot(self) -> dict:
        with self._lock:
            return self._snapshot_locked()

    def _queue_bin_values(self, snap: dict) -> None:
        """NAMED_VALUE_FLOAT mirror at 2 Hz plus every state change.

        Rides on the surf-track mirror's queue and worker so both share
        one rate-limited path to mavlink2rest.
        """
        code = AUTORIGHT_BIN_STATE_CODES.get(snap.get("state"), -1)
        self._bin_tick += 1
        if not (code != self._bin_last_code
                or self._bin_tick % _SURF_LOG_DECIMATION == 0):
            return
        self._bin_last_code = code
        _surftrack.queue_named_values([
            ("AR_STATE", code),
            ("AR_TGT", snap.get("resume_depth_m")),
            ("AR_TWIST", snap.get("tether_twist_turns")),
        ])


_autoright = AutoRightController()


# --- Calibration cards (autotune test day) -------------------------------
# Scripted maneuvers flown while the tow boat runs a fixed mission, so the
# simulator can be fitted to the logs afterwards (tools/autotune_*.py).
# A supervisor starts one card per transect over /vehicle/calibration; the
# card runs here, on the fish's computer, so its timing does not depend on
# the network. Between cards (and through every turn) the session holds
# the base depth. Owner rules: max depth is found by ramping the stick, not
# stabbing it (a sudden dive's drag spike stalls the boat); a roll-over is
# not an abort -- auto-righting rights the fish and the card resumes if its
# time allows, with the episode recorded; the only hard stop is depth.
CAL_BASE_DEPTH_M = 4.0
CAL_DEPTH_TOL_M = 0.3
CAL_SEEK_UP_PWM = 1700
CAL_SEEK_DOWN_PWM = 1300
CAL_SEEK_TIMEOUT_S = 60.0
CAL_STEP_UP_PWM = 1800
CAL_STEP_DOWN_PWM = 1200
CAL_RAMP_US_PER_S = 12.0           # 1500 -> 1100 (full down) in 33 s
CAL_RAMP_FLOOR_PWM = Z_PWM_MIN
CAL_RAMP_BACKOFF_FRAC = 0.2        # of the ramp so far, when the boat slows
CAL_BOAT_SLOW_MPS = 0.1            # below the mission speed
CAL_STALL_RATE_MPS = 0.02          # dive rate under this for CAL_STALL_S = limit
CAL_STALL_S = 5.0
# The ramp-dive is meant to find the deepest the fish can fly, so these
# are safety nets, not targets: deep water, and well below what a 20 m
# tether reaches at tow speed. A card's params can set a shallower
# "limit" for a site that needs one.
CAL_DIVE_LIMIT_M = 15.0
CAL_HARD_LIMIT_M = 16.0            # always stop
# The climb back to base uses the full jog-up stick; the reserve assumes
# this rate so the fish is at base for the end zone and the turn.
CAL_RETURN_UP_PWM = 1800
CAL_CLIMB_RATE_MPS = 0.25
CAL_RETURN_MARGIN_S = 5.0
CAL_ROLLOVER_DEG = 45.0
CAL_COAST_S = 8.0
CAL_COAST_MIN_DEPTH_M = 5.0
CAL_CARD_CODES = {None: 0, "trim": 1, "steps": 2, "ramp-dive": 3, "coast": 4, "coast+steps": 5}
CAL_STATE_CODES = {"off": 0, "base": 1, "card": 2, "return": 3, "paused": 4, "cancelled": 5}


def calibration_card_phases(card: str, params: dict | None = None) -> list[dict]:
    """The phases a card flies, as data (shared with the supervisor and
    the tests). Kinds: ``seek`` (jog to a depth, then let ALT_HOLD hold
    it), ``hold`` (hands off), ``stick`` (a fixed RC3), ``ramp`` (down
    stick ramped from neutral), ``coast`` (STABILIZE, stick centred)."""
    p = params or {}
    base = CAL_BASE_DEPTH_M
    steps = [{"kind": "seek", "depth": base},
             {"kind": "hold", "dur": 5.0},
             {"kind": "stick", "pwm": CAL_STEP_UP_PWM, "dur": 8.0},
             {"kind": "hold", "dur": 12.0},
             {"kind": "stick", "pwm": CAL_STEP_DOWN_PWM, "dur": 8.0},
             {"kind": "hold", "dur": 12.0}]
    if card == "trim":
        return [{"kind": "seek", "depth": float(p.get("depth", base))},
                {"kind": "hold", "dur": None}]                    # until the budget
    if card == "steps":
        return steps
    if card == "ramp-dive":
        return [{"kind": "seek", "depth": base},
                {"kind": "ramp"},
                {"kind": "hold", "dur": 5.0}]
    if card == "coast":
        return [{"kind": "seek", "depth": CAL_COAST_MIN_DEPTH_M},
                {"kind": "coast", "dur": CAL_COAST_S}]
    if card == "coast+steps":
        return [{"kind": "seek", "depth": CAL_COAST_MIN_DEPTH_M},
                {"kind": "coast", "dur": CAL_COAST_S}] + steps
    raise ValueError(f"unknown calibration card {card!r}")


class CalibrationController:
    """Flies calibration cards for the autotune test day.

    States: ``off`` / ``base`` (session on, holding the base depth) /
    ``card`` / ``return`` (back to the base depth before the card's
    budget runs out) / ``paused`` (auto-righting is flying the fish) /
    ``cancelled`` (the operator took the stick; nothing moves until a new
    session starts). Writes RC3 as source ``calibration``, which yields
    to the operator, the launch guard and auto-righting.
    """

    def __init__(self):
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self.state = "off"
        self.last_event: str | None = None
        self.last_event_at: datetime | None = None
        self._reset_card_locked()
        self.leg: int | None = None
        self.mission_speed: float | None = None
        self.rollovers: list[dict] = []
        self._ro: dict | None = None            # roll-over in progress
        self._mode_wanted: int | None = None
        self._mode_sent_at: float | None = None
        self._bin_tick = 0
        self._bin_last: tuple | None = None

    def _reset_card_locked(self) -> None:
        self.card: str | None = None
        self.params: dict = {}
        self._phases: list[dict] = []
        self._phase_i = 0
        self._phase_since: float | None = None
        self._deadline: float | None = None
        self._ramp_pwm = Z_PWM_NEUTRAL
        self._stall_since: float | None = None
        self._depth_hist: collections.deque = collections.deque()
        self._last_cmd: dict | None = None
        self.result: dict = {}

    # -- lifecycle -------------------------------------------------------
    def start_session(self, mission_speed: float | None = None, thread: bool = True) -> None:
        """Hold the base depth and accept cards. ``thread=False`` leaves the
        ticking to the caller (the simulator ticks on its own clock)."""
        with self._lock:
            self.mission_speed = mission_speed
            self.state = "base"
            self._reset_card_locked()
            self._note("session on")
        if thread and (self._thread is None or not self._thread.is_alive()):
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._run, name="calibration", daemon=True)
            self._thread.start()

    def stop_session(self) -> None:
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="calibration")
        with self._lock:
            self._thread = None
            self.state = "off"
            self._reset_card_locked()
            self._note("session off")

    def start_card(self, card: str, params: dict | None = None, budget_s: float = 90.0,
                   leg: int | None = None, mission_speed: float | None = None) -> dict:
        phases = calibration_card_phases(card, params)    # raises on an unknown card
        if self.state in ("off", "cancelled"):
            self.start_session(mission_speed)
        now = time.monotonic()
        with self._lock:
            self._reset_card_locked()
            self.card, self.params, self._phases = card, dict(params or {}), phases
            self._phase_since = now
            self._deadline = now + float(budget_s)
            self.leg = leg
            if mission_speed is not None:
                self.mission_speed = float(mission_speed)
            self.state = "card"
            self._note(f"card {card} (leg {leg}, {budget_s:.0f} s)")
            return self._snapshot_locked()

    def stop_card(self) -> None:
        with self._lock:
            if self.state in ("card", "paused"):
                self.state = "return"
                self._note("card stopped")

    def _run(self) -> None:
        while not self._stop_event.is_set():
            try:
                self._tick()
            except Exception:
                logger.exception("CalibrationController tick failed")
            self._stop_event.wait(SURF_TICK_S)

    def _note(self, event: str) -> None:
        logger.info("Calibration: %s", event)
        self.last_event = event
        self.last_event_at = datetime.now()

    # -- loop --------------------------------------------------------------
    def _tick(self) -> None:
        now = time.monotonic()
        depth = _get_towfish_depth_m()
        attitude = get_towfish_attitude() or {}
        roll = attitude.get("roll")
        abs_roll = abs(roll) if isinstance(roll, (int, float)) else None
        veh = get_vehicle_status_snapshot(depth_m=depth, use_heartbeat_cache=True)
        mode = veh.get("custom_mode")
        speed = _sonar_history.latest_speed_ms()
        with self._lock:
            if self.state in ("off", "cancelled"):
                return
            if depth is not None:
                self._depth_hist.append((now, depth))
                while self._depth_hist and self._depth_hist[0][0] < now - 10.0:
                    self._depth_hist.popleft()
            self._watch_rollover_locked(now, abs_roll, depth)
            if _autoright.is_active():
                if self.state != "paused":
                    self._resume_state = self.state
                    self.state = "paused"
                    self._note("paused: auto-righting")
                self._last_cmd = None
                cmd = ("release", None)
            else:
                if self.state == "paused":
                    self.state = getattr(self, "_resume_state", "base")
                    self._phase_since = now
                    self._note("resumed after auto-righting")
                cmd = self._plan_locked(now, depth, abs_roll, mode, speed)
            snap = self._snapshot_locked()
        self._apply(cmd)
        self._queue_bin_values(snap)

    def _watch_rollover_locked(self, now, abs_roll, depth) -> None:
        """Record every roll past CAL_ROLLOVER_DEG: how long, how far, how
        much depth it cost, and how long until level again."""
        if abs_roll is None:
            return
        ro = self._ro
        if ro is None and abs_roll > CAL_ROLLOVER_DEG:
            self._ro = {"start": now, "peak_roll": abs_roll, "depth0": depth, "min_depth": depth,
                        "card": self.card, "leg": self.leg}
            self._note(f"roll-over ({abs_roll:.0f} deg)")
            return
        if ro is not None:
            ro["peak_roll"] = max(ro["peak_roll"], abs_roll)
            if depth is not None and ro["min_depth"] is not None:
                ro["min_depth"] = min(ro["min_depth"], depth)
            if abs_roll > CAL_ROLLOVER_DEG:
                ro["last_over"] = now
            elif abs_roll < SURF_RIGHTED_ROLL_DEG:
                ro.update(over_s=round(ro.get("last_over", ro["start"]) - ro["start"], 1),
                          level_after_s=round(now - ro["start"], 1),
                          depth_lost_m=(round(ro["depth0"] - ro["min_depth"], 2)
                                        if ro["depth0"] is not None and ro["min_depth"] is not None else None))
                ro["peak_roll"] = round(ro["peak_roll"], 1)
                self.rollovers.append({k: v for k, v in ro.items() if k not in ("start", "last_over")})
                self._ro = None

    def _plan_locked(self, now, depth, abs_roll, mode, speed):
        if depth is None:
            return ("release", None)
        if depth > min(CAL_HARD_LIMIT_M, self._dive_limit_m() + 1.0) and self.state == "card":
            self.result["hard_limit"] = round(depth, 2)
            self.state = "return"
            self._note(f"depth limit {depth:.1f} m: returning")
        if self.state == "card":
            reserve = abs(depth - CAL_BASE_DEPTH_M) / CAL_CLIMB_RATE_MPS + CAL_RETURN_MARGIN_S
            if self._deadline is not None and now >= self._deadline - reserve:
                self.result.setdefault("ended", "budget")
                if self.card == "ramp-dive":
                    self.result.setdefault("dive_end", "budget")   # still diving: not the max
                self.state = "return"
                self._note("budget: returning")
            elif self._phase_i >= len(self._phases):
                self.result.setdefault("ended", "complete")
                self.state = "return"
            else:
                return self._phase_locked(now, depth, abs_roll, mode, speed)
        # base / return: hold the base depth in ALT_HOLD.
        if self.state == "return" and abs(depth - CAL_BASE_DEPTH_M) <= CAL_DEPTH_TOL_M:
            self.state = "base"
            self._note("at base depth")
        if self.state == "return" and depth - CAL_BASE_DEPTH_M > CAL_DEPTH_TOL_M and mode == MODE_ALT_HOLD:
            return ("up", CAL_RETURN_UP_PWM)
        return self._seek_locked(CAL_BASE_DEPTH_M, depth, mode)

    def _dive_limit_m(self) -> float:
        return min(CAL_DIVE_LIMIT_M, float((self.params or {}).get("limit", CAL_DIVE_LIMIT_M)))

    def _next_phase_locked(self, now) -> None:
        self._phase_i += 1
        self._phase_since = now
        self._stall_since = None

    def _seek_locked(self, target, depth, mode):
        if mode != MODE_ALT_HOLD:
            return ("mode", MODE_ALT_HOLD)
        err = target - depth                                  # + = go deeper
        if abs(err) <= CAL_DEPTH_TOL_M:
            return ("release", None)
        return ("down", CAL_SEEK_DOWN_PWM) if err > 0 else ("up", CAL_SEEK_UP_PWM)

    def _phase_locked(self, now, depth, abs_roll, mode, speed):
        ph = self._phases[self._phase_i]
        t = now - (now if self._phase_since is None else self._phase_since)
        kind = ph["kind"]
        if kind == "coast":
            if abs_roll is not None and abs_roll > CAL_ROLLOVER_DEG:
                # Auto-righting only acts from ALT_HOLD: hand back at once.
                self.result["coast_rolled"] = True
                self._next_phase_locked(now)
                return ("mode", MODE_ALT_HOLD)
            if t >= ph["dur"]:
                self._next_phase_locked(now)
                return ("mode", MODE_ALT_HOLD)
            return ("mode", MODE_STABILIZE)
        if mode != MODE_ALT_HOLD:
            return ("mode", MODE_ALT_HOLD)
        if kind == "seek":
            cmd = self._seek_locked(ph["depth"], depth, mode)
            if cmd[0] == "release" or t >= CAL_SEEK_TIMEOUT_S:
                if t >= CAL_SEEK_TIMEOUT_S:
                    self.result["seek_timeout"] = ph["depth"]
                self._next_phase_locked(now)
            return cmd
        if kind == "hold":
            if ph.get("dur") is not None and t >= ph["dur"]:
                self._next_phase_locked(now)
            return ("release", None)
        if kind == "stick":
            if t >= ph["dur"]:
                self._next_phase_locked(now)
                return ("release", None)
            pwm = ph["pwm"]
            return ("up" if pwm > Z_PWM_NEUTRAL else "down", pwm)
        if kind == "ramp":
            return self._ramp_locked(now, depth, speed)
        return ("release", None)

    def _ramp_locked(self, now, depth, speed):
        """Ease the down stick in, watch the boat, stop where the dive stalls."""
        slow = (self.mission_speed is not None and isinstance(speed, (int, float))
                and speed < self.mission_speed - CAL_BOAT_SLOW_MPS)
        if slow:
            back = (Z_PWM_NEUTRAL - self._ramp_pwm) * CAL_RAMP_BACKOFF_FRAC
            if back > 0 and not self.result.get("_backing"):
                self._ramp_pwm = min(Z_PWM_NEUTRAL, self._ramp_pwm + back)
                self.result["boat_slow_backoffs"] = self.result.get("boat_slow_backoffs", 0) + 1
                self.result["_backing"] = True
                self._note(f"boat slowed to {speed:.2f} m/s: easing the dive")
        else:
            self.result.pop("_backing", None)
            self._ramp_pwm = max(CAL_RAMP_FLOOR_PWM, self._ramp_pwm - CAL_RAMP_US_PER_S * SURF_TICK_S)
        rate = None
        if len(self._depth_hist) >= 2 and self._depth_hist[-1][0] - self._depth_hist[0][0] >= 3.0:
            (t0, z0), (t1, z1) = self._depth_hist[0], self._depth_hist[-1]
            rate = (z1 - z0) / (t1 - t0)
        floor_reached = self._ramp_pwm <= CAL_RAMP_FLOOR_PWM + 1e-6
        stalled = rate is not None and rate < CAL_STALL_RATE_MPS and floor_reached
        if stalled:
            if self._stall_since is None:
                self._stall_since = now
        else:
            self._stall_since = None
        limit = self._dive_limit_m()
        if depth >= limit or (self._stall_since is not None
                              and now - self._stall_since >= CAL_STALL_S):
            self.result["dive_max_m"] = round(depth, 2)
            self.result["dive_end"] = "limit" if depth >= limit else "stalled"
            self._note(f"dive ended at {depth:.2f} m ({self.result['dive_end']})")
            self._next_phase_locked(now)
            return ("release", None)
        self.result["dive_max_m"] = round(max(depth, self.result.get("dive_max_m", 0.0)), 2)
        return ("down", int(round(self._ramp_pwm))) if self._ramp_pwm < Z_PWM_NEUTRAL else ("release", None)

    # -- outputs -----------------------------------------------------------
    def _apply(self, cmd) -> None:
        kind, arg = cmd
        if kind == "mode":
            now = time.monotonic()
            if (self._mode_wanted != arg or self._mode_sent_at is None
                    or now - self._mode_sent_at >= 1.0):
                self._mode_wanted, self._mode_sent_at = arg, now
                try:
                    get_default_writer().set_mode(arg)
                except Exception:
                    logger.debug("Calibration mode request failed", exc_info=True)
            _set_thrust_command(None, Z_PWM_NEUTRAL, source="calibration")
            return
        if kind == "release":
            _set_thrust_command(None, Z_PWM_NEUTRAL, source="calibration")
            with self._lock:
                self._last_cmd = None
            return
        ok = _set_thrust_command(kind, arg, source="calibration")
        with self._lock:
            self._last_cmd = {"direction": kind, "pwm": arg} if ok else None
            if not ok and _thrust_operator_holding():
                # The operator has the stick: stand down until a new session.
                self.state = "cancelled"
                self._note("cancelled: operator input")

    def snapshot(self) -> dict:
        with self._lock:
            return self._snapshot_locked()

    def _snapshot_locked(self) -> dict:
        ph = (self._phases[self._phase_i] if self.state == "card" and self._phase_i < len(self._phases)
              else None)
        return {
            "state": self.state, "card": self.card, "params": self.params, "leg": self.leg,
            "phase_index": self._phase_i if self.card else None,
            "phase": ph["kind"] if ph else None,
            "budget_left_s": (round(self._deadline - time.monotonic(), 1)
                              if self._deadline is not None and self.state in ("card", "paused") else None),
            "ramp_pwm": round(self._ramp_pwm) if self.card == "ramp-dive" else None,
            "command": self._last_cmd, "mission_speed": self.mission_speed,
            "result": {k: v for k, v in self.result.items() if not k.startswith("_")},
            "rollovers": list(self.rollovers[-10:]), "rollover_count": len(self.rollovers),
            "last_event": self.last_event,
            "last_event_at": self.last_event_at.isoformat() if self.last_event_at else None,
        }

    def _queue_bin_values(self, snap: dict) -> None:
        """Mark the card and phase in the fish's own log (NVAL): on every
        change and at 2 Hz, so post-processing can cut the segments."""
        key = (snap["state"], snap["card"], snap["phase_index"], snap["rollover_count"])
        self._bin_tick += 1
        if key == self._bin_last and self._bin_tick % _SURF_LOG_DECIMATION:
            return
        self._bin_last = key
        _surftrack.queue_named_values([
            ("CAL_ST", CAL_STATE_CODES.get(snap["state"], -1)),
            ("CAL_ID", CAL_CARD_CODES.get(snap["card"], -1)),
            ("CAL_PH", snap["phase_index"] if snap["phase_index"] is not None else -1),
            ("CAL_LEG", snap["leg"] if snap["leg"] is not None else -1),
            ("CAL_RO", snap["rollover_count"]),
        ])


_calibration = CalibrationController()


# --- UTC clock bridge: boat GPS -> fish autopilot --------------------
#
# The towfish has no GPS, so its ArduSub publishes SYSTEM_TIME with
# ``time_unix_usec = 0`` and its dataflash logs open with an ``RTC``
# epoch of 0. The tow boat has a GPS fix and a valid clock. This
# monitor reads the boat's SYSTEM_TIME once startup, posts it into the
# fish's autopilot via mavlink2rest (ArduPilot's
# handle_system_time_message feeds it straight into AP_RTC), and
# re-asserts on a slow cadence so a mid-mission autopilot reboot re-
# syncs.
#
# Fallback: when the boat is unreachable the fish's own Raspberry Pi
# is still on the same NTP the topside is, so we push the container's
# wall-clock instead. That is enough to make the extension's own logs
# (surf-track CSV, EXIF, video sidecars) UTC-aligned even without the
# autopilot's cooperation.
_TIME_SYNC_RETRY_S = 5.0       # while un-synced or verification failing
_TIME_SYNC_REFRESH_S = 60.0    # once verified, re-assert every minute


class TimeSyncMonitor:
    """Post ``SYSTEM_TIME`` to the local autopilot until it accepts it.

    Writes go to the fish's own ArduSub via the same mavlink2rest the
    RC3 writer uses (``host.docker.internal``). Reads back the fish's
    own ``SYSTEM_TIME`` to confirm ``time_unix_usec`` is non-zero
    before switching from retry cadence to refresh cadence; a value
    that stays zero means the autopilot silently dropped the write.
    """

    _FISH_SYSTEM_TIME_URL = (
        'http://host.docker.internal/mavlink2rest/mavlink/vehicles/'
        '1/components/1/messages/SYSTEM_TIME'
    )

    def __init__(self) -> None:
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._start_monotonic = time.monotonic()
        # Snapshot fields (read under _lock).
        self.state = "starting"      # 'starting' | 'synced' | 'no_source' | 'stopped'
        self.source: str | None = None  # 'boat_gps' | 'container_clock' | None
        self.last_write_at: datetime | None = None
        self.last_success_at: datetime | None = None
        self.last_error: str | None = None
        self.fish_unix_usec: int | None = None
        self.boat_unix_usec: int | None = None
        self.write_count = 0
        # Boat GPS UTC minus this container's clock at the last boat read,
        # so utc_now() can stamp messages with the boat's time between
        # syncs. None until the boat has been read once.
        self._boat_offset_s: float | None = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, name="time-sync", daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        with self._lock:
            self.state = "stopped"

    def _boot_ms(self) -> int:
        """Increasing millisecond stamp since this monitor started.

        ArduPilot's RTC handler only reads ``time_unix_usec``, but
        ``time_boot_ms`` still has to be a plausibly-increasing 32-bit
        value or the packet is rejected by some GCS-side validators.
        Using our own monotonic delta keeps it monotonic without
        needing to know the autopilot's boot time.
        """
        return int((time.monotonic() - self._start_monotonic) * 1000) & 0xFFFFFFFF

    def _read_boat_time_usec(self):
        """Return the boat's UTC epoch in microseconds, or None."""
        msg = _mav_get_message(_tow_mavlink_url('SYSTEM_TIME'))
        if not msg:
            return None
        val = msg.get('time_unix_usec')
        if not isinstance(val, (int, float)) or val <= 0:
            return None
        return int(val)

    def _read_fish_time_usec(self):
        """Return the fish autopilot's own UTC epoch, or None on failure."""
        try:
            r = _HTTP.get(self._FISH_SYSTEM_TIME_URL, timeout=1)
            if r.status_code != 200:
                return None
            val = ((r.json() or {}).get('message') or {}).get('time_unix_usec')
            if not isinstance(val, (int, float)):
                return None
            return int(val)
        except Exception as e:
            logger.debug("fish SYSTEM_TIME read failed: %s", e)
            return None

    def _post_time(self, unix_usec: int) -> bool:
        writer = get_default_writer()
        try:
            return writer.system_time(unix_usec, self._boot_ms())
        except Exception as e:
            logger.debug("SYSTEM_TIME post failed: %s", e)
            return False

    def _pick_source(self):
        """Return ``(unix_usec, source_label)``. Never raises."""
        boat_usec = self._read_boat_time_usec()
        if boat_usec is not None:
            return boat_usec, "boat_gps"
        # Fall back to the container's own clock. On the BlueOS Pi
        # this is NTP-disciplined and enough to keep the extension's
        # sidecars UTC-aligned even when the boat is offline.
        return int(time.time() * 1_000_000), "container_clock"

    def _run(self) -> None:
        logger.info("Time-sync monitor started")
        while not self._stop.is_set():
            unix_usec, source = self._pick_source()
            posted = self._post_time(unix_usec)
            fish_usec = self._read_fish_time_usec() if posted else None
            now_utc = datetime.now(timezone.utc)

            with self._lock:
                if source == "boat_gps":
                    self._boat_offset_s = unix_usec / 1e6 - time.time()
                self.boat_unix_usec = unix_usec if source == "boat_gps" else None
                self.fish_unix_usec = fish_usec
                self.source = source if posted else None
                if posted:
                    self.last_write_at = now_utc
                    self.write_count += 1
                    self.last_error = None
                    if fish_usec is not None and fish_usec > 0:
                        self.state = "synced"
                        self.last_success_at = now_utc
                    elif source == "boat_gps":
                        # Boat had a fix but the fish silently dropped
                        # the write. Keep retrying rather than declare
                        # sync.
                        self.state = "starting"
                    else:
                        # Boat unreachable and the fish still shows
                        # unix_usec = 0. The autopilot may or may not
                        # accept the container clock; sidecars work
                        # either way.
                        self.state = "no_source"
                else:
                    self.state = "starting"
                    self.last_error = "mavlink2rest post failed"
                # Decide the next wait outside the state lock.
                synced_now = self.state == "synced"

            wait_s = _TIME_SYNC_REFRESH_S if synced_now else _TIME_SYNC_RETRY_S
            if self._stop.wait(wait_s):
                break
        logger.info("Time-sync monitor exited")

    def snapshot(self) -> dict:
        with self._lock:
            def _iso(dt):
                return dt.isoformat() if dt else None
            return {
                "state": self.state,
                "source": self.source,
                "write_count": self.write_count,
                "last_write_at": _iso(self.last_write_at),
                "last_success_at": _iso(self.last_success_at),
                "last_error": self.last_error,
                "boat_unix_usec": self.boat_unix_usec,
                "fish_unix_usec": self.fish_unix_usec,
            }


    def utc_now(self) -> float:
        """Current UTC (unix seconds) on the boat's GPS clock when it has
        been read, else this container's clock."""
        with self._lock:
            off = self._boat_offset_s
        return time.time() + (off or 0.0)


_time_sync = TimeSyncMonitor()


# --- Estimated fish position to the fish's autopilot -----------------
#
# The fish has no GPS, so its dataflash log has no position. The
# extension streams its tether-model estimate to ArduSub as MAVLink
# GPS_INPUT (GPS1_TYPE = 14). Verified in ArduSub 4.7.2 SITL
# (Simulator/runs/gps_input_*): the log gains GPS, POS and AHR2 positions
# (plot.ardupilot.org maps POS, else AHR2); with EK3_SRC1_POSXY/VELXY/VELZ
# = 0 the EKF stays in constant-position mode, so depth hold and attitude
# are unchanged and a fed 100 m jump never reaches its velocity. ArduSub
# does report the fed position as the vehicle's location
# (GLOBAL_POSITION_INT) and sets home from it, so a GCS connected to the
# fish shows it on the map. Heading is unaffected: the fish's EKF origin
# already comes from AHRS_ORIGIN_*, so declination was already applied.
GPS_INPUT_IGNORE_ALT = 1
GPS_INPUT_IGNORE_VDOP = 4
GPS_INPUT_IGNORE_VEL_VERT = 16
GPS_INPUT_IGNORE_VERTICAL_ACCURACY = 128
_GPS_EPOCH_UNIX_S = 315964800          # 1980-01-06 00:00 UTC
_GPS_LEAP_S = 18                       # GPS - UTC since 2017
_GPS_WEEK_S = 604800
AUTOPILOT_FEED_PERIOD_S = 0.2          # the position sampler's 5 Hz
AUTOPILOT_FEED_READ_PERIOD_S = 1.0     # how often the fish's GPS_RAW_INT is read
AUTOPILOT_FEED_VEL_TAU_S = 1.0         # velocity smoothing
AUTOPILOT_FEED_SPEED_ACC_MPS = 0.3
AUTOPILOT_FEED_CONFIRM_RADIUS_M = 50.0
AUTOPILOT_FEED_FIX_STALE_S = 5.0
# Sending this long with GPS1_TYPE reading 14 and still no position back
# from the autopilot means it has not been restarted since the change.
AUTOPILOT_FEED_NOT_SEEN_S = 15.0
# A fish boot this long after the restart flag was raised counts as the
# restart (container and Pi clocks are the same machine; the margin only
# absorbs HTTP latency).
AUTOPILOT_RESTART_MARGIN_S = 5.0
_FISH_GPS_RAW_URL = ('http://host.docker.internal/mavlink2rest/mavlink/'
                     'vehicles/1/components/1/messages/GPS_RAW_INT')
_FISH_SYSTEM_TIME_URL = ('http://host.docker.internal/mavlink2rest/mavlink/'
                         'vehicles/1/components/1/messages/SYSTEM_TIME')
AUTOPILOT_RESTART_MESSAGE = (
    "Restart the fish's autopilot to start logging its position "
    "(BlueOS \u2192 Autopilot Firmware \u2192 Restart).")

_autopilot_restart_lock = threading.Lock()


def gps_week_ms(unix_s):
    """(GPS week, ms into the week) for a UTC unix time."""
    g = float(unix_s) - _GPS_EPOCH_UNIX_S + _GPS_LEAP_S
    week = int(g // _GPS_WEEK_S)
    ms = int(round((g - week * _GPS_WEEK_S) * 1000.0))
    if ms >= _GPS_WEEK_S * 1000:
        week, ms = week + 1, ms - _GPS_WEEK_S * 1000
    return week, ms


def build_gps_input(lat, lon, depth_m, uncertainty_m, vn, ve, unix_s):
    """The GPS_INPUT message (mavlink2rest JSON) for one fish estimate.

    Alt is the fish's depth below the surface, negative. HDOP and the
    horizontal accuracy are both the model's 1-sigma uncertainty in
    metres. yaw stays 0 ("not provided"): a non-zero value would become a
    GPS heading and the compass must remain the only one.
    """
    week, ms = gps_week_ms(unix_s)
    unc = 2.0 if uncertainty_m is None else float(uncertainty_m)
    unc = min(max(unc, 0.1), 500.0)
    ignore = (GPS_INPUT_IGNORE_VDOP | GPS_INPUT_IGNORE_VEL_VERT
              | GPS_INPUT_IGNORE_VERTICAL_ACCURACY)
    if depth_m is None:
        ignore |= GPS_INPUT_IGNORE_ALT
    return {
        "type": "GPS_INPUT",
        "time_usec": int(round(float(unix_s) * 1e6)),
        "gps_id": 0,
        "ignore_flags": {"bits": ignore},
        "time_week_ms": ms,
        "time_week": week,
        "fix_type": 3,
        "lat": int(round(float(lat) * 1e7)),
        "lon": int(round(float(lon) * 1e7)),
        "alt": 0.0 if depth_m is None else -float(depth_m),
        "hdop": unc,
        "vdop": 0.0,
        "vn": float(vn),
        "ve": float(ve),
        "vd": 0.0,
        "speed_accuracy": AUTOPILOT_FEED_SPEED_ACC_MPS,
        "horiz_accuracy": unc,
        "vert_accuracy": 0.0,
        "satellites_visible": 0,
        "yaw": 0,
    }


def _haversine_m(lat1, lon1, lat2, lon2):
    """Great-circle distance in metres."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * 6371000.0 * math.asin(min(1.0, math.sqrt(a)))


def _fix_type_number(value):
    """GPS_RAW_INT fix_type as an int, from mavlink2rest's enum form."""
    if isinstance(value, dict):
        value = value.get("type")
    if isinstance(value, (int, float)):
        return int(value)
    names = {"GPS_FIX_TYPE_NO_GPS": 0, "GPS_FIX_TYPE_NO_FIX": 1,
             "GPS_FIX_TYPE_2D_FIX": 2, "GPS_FIX_TYPE_3D_FIX": 3,
             "GPS_FIX_TYPE_DGPS": 4, "GPS_FIX_TYPE_RTK_FLOAT": 5,
             "GPS_FIX_TYPE_RTK_FIXED": 6, "GPS_FIX_TYPE_STATIC": 7,
             "GPS_FIX_TYPE_PPP": 8}
    return names.get(value)


def _flag_autopilot_restart(param_name):
    """A boot-time parameter was just written: the fish's autopilot needs
    a restart before it applies. Persisted, so the prompt survives the
    extension restarting too, and cleared by AutopilotPositionFeed once
    the autopilot has visibly restarted or reports the fed position."""
    global autopilot_restart_flagged_at, autopilot_restart_param
    with _autopilot_restart_lock:
        autopilot_restart_flagged_at = time.time()
        autopilot_restart_param = str(param_name)
    logger.warning("%s changed on the towfish: autopilot restart needed", param_name)
    try:
        _persist_config()
    except Exception as e:
        logger.warning("Could not save the restart flag: %s", e)


def _clear_autopilot_restart(reason):
    global autopilot_restart_flagged_at, autopilot_restart_param
    with _autopilot_restart_lock:
        if autopilot_restart_flagged_at is None:
            return
        autopilot_restart_flagged_at = None
        autopilot_restart_param = None
    logger.info("Autopilot restart prompt cleared: %s", reason)
    try:
        _persist_config()
    except Exception as e:
        logger.warning("Could not save the restart flag: %s", e)


def _gps1_type_reading():
    with _param_lock:
        return (_param_readings.get("GPS1_TYPE") or {}).get("value")


class AutopilotPositionFeed:
    """Send the towfish position estimate to the fish's ArduSub at 5 Hz."""

    def __init__(self, estimate_fn=None, depth_fn=None, utc_fn=None,
                 writer_fn=None, read_fn=None, clock=time.monotonic):
        self._estimate_fn = estimate_fn or (lambda: _towfish_position.estimate())
        self._depth_fn = depth_fn or _get_towfish_depth_m
        self._utc_fn = utc_fn or _time_sync.utc_now
        self._writer_fn = writer_fn or get_default_writer
        self._read_fn = read_fn or _mav_get_message
        self._clock = clock
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._last_stamp = None        # monotonic stamp of the last estimate sent
        self._prev = None              # (stamp, lat, lon) for velocity
        self._vel = (0.0, 0.0)
        self._last_est = None          # (lat, lon) last sent
        self._sending_since = None
        self._next_read = 0.0
        self._fish_tbm = None          # (time_boot_ms, monotonic) last fresh SYSTEM_TIME
        self._fish_gps_usec = None
        self.sent_count = 0
        self.send_failures = 0
        self.last_sent_at = None
        self.fish_fix_type = None
        self.fish_fix_at = None
        self.fish_offset_m = None
        self.last_error = None

    # -- thread ---------------------------------------------------------
    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name="autopilot-position")
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        logger.info("Autopilot position feed started")
        while not self._stop.is_set():
            t0 = self._clock()
            try:
                self.tick(t0)
                self.last_error = None
            except Exception as e:   # never let the feed die
                self.last_error = str(e)
                logger.debug("Autopilot position tick failed: %s", e)
            self._stop.wait(max(0.0, AUTOPILOT_FEED_PERIOD_S - (self._clock() - t0)))

    # -- one step -------------------------------------------------------
    def tick(self, now):
        if autopilot_position_feed:
            self._send(now)
        else:
            with self._lock:
                self._sending_since = None
        if now >= self._next_read:
            self._next_read = now + AUTOPILOT_FEED_READ_PERIOD_S
            self._read_fish(now)

    def _send(self, now):
        last = self._estimate_fn()
        if last is None:
            with self._lock:
                self._sending_since = None
                self._prev = None
            return
        stamp, _blat, _blon, est = last
        if stamp == self._last_stamp:
            return
        self._last_stamp = stamp
        lat, lon = float(est["lat"]), float(est["lon"])
        if self._prev is not None and stamp > self._prev[0]:
            dt = stamp - self._prev[0]
            a = min(1.0, dt / AUTOPILOT_FEED_VEL_TAU_S)
            vn = (lat - self._prev[1]) * 111320.0 / dt
            ve = ((lon - self._prev[2]) * 111320.0
                  * math.cos(math.radians(lat)) / dt)
            self._vel = (self._vel[0] + a * (vn - self._vel[0]),
                         self._vel[1] + a * (ve - self._vel[1]))
        else:
            self._vel = (0.0, 0.0)
        self._prev = (stamp, lat, lon)
        unix_s = self._utc_fn() - max(0.0, now - stamp)
        msg = build_gps_input(lat, lon, self._depth_fn(), est.get("uncertainty_m"),
                              self._vel[0], self._vel[1], unix_s)
        ok = bool(self._writer_fn().send_message(msg))
        with self._lock:
            if ok:
                self.sent_count += 1
                self.last_sent_at = now
                self._last_est = (lat, lon)
                if self._sending_since is None:
                    self._sending_since = now
            else:
                self.send_failures += 1

    def _read_fish(self, now):
        # A restart shows as the fish's clock having started after the flag
        # was raised. Only a SYSTEM_TIME that moved since the last read is
        # trusted: a stale cached one would put the boot ever later.
        st = self._read_fn(_FISH_SYSTEM_TIME_URL) or {}
        tbm = st.get("time_boot_ms")
        if isinstance(tbm, (int, float)):
            prev = self._fish_tbm
            self._fish_tbm = (tbm, now)
            fresh = prev is not None and tbm != prev[0]
            flagged = autopilot_restart_flagged_at
            if fresh and flagged is not None:
                booted_at = time.time() - tbm / 1000.0
                if booted_at > flagged + AUTOPILOT_RESTART_MARGIN_S:
                    _clear_autopilot_restart("the autopilot restarted")

        raw = self._read_fn(_FISH_GPS_RAW_URL) or {}
        fix = _fix_type_number(raw.get("fix_type"))
        usec = raw.get("time_usec")
        if fix is None or usec == self._fish_gps_usec:
            return
        self._fish_gps_usec = usec
        offset = None
        with self._lock:
            est = self._last_est
        lat, lon = raw.get("lat"), raw.get("lon")
        if fix >= 3 and est is not None and isinstance(lat, (int, float)) and lat:
            offset = _haversine_m(lat / 1e7, lon / 1e7, est[0], est[1])
        with self._lock:
            self.fish_fix_type = fix
            self.fish_fix_at = now
            self.fish_offset_m = offset
        if offset is not None and offset <= AUTOPILOT_FEED_CONFIRM_RADIUS_M:
            _clear_autopilot_restart("the autopilot reports the fed position")

    # -- status ---------------------------------------------------------
    def snapshot(self, now=None):
        now = self._clock() if now is None else now
        with self._lock:
            sent_age = (None if self.last_sent_at is None
                        else round(now - self.last_sent_at, 1))
            fix_age = (None if self.fish_fix_at is None
                       else round(now - self.fish_fix_at, 1))
            fix, offset = self.fish_fix_type, self.fish_offset_m
            since = self._sending_since
            sent, failures = self.sent_count, self.send_failures
        restart_needed = autopilot_restart_flagged_at is not None
        sending = sent_age is not None and sent_age <= 2.0
        confirmed = (fix is not None and fix >= 3 and fix_age is not None
                     and fix_age <= AUTOPILOT_FEED_FIX_STALE_S
                     and offset is not None
                     and offset <= AUTOPILOT_FEED_CONFIRM_RADIUS_M)
        if not autopilot_position_feed:
            state = "off"
        elif restart_needed:
            state = "needs_restart"
        elif confirmed:
            state = "confirmed"
        elif not sending:
            state = "waiting_for_estimate"
        else:
            gps_type = _gps1_type_reading()
            long_enough = since is not None and now - since >= AUTOPILOT_FEED_NOT_SEEN_S
            state = ("not_received" if long_enough and gps_type is not None
                     and round(float(gps_type)) == 14 else "sending")
        prompt = state in ("needs_restart", "not_received")
        return {
            "enabled": bool(autopilot_position_feed),
            "state": state,
            "restart_needed": restart_needed,
            "restart_param": autopilot_restart_param,
            "prompt": AUTOPILOT_RESTART_MESSAGE if prompt else None,
            "sent_count": sent,
            "send_failures": failures,
            "last_sent_age_s": sent_age,
            "fish_fix_type": fix,
            "fish_fix_age_s": fix_age,
            "fish_offset_m": None if offset is None else round(offset, 1),
            "error": self.last_error,
        }


_autopilot_position = AutopilotPositionFeed()


# --- Acoustic range, boat to fish (Succorfish Delphis) -----------------
#
# The fish's modem pings the boat's, which answers on its own: the boat
# unit needs power only. Each range is logged next to the slant range the
# tether model predicts at that moment, so every survey measures the
# model's layback error. Log only: nothing here feeds the estimate yet.
# Simulator study (Simulator/analysis/range_aiding.py): the model's error
# is >90% sideways, which a range cannot see, so the value of the range is
# as layback truth rather than as a position fix.
ACOUSTIC_LOG_HEADER = [
    "utc", "label", "peer", "result", "counts", "sound_speed_mps", "c_source",
    "water_temp_c", "fish_depth_m", "slant_m", "horizontal_m", "model_slant_m",
    "residual_m", "model_unc_m", "turning", "slack", "lqi", "doppler", "elapsed_s",
]
ACOUSTIC_RETRY_OPEN_S = 5.0
ACOUSTIC_RESIDUAL_WINDOW_S = 60.0
ACOUSTIC_FRESH_S = 5.0
ACOUSTIC_MIN_WATER_TEMP_C = 0.5    # get_baro_data() reports 0.0 on failure
DELPHIS_BENCH_MAX_COUNT = 200


def delphis_ports():
    """Candidate serial ports for the modem, stable names first."""
    found = sorted(glob.glob("/dev/serial/by-id/*"))
    for pattern in ("/dev/ttyUSB*", "/dev/ttyACM*"):
        found += sorted(glob.glob(pattern))
    return found


class AcousticRanger:
    """Owns the fish-side modem: field ranging while armed, bench commands
    on demand. One lock serialises every use of the serial port."""

    def __init__(self, client_factory=None, armed_fn=None, temp_fn=None,
                 depth_fn=None, estimate_fn=None, writer_fn=None,
                 log_fn=None, clock=time.monotonic):
        self._client_factory = client_factory or (lambda port: delphis.DelphisClient(port))
        self._armed_fn = armed_fn or (lambda: bool(_cached_heartbeat_snapshot().get("armed")))
        self._temp_fn = temp_fn or get_baro_data
        self._depth_fn = depth_fn or _get_towfish_depth_m
        self._estimate_fn = estimate_fn or (lambda: _towfish_position.estimate())
        self._writer_fn = writer_fn or get_default_writer
        self._log_fn = log_fn or self._append_csv
        self._clock = clock
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._thread = None
        self._client = None
        self._client_port = None
        self._next_open = 0.0
        self._residuals = collections.deque()
        self.state = "off"
        self.error = None
        self.ok_count = 0
        self.timeout_count = 0
        self.timeout_streak = 0
        self.last = None
        self.last_at = None
        self.modem = None              # last $? reply of the fish unit
        self.bench = {"running": False, "progress": 0, "count": 0,
                      "result": None, "history": []}

    # -- thread ---------------------------------------------------------
    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name="acoustic-range")
        self._thread.start()

    def stop(self):
        self._stop.set()

    def _run(self):
        while not self._stop.is_set():
            t0 = self._clock()
            try:
                self.tick(t0)
            except delphis.DelphisError as e:
                self._serial_failed(e)
            except Exception as e:
                self.error = str(e)
                logger.debug("Acoustic range tick failed: %s", e)
            period = 1.0 / max(0.2, float(delphis_rate_hz or 1.0))
            self._stop.wait(max(0.05, period - (self._clock() - t0)))

    def _ensure_client(self, now):
        port = delphis_port
        if not port:
            self._close()
            self.state = "off"
            return None
        if self._client is not None and self._client_port == port:
            return self._client
        self._close()
        if now < self._next_open:
            return None
        try:
            self._client = self._client_factory(port)
            self._client_port = port
            self.error = None
            logger.info("Delphis modem opened on %s", port)
            return self._client
        except Exception as e:
            self._next_open = now + ACOUSTIC_RETRY_OPEN_S
            self.state = "error"
            self.error = f"cannot open {port}: {e}"
            return None

    def _serial_failed(self, e):
        """A read or write on the port failed, as when the adapter is
        unplugged or re-enumerates: drop the handle so the next use opens
        the port afresh (a by-id path follows the device)."""
        with self._lock:
            self._close()
        self.state = "error"
        self.error = str(e)
        logger.warning("Delphis serial failure, will reopen: %s", e)

    def _close(self):
        if self._client is not None:
            try:
                self._client.close()
            except Exception:
                pass
        self._client = None
        self._client_port = None

    def tick(self, now):
        with self._lock:
            if self.bench["running"]:
                return
            client = self._ensure_client(now)
            if client is None:
                return
            if not self._armed_fn():
                self.state = "idle"
                return
            self.state = "ranging"
            self.range_once(now, label="field")

    # -- one range --------------------------------------------------------
    def _sound_speed(self, medium="sea", temp_c=None, depth_m=None):
        """(c, source, temp used)."""
        if medium in ("air", "fresh") and temp_c is not None:
            return delphis.sound_speed(medium, temp_c), medium, temp_c
        t = temp_c if temp_c is not None else self._temp_fn()
        if t is None or t < ACOUSTIC_MIN_WATER_TEMP_C:
            return delphis.DEFAULT_SOUND_SPEED, "default", None
        d = max(0.0, float(depth_m or 0.0)) / 2.0     # mean along the path
        return (delphis.sound_speed_seawater(t, water_salinity_psu, d),
                "temperature", t)

    def measure(self, reply, now, label=None, medium="sea", temp_c=None):
        """Turn a ping reply into a logged record (dict)."""
        rec = {"utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
               "label": label, "peer": delphis_peer,
               "result": reply.get("kind"), "elapsed_s": reply.get("elapsed_s")}
        if reply.get("kind") != "range":
            self.timeout_count += 1
            self.timeout_streak += 1
            return rec
        self.ok_count += 1
        self.timeout_streak = 0
        depth = self._depth_fn() if medium == "sea" else None
        c, src, t = self._sound_speed(medium, temp_c, depth)
        slant = delphis.range_m(reply["counts"], c)
        rec.update({"counts": reply["counts"], "sound_speed_mps": round(c, 2),
                    "c_source": src, "water_temp_c": t,
                    "fish_depth_m": depth, "slant_m": round(slant, 3)})
        if medium == "sea":
            dz = None if depth is None else float(depth) - float(boat_modem_depth_m)
            horiz = slant if dz is None else math.sqrt(max(slant * slant - dz * dz, 0.0))
            rec["horizontal_m"] = round(horiz, 3)
            est = self._estimate_fn()
            if est is not None:
                _stamp, blat, blon, e = est
                h_pred = _haversine_m(blat, blon, e["lat"], e["lon"])
                model = math.sqrt(h_pred * h_pred + (dz or 0.0) ** 2)
                rec.update({"model_slant_m": round(model, 3),
                            "residual_m": round(slant - model, 3),
                            "model_unc_m": e.get("uncertainty_m"),
                            "turning": e.get("turning"), "slack": e.get("slack")})
                self._residuals.append((now, slant - model))
        while self._residuals and now - self._residuals[0][0] > ACOUSTIC_RESIDUAL_WINDOW_S:
            self._residuals.popleft()
        return rec

    def range_once(self, now, label=None, medium="sea", temp_c=None):
        reply = self._client.ping(delphis_peer)
        rec = self.measure(reply, now, label, medium, temp_c)
        self.last, self.last_at = rec, now
        if label == "field":
            self._log_fn(rec)
            if rec.get("slant_m") is not None:
                try:
                    w = self._writer_fn()
                    w.named_value_float("ACRNG", rec["slant_m"])
                    if rec.get("residual_m") is not None:
                        w.named_value_float("ACRES", rec["residual_m"])
                except Exception as e:
                    logger.debug("Acoustic NVAL failed: %s", e)
        return rec

    def _append_csv(self, rec, name=None):
        try:
            out_dir, _ = _resolve_recording_dir(subfolder=_survey_day_subfolder())
            os.makedirs(out_dir, exist_ok=True)
            path = os.path.join(out_dir, name or f"acoustic_range_{datetime.now():%Y%m%d}.csv")
            new = not os.path.exists(path) or os.path.getsize(path) == 0
            with open(path, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(ACOUSTIC_LOG_HEADER)
                w.writerow([rec.get(k, "") if rec.get(k) is not None else ""
                            for k in ACOUSTIC_LOG_HEADER])
            return path
        except Exception as e:
            logger.debug("Acoustic range log write failed: %s", e)
            return None

    # -- bench ----------------------------------------------------------
    def bench_command(self, action, addr=None):
        """Status, id, noise, ping, LQI on, or set the fish unit's address."""
        try:
            return self._bench_command(action, addr)
        except delphis.DelphisError as e:
            self._serial_failed(e)
            raise

    def _bench_command(self, action, addr=None):
        with self._lock:
            if self.bench["running"]:
                raise RuntimeError("a burst is running")
            client = self._ensure_client(self._clock())
            if client is None:
                raise RuntimeError(self.error or "no modem port set")
            if action == "status":
                r = client.status()
                if r.get("kind") == "status":
                    self.modem = r
                return r
            if action == "id":
                return client.unique_id()
            if action == "noise":
                return client.noise()
            if action == "lqi":
                return client.set_lqi(True)
            if action == "set_address":
                return client.set_address(int(addr))
            if action == "ping":
                return self.range_once(self._clock(), label="bench")
            raise ValueError(f"unknown action {action!r}")

    def start_burst(self, count, distance_m=None, medium="air", temp_c=None):
        count = max(1, min(DELPHIS_BENCH_MAX_COUNT, int(count)))
        if medium not in ("air", "fresh", "sea"):
            raise ValueError("medium must be air, fresh or sea")
        if medium in ("air", "fresh") and temp_c is None:
            raise ValueError("give the air or water temperature")
        with self._lock:
            if self.bench["running"]:
                raise RuntimeError("a burst is already running")
            if self._ensure_client(self._clock()) is None:
                raise RuntimeError(self.error or "no modem port set")
            self.bench.update({"running": True, "progress": 0, "count": count,
                               "result": None})
        threading.Thread(target=self._burst, daemon=True, name="delphis-burst",
                         args=(count, distance_m, medium, temp_c)).start()

    def _burst(self, count, distance_m, medium, temp_c):
        label = f"bench {medium} {distance_m if distance_m is not None else '?'} m"
        name = f"delphis_bench_{datetime.now():%Y%m%d_%H%M%S}.csv"
        ranges, recs = [], []
        try:
            for i in range(count):
                with self._lock:
                    rec = self.range_once(self._clock(), label=label,
                                          medium=medium, temp_c=temp_c)
                recs.append(rec)
                self._log_fn(rec, name)
                if rec.get("slant_m") is not None:
                    ranges.append(rec["slant_m"])
                self.bench["progress"] = i + 1
            self.bench["result"] = summarize_burst(ranges, count, distance_m, medium,
                                                   temp_c, recs)
            self.bench["result"]["file"] = name
            hist = [h for h in self.bench["history"]
                    if h.get("distance_m") != distance_m or h.get("medium") != medium]
            hist.append(self.bench["result"])
            self.bench["history"] = hist[-20:]
        except Exception as e:
            if isinstance(e, delphis.DelphisError):
                self._serial_failed(e)
            self.bench["result"] = {"error": str(e)}
        finally:
            self.bench["running"] = False

    # -- status ---------------------------------------------------------
    def snapshot(self, now=None):
        now = self._clock() if now is None else now
        last = self.last
        fresh = self.last_at is not None and now - self.last_at <= ACOUSTIC_FRESH_S
        res = [r for _, r in self._residuals]
        return {
            "configured": bool(delphis_port),
            "port": delphis_port or None,
            "peer": delphis_peer,
            "state": self.state,
            "error": self.error,
            "ok_count": self.ok_count,
            "timeout_count": self.timeout_count,
            "timeout_streak": self.timeout_streak,
            "last": last if fresh else None,
            "residual_mean_60s": round(sum(res) / len(res), 3) if res else None,
            "residual_n_60s": len(res),
            "modem": self.modem,
            "bench": {k: v for k, v in self.bench.items()},
            "fit": fit_bench(self.bench["history"]),
        }


def summarize_burst(ranges, count, distance_m, medium, temp_c, recs=None):
    """Mean, spread and timeouts of one bench burst."""
    n = len(ranges)
    out = {"distance_m": distance_m, "medium": medium, "temp_c": temp_c,
           "count": count, "ok": n, "timeouts": count - n}
    if recs:
        cs = [r["sound_speed_mps"] for r in recs if r.get("sound_speed_mps")]
        out["sound_speed_mps"] = cs[0] if cs else None
    if n:
        srt = sorted(ranges)
        mean = sum(ranges) / n
        out["mean_m"] = round(mean, 4)
        out["median_m"] = round(srt[n // 2] if n % 2 else (srt[n // 2 - 1] + srt[n // 2]) / 2, 4)
        out["std_m"] = round(math.sqrt(sum((r - mean) ** 2 for r in ranges) / (n - 1)), 4) if n > 1 else 0.0
        if distance_m is not None:
            out["bias_m"] = round(mean - float(distance_m), 4)
    return out


def fit_bench(history):
    """Least-squares measured = slope x tape + offset over bursts with a
    tape distance (per medium; the most recent medium with >= 2 points)."""
    pts = [(float(h["distance_m"]), h["mean_m"], h["medium"]) for h in history
           if h.get("distance_m") is not None and h.get("mean_m") is not None]
    if not pts:
        return None
    medium = pts[-1][2]
    xy = [(x, y) for x, y, m in pts if m == medium]
    if len(xy) < 2:
        return None
    n = len(xy)
    mx = sum(x for x, _ in xy) / n
    my = sum(y for _, y in xy) / n
    sxx = sum((x - mx) ** 2 for x, _ in xy)
    if sxx <= 0:
        return None
    slope = sum((x - mx) * (y - my) for x, y in xy) / sxx
    offset = my - slope * mx
    rms = math.sqrt(sum((y - (slope * x + offset)) ** 2 for x, y in xy) / n)
    return {"medium": medium, "points": n, "slope": round(slope, 5),
            "offset_m": round(offset, 4), "rms_m": round(rms, 4)}


_acoustic_ranger = AcousticRanger()


@app.route('/delphis', methods=['GET'])
def delphis_state():
    snap = _acoustic_ranger.snapshot()
    snap["ports"] = delphis_ports()
    return jsonify(snap)


@app.route('/delphis/command', methods=['POST'])
def delphis_command():
    data = request.get_json(silent=True) or {}
    try:
        reply = _acoustic_ranger.bench_command(str(data.get("action", "")),
                                               data.get("addr"))
    except Exception as e:
        return jsonify({"success": False, "message": str(e)}), 400
    return jsonify({"success": True, "reply": _json_safe(reply)})


@app.route('/delphis/burst', methods=['POST'])
def delphis_burst():
    data = request.get_json(silent=True) or {}
    try:
        dist = data.get("distance_m")
        temp = data.get("temp_c")
        _acoustic_ranger.start_burst(
            data.get("count", 50),
            None if dist in (None, "") else float(dist),
            str(data.get("medium", "air")),
            None if temp in (None, "") else float(temp))
    except Exception as e:
        return jsonify({"success": False, "message": str(e)}), 400
    return jsonify({"success": True})


def _json_safe(obj):
    if isinstance(obj, dict):
        return {k: _json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (bytes, bytearray)):
        return bytes(obj).decode("latin-1")
    return obj


# --- Startup optics preset -------------------------------------------
_STARTUP_OPTICS_MAX_ATTEMPTS = 20
_STARTUP_OPTICS_RETRY_S = 3.0


def _startup_optics_worker() -> None:
    """After Flask boots, seat the held tilt + the saved default zoom / focus.

    mavlink2rest may not be ready the instant the container starts, so
    retry a bounded number of times with a short sleep between tries.
    The default zoom + focus percentages come from the persisted
    ``optics_default`` config (widget's SET DEFAULT button); this makes
    a cold container come up on the operator's chosen survey rig, just
    like MAX TILT DOWN reseats the mount.

    When ``HAS_ZOOM_FOCUS`` is False (fixed-lens 4k Cam), zoom/focus are
    skipped -- sending them would only poke SERVO11/12 with no receiver.
    """
    writer = get_default_writer()
    default = _sanitize_optics_default(optics_default)
    if HAS_ZOOM_FOCUS:
        logger.info("Startup optics init: tilt=%.1f, zoom_pct=%.2f, focus_pct=%.2f",
                    camera_tilt_deg, default["zoom_pct"], default["focus_pct"])
    else:
        logger.info("Startup optics init: tilt=%.1f (zoom/focus disabled -- fixed lens)",
                    camera_tilt_deg)
    for attempt in range(1, _STARTUP_OPTICS_MAX_ATTEMPTS + 1):
        # Reseat the operator's held tilt (straight down until they move it).
        ok_tilt  = writer.mount_pitch(camera_tilt_deg)
        if HAS_ZOOM_FOCUS:
            ok_zoom  = writer.set_camera_zoom_range(default["zoom_pct"])
            ok_focus = writer.set_camera_focus_range(default["focus_pct"])
        else:
            ok_zoom = True
            ok_focus = True
        if ok_tilt and ok_zoom and ok_focus:
            logger.info("Startup optics init succeeded on attempt %d", attempt)
            return
        logger.debug("Startup optics attempt %d: tilt=%s zoom=%s focus=%s",
                     attempt, ok_tilt, ok_zoom, ok_focus)
        time.sleep(_STARTUP_OPTICS_RETRY_S)
    logger.warning("Startup optics init gave up after %d attempts",
                   _STARTUP_OPTICS_MAX_ATTEMPTS)


def _kick_off_startup_optics() -> None:
    threading.Thread(
        target=_startup_optics_worker, name="startup-optics", daemon=True,
    ).start()


# ---------------------------------------------------------------------------
# Vehicle + optics Flask routes
# ---------------------------------------------------------------------------
@app.route('/vehicle/arm', methods=['POST'])
def vehicle_arm():
    """Arm or disarm the towfish (ArduSub).

    Body: ``{"armed": true|false}``. No safeguards beyond what ArduSub
    itself enforces -- widget is the primary control surface for the
    field operator and needs to be able to disarm mid-run.
    """
    data = request.get_json(silent=True) or {}
    if 'armed' not in data:
        return jsonify({"success": False, "message": "armed required"}), 400
    want_armed = bool(data['armed'])
    ok = get_default_writer().arm(want_armed)
    if ok:
        _note_commanded_vehicle_state(armed=want_armed)
    if ok and want_armed:
        # Do not wait for the next HEARTBEAT-cache refresh when arming from
        # MANUAL: start the launch-safe wing command immediately.
        hb = _cached_heartbeat_snapshot()
        if hb.get("custom_mode") == MODE_MANUAL:
            _set_thrust_command("up", LAUNCH_LIFT_PWM, source="launch_guard")
    elif ok:
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="launch_guard")
    return jsonify({"success": ok, "armed": want_armed}), (200 if ok else 502)


@app.route('/vehicle/mode', methods=['POST'])
def vehicle_mode():
    """Set ArduSub flight mode via COMMAND_LONG DO_SET_MODE."""
    data = request.get_json(silent=True) or {}
    mode_name = str(data.get('mode', '')).strip().lower()
    if mode_name not in _ALLOWED_MODE_NAMES:
        return jsonify({
            "success": False,
            "message": f"mode must be one of {sorted(_ALLOWED_MODE_NAMES)}",
        }), 400
    requested_mode = _ALLOWED_MODE_NAMES[mode_name]
    ok = get_default_writer().set_mode(requested_mode)
    if ok:
        _note_commanded_vehicle_state(custom_mode=requested_mode)
    if (ok and requested_mode == MODE_MANUAL
            and _cached_heartbeat_snapshot().get("armed") is True):
        # Prime RC3 before the autopilot's next HEARTBEAT reports the new
        # mode so an already-armed fish drives its wings up immediately.
        _set_thrust_command("up", LAUNCH_LIFT_PWM, source="launch_guard")
    elif ok:
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="launch_guard")
    return jsonify({"success": ok, "mode": mode_name}), (200 if ok else 502)


_camera_tilt_lock = threading.Lock()


def _command_camera_tilt(pitch_deg):
    """Send the mount to ``pitch_deg`` and remember it as the held tilt.

    The angle is only stored (and persisted) once mavlink2rest accepts
    the command, so a dropped write leaves the next arrow press stepping
    from where the mount really is rather than from a phantom target.
    """
    global camera_tilt_deg
    pitch_deg = _sanitize_camera_tilt_deg(pitch_deg, camera_tilt_deg)
    ok = get_default_writer().mount_pitch(pitch_deg)
    if ok:
        camera_tilt_deg = pitch_deg
        _persist_config()
    return ok


@app.route('/vehicle/tilt-down', methods=['POST'])
def vehicle_tilt_down():
    with _camera_tilt_lock:
        ok = _command_camera_tilt(TILT_PITCH_DOWN_DEG)
    return jsonify({"success": ok, "pitch_deg": camera_tilt_deg}), (200 if ok else 502)


def camera_tilt_step_deg():
    """Mount angle covered by CAMERA_TILT_STEP_PWM of SERVO16 travel."""
    deg_per_us = ((TILT_MOUNT_PITCH_MAX_DEG - TILT_MOUNT_PITCH_MIN_DEG)
                  / (TILT_PWM_MAX - TILT_PWM_MIN))
    return CAMERA_TILT_STEP_PWM * deg_per_us


@app.route('/vehicle/tilt', methods=['POST'])
def vehicle_tilt_step():
    """Step the held camera tilt up or down.

    Body: ``{"direction": "up"|"down"}``. Steps CAMERA_TILT_STEP_PWM of
    servo travel (converted to degrees, since the mount takes angles) from
    the last commanded angle, clamped to the mount's pitch limits. The
    mount holds the result until another step or TILT DOWN.
    """
    data = request.get_json(silent=True) or {}
    direction = str(data.get('direction', '')).strip().lower()
    if direction not in ('up', 'down'):
        return jsonify({"success": False,
                        "message": "direction must be up or down"}), 400
    step = camera_tilt_step_deg() * (1 if direction == 'up' else -1)
    with _camera_tilt_lock:
        ok = _command_camera_tilt(camera_tilt_deg + step)
    return jsonify({"success": ok, "pitch_deg": camera_tilt_deg}), (200 if ok else 502)


@app.route('/vehicle/thrust', methods=['POST'])
def vehicle_thrust():
    """Start / keep-alive an operator Z-axis RC override (depth jog).

    Body: ``{"direction": "up"|"down"|"stop", "pwm": <optional int>}``.
    Each POST extends the override lifetime by ``_THRUST_KEEPALIVE_S`` so
    if the frontend stops sending (tab close, network glitch, released
    button), the backend releases the override on its own within a short
    window and AltHold takes back over.

    ``pwm`` lets the operator tune the jog strength from the widget (how
    hard to drive the vertical thrusters). It falls back to the persisted
    ``jog_up_pwm`` / ``jog_down_pwm`` when omitted, so the widget only has
    to send the direction; it is still clamped to ``Z_PWM_MIN``..
    ``Z_PWM_MAX`` when supplied so a stale tab cannot exceed the
    hardware envelope.

    This is the *operator* path -- an operator hit here always beats
    the surf-track controller and starts a cooldown so the loop stays
    off the channel long enough for AltHold to catch the new depth.
    """
    data = request.get_json(silent=True) or {}
    direction = str(data.get('direction', '')).strip().lower()
    if direction in ('', 'stop'):
        _set_thrust_command(None, Z_PWM_NEUTRAL, source="operator")
        return jsonify({"success": True, "direction": "stop"})
    if direction not in ('up', 'down'):
        return jsonify({"success": False,
                        "message": "direction must be up/down/stop"}), 400

    default_pwm = jog_up_pwm if direction == 'up' else jog_down_pwm
    pwm = default_pwm
    if data.get('pwm') is not None:
        try:
            pwm = int(round(float(data['pwm'])))
        except (TypeError, ValueError):
            return jsonify({"success": False,
                            "message": "pwm must be numeric"}), 400
    pwm = max(Z_PWM_MIN, min(Z_PWM_MAX, pwm))

    accepted = _set_thrust_command(direction, pwm, source="operator")
    if not accepted:
        return jsonify({
            "success": False,
            "message": "armed MANUAL launch guard owns RC3 at full up",
        }), 409
    return jsonify({"success": True, "direction": direction, "pwm": pwm})


@app.route('/vehicle/thrust/stop', methods=['POST'])
def vehicle_thrust_stop():
    _set_thrust_command(None, Z_PWM_NEUTRAL, source="operator")
    return jsonify({"success": True, "direction": "stop"})


@app.route('/vehicle/autoright', methods=['POST'])
def vehicle_autoright():
    """Auto-righting settings: ``enabled``, ``vertical_pwm``, ``roll_frac``,
    and ``reset_twist`` (true zeroes the tether twist count)."""
    global autoright_enabled, autoright_vertical_pwm, autoright_roll_frac
    data = request.get_json(silent=True) or {}
    if "vertical_pwm" in data:
        try:
            v = float(data["vertical_pwm"])
        except (TypeError, ValueError):
            return jsonify({"success": False,
                            "message": "vertical_pwm must be a number"}), 400
        if not (AUTORIGHT_VERTICAL_PWM_MIN <= v <= AUTORIGHT_VERTICAL_PWM_MAX):
            return jsonify({"success": False,
                            "message": f"vertical_pwm must be between {AUTORIGHT_VERTICAL_PWM_MIN} and {AUTORIGHT_VERTICAL_PWM_MAX} us"}), 400
        autoright_vertical_pwm = _sanitize_autoright_vertical_pwm(v)
    if "roll_frac" in data:
        try:
            v = float(data["roll_frac"])
        except (TypeError, ValueError):
            return jsonify({"success": False,
                            "message": "roll_frac must be a number"}), 400
        if not (0.0 <= v <= 1.0):
            return jsonify({"success": False,
                            "message": "roll_frac must be between 0 and 1"}), 400
        autoright_roll_frac = _sanitize_autoright_roll_frac(v)
    if data.get("reset_twist"):
        _autoright.reset_twist()
    if "enabled" in data:
        autoright_enabled = bool(data["enabled"])
        if autoright_enabled:
            _autoright.enable()
        else:
            _autoright.disable()
    _persist_config()
    return jsonify({"success": True, **_autoright.snapshot()})


@app.route('/vehicle/calibration', methods=['POST'])
def vehicle_calibration():
    """Autotune calibration cards.

    ``{"session": true|false, "mission_speed": m/s}`` starts or ends a
    session (holding the base depth between cards). ``{"card": name,
    "params": {...}, "budget_s": s, "leg": n, "mission_speed": m/s}``
    starts a card now (starting a session if none is on). Cards:
    ``trim`` (params ``depth``), ``steps``, ``ramp-dive``, ``coast``,
    ``coast+steps``.
    """
    data = request.get_json(silent=True) or {}
    speed = data.get("mission_speed")
    try:
        speed = None if speed is None else float(speed)
    except (TypeError, ValueError):
        return jsonify({"success": False, "message": "mission_speed must be a number"}), 400
    if "session" in data and not data.get("card"):
        if data["session"]:
            _calibration.start_session(speed)
        else:
            _calibration.stop_session()
        return jsonify({"success": True, **_calibration.snapshot()})
    card = data.get("card")
    if not card:
        return jsonify({"success": False, "message": "give a card or session"}), 400
    try:
        budget = float(data.get("budget_s", 90.0))
        if not 10.0 <= budget <= 600.0:
            raise ValueError
    except (TypeError, ValueError):
        return jsonify({"success": False, "message": "budget_s must be 10-600 s"}), 400
    try:
        snap = _calibration.start_card(card, data.get("params") or {}, budget,
                                       leg=data.get("leg"), mission_speed=speed)
    except ValueError as e:
        return jsonify({"success": False, "message": str(e)}), 400
    return jsonify({"success": True, **snap})


@app.route('/vehicle/calibration/stop', methods=['POST'])
def vehicle_calibration_stop():
    """End the running card (the fish returns to the base depth); with
    ``{"session": false}`` also end the session and release the stick."""
    data = request.get_json(silent=True) or {}
    if data.get("session") is False:
        _calibration.stop_session()
    else:
        _calibration.stop_card()
    return jsonify({"success": True, **_calibration.snapshot()})


@app.route('/vehicle/surftrack', methods=['POST'])
def vehicle_surftrack():
    """Enable, disable, or re-tune the towfish surf-track altitude hold.

    Body::

        {"enabled": true|false,
         "target_altitude_m": <optional float, 1..6>}

    When ``enabled`` is true the endpoint first commands ALT_HOLD on the
    autopilot (the loop only makes sense inside that mode -- RC3 there
    biases a depth setpoint, not raw thrust), then starts the
    controller. When false it stops the controller and releases any
    RC3 override the controller was pushing; the operator's own jog
    is left untouched.

    ``target_altitude_m`` is persisted through :func:`_persist_config`
    so the value survives an extension restart, and is applied whether
    the loop is currently enabled or not so the widget can pre-set the
    goal before engaging.
    """
    data = request.get_json(silent=True) or {}
    if "target_altitude_m" in data:
        try:
            v = float(data["target_altitude_m"])
        except (TypeError, ValueError):
            return jsonify({"success": False,
                            "message": "target_altitude_m must be a number"}), 400
        if not (SURF_TARGET_ALTITUDE_MIN_M <= v <= SURF_TARGET_ALTITUDE_MAX_M):
            return jsonify({"success": False,
                            "message": f"target_altitude_m must be between {SURF_TARGET_ALTITUDE_MIN_M} and {SURF_TARGET_ALTITUDE_MAX_M} m"}), 400
        _surftrack.set_target_altitude_m(v)

    if "enabled" not in data:
        return jsonify({"success": True, **_surftrack.snapshot()})

    want_enabled = bool(data["enabled"])
    if want_enabled:
        # Force ALT_HOLD before enabling. If the vehicle rejects the
        # mode change we still enable the controller -- it will report
        # ``mode_not_alt_hold`` in its hold state, which is more useful
        # than a silent no-op.
        get_default_writer().set_mode(MODE_ALT_HOLD)
        _surftrack.enable()
    else:
        _surftrack.disable()
    return jsonify({"success": True, **_surftrack.snapshot()})


@app.route('/optics/focus', methods=['POST'])
def optics_focus():
    """Absolute or relative focus RANGE.

    Body accepts either ``{"pct": <0..100>}`` for an absolute focus
    RANGE, or ``{"delta_pct": <±float>}`` for a relative nudge from the
    live SERVO12 PWM. ``{"trim": true}`` snaps back to the survey trim
    (61.03% ≈ SERVO12=1639).
    """
    data = request.get_json(silent=True) or {}
    if data.get('trim'):
        pct = FOCUS_TRIM_PCT
    elif 'pct' in data:
        try:
            pct = float(data['pct'])
        except (TypeError, ValueError):
            return jsonify({"success": False, "message": "pct must be a number"}), 400
    elif 'delta_pct' in data:
        try:
            delta = float(data['delta_pct'])
        except (TypeError, ValueError):
            return jsonify({"success": False,
                            "message": "delta_pct must be a number"}), 400
        cur_pwm = _current_servo_pwm(12)
        cur_pct = focus_pwm_to_pct(cur_pwm) if cur_pwm else FOCUS_TRIM_PCT
        pct = cur_pct + delta
    else:
        return jsonify({"success": False,
                        "message": "pct, delta_pct, or trim required"}), 400
    pct = max(0.0, min(100.0, pct))
    ok = get_default_writer().set_camera_focus_range(pct)
    return jsonify({
        "success": ok, "pct": round(pct, 2),
        "expected_pwm": focus_pct_to_pwm(pct),
    }), (200 if ok else 502)


@app.route('/optics/zoom', methods=['POST'])
def optics_zoom():
    """Absolute zoom RANGE.

    Body accepts either ``{"preset": "out" | "half" | "full"}`` (the three
    verified radcam presets) or ``{"pct": <0..100>}`` for an arbitrary
    RANGE -- used by the OPTICS PRESETS chips to jump zoom + focus back
    to a saved rig without needing new HTTP verbs.
    """
    data = request.get_json(silent=True) or {}
    preset = str(data.get('preset', '')).strip().lower()
    if preset:
        if preset not in ZOOM_PRESETS_PCT:
            return jsonify({
                "success": False,
                "message": f"preset must be one of {sorted(ZOOM_PRESETS_PCT)}",
            }), 400
        pct = ZOOM_PRESETS_PCT[preset]
    elif 'pct' in data:
        try:
            pct = float(data['pct'])
        except (TypeError, ValueError):
            return jsonify({"success": False, "message": "pct must be a number"}), 400
        pct = max(0.0, min(100.0, pct))
    else:
        return jsonify({"success": False,
                        "message": "preset or pct required"}), 400
    ok = get_default_writer().set_camera_zoom_range(pct)
    return jsonify({
        "success": ok,
        "preset": preset or None,
        "pct": round(pct, 2),
    }), (200 if ok else 502)


@app.route('/optics/awb', methods=['POST'])
def optics_awb():
    """Manual one-shot RadCam auto white-balance."""
    ok = trigger_awb_once()
    return jsonify({
        "success": ok,
        "last_error": _awb_last_error if not ok else None,
    }), (200 if ok else 502)


@app.route('/start', methods=['GET'])
def start():
    """Start an RTSP (H.264 or H.265) recording session.

    Mutually exclusive with timelapse and transect modes. The actual
    GStreamer pipeline lives in a background ``RecordingSession``
    watchdog thread that auto-restarts on RTSP drops or file stalls;
    this handler just sets up sidecars and kicks the watchdog off via
    :func:`_start_video_session`. Only the /stop route ever asks the
    session to actually stop -- every other exit (ERROR/EOS/stall) is
    treated as something the watchdog should recover from.
    """
    with _mode_lock:
        if mode == MODE_VIDEO:
            return jsonify({"success": False, "message": "Already recording"}), 400
        if mode == MODE_TIMELAPSE:
            return jsonify({"success": False,
                            "message": "Timelapse is active; stop it first"}), 409
        if mode == MODE_TRANSECT:
            return jsonify({"success": False,
                            "message": "Transect monitor is active; disable it first"}), 409
        try:
            _start_video_session(base_prefix="video_rtsp",
                                 target_mode=MODE_VIDEO)
            return jsonify({"success": True})
        except Exception as e:
            logger.exception("Error in /start")
            return jsonify({"success": False, "message": str(e)}), 500

@app.route('/stop', methods=['GET'])
def stop():
    """Stop the active manual RecordingSession and finalise sidecars.

    Only stops sessions started via /start (mode == MODE_VIDEO). A
    transect-mode session is owned by the monitor and must be stopped
    via /transect/disable so the monitor can update its own state
    cleanly.
    """
    with _mode_lock:
        if mode != MODE_VIDEO:
            if mode == MODE_TRANSECT:
                return jsonify({"success": False,
                                "message": "Transect monitor is active; use /transect/disable"}), 409
            return jsonify({"success": True, "message": "Not recording"})
        try:
            _stop_video_session()
            return jsonify({"success": True})
        except Exception as e:
            logger.exception("Error in /stop")
            # _stop_video_session resets mode to IDLE in its own finally
            # path -- here we just surface the error to the caller.
            return jsonify({"success": False, "message": str(e)}), 500


@app.route('/usb/wipe', methods=['POST'])
def usb_wipe():
    """Erase the attached USB drive and remount it empty.

    Refuses while any recorder mode is active, or while the transect
    monitor owns the session, so a wipe cannot yank the filesystem out
    from under an in-flight file. Requires ``{"confirm": true}`` so a
    stray POST cannot format the stick.
    """
    data = request.get_json(silent=True) or {}
    if data.get("confirm") is not True:
        return jsonify({"success": False,
                        "message": "confirm must be true"}), 400
    if mode != MODE_IDLE:
        return jsonify({"success": False,
                        "message": f"Cannot wipe USB while {mode} active"}), 409
    if _transect_monitor is not None and _transect_monitor.state != "disabled":
        return jsonify({"success": False,
                        "message": "Cannot wipe USB while transect monitor is enabled"}), 409
    if usb_recording:
        return jsonify({"success": False,
                        "message": "Cannot wipe USB while recording to it"}), 409
    try:
        result = usb_storage.wipe()
    except Exception as e:
        logger.exception("USB wipe raised")
        return jsonify({"success": False, "message": str(e)}), 500
    if not result.get("ok"):
        return jsonify({
            "success": False,
            "message": result.get("message") or "USB wipe failed",
            "usb_storage": result.get("status"),
        }), 500
    logger.info("USB wipe complete: %s", result.get("message"))
    return jsonify({
        "success": True,
        "message": result.get("message"),
        "usb_storage": result.get("status"),
    })


@app.route('/status', methods=['GET'])
def get_status():
    """Status of whichever mode is currently active.

    ``mode`` plus the video-specific or timelapse-specific blocks let
    the widget switch UI without juggling two separate endpoints.
    """
    global recording, start_time, usb_recording
    try:
        # Auto-clean if the watchdog thread died unexpectedly while video mode
        # was supposed to be active (e.g. uncaught exception in _run_one).
        if mode == MODE_VIDEO and (_session is None or not _session.is_alive()):
            logger.warning("Recording session is no longer alive; clearing mode")
            log_event("session_died", "RecordingSession watchdog exited unexpectedly")
            recording = False
            usb_recording = False
            start_time = None
            _set_mode(MODE_IDLE)

        # Video stats
        sess = _session
        rtsp_alive = bool(sess and sess.is_alive())
        gst_errors = sess.gst_errors if sess else 0
        gst_warnings = sess.gst_warnings if sess else 0
        file_stalls = sess.file_stalls if sess else 0
        restarts = sess.restart_count if sess else 0
        video_codec = sess.codec if sess else None
        last_exit = sess.last_exit if sess else None
        current_part_path = sess.last_pattern if sess else None

        if mode == MODE_IDLE:
            health = "idle"
        elif mode == MODE_VIDEO:
            if not rtsp_alive or gst_errors > 0:
                health = "failed"
            elif gst_warnings > 0 or file_stalls > 0 or restarts > 0:
                health = "degraded"
            else:
                health = "healthy"
        else:  # timelapse
            tl = _timelapse
            if tl is None or not tl.is_alive():
                health = "failed"
            elif tl.miss_count > 0 and tl.snap_count == 0:
                health = "failed"
            elif tl.miss_count > 0:
                health = "degraded"
            else:
                health = "healthy"

        # File size of the most recent in-progress part.
        file_size_mb = 0.0
        if current_part_path and os.path.exists(current_part_path):
            file_size_mb = round(os.path.getsize(current_part_path) / (1024 * 1024), 1)

        # Timelapse stats
        tl = _timelapse
        timelapse_block = {
            "active": mode == MODE_TIMELAPSE,
            "snap_count": tl.snap_count if tl else 0,
            "miss_count": tl.miss_count if tl else 0,
            "last_snap_size_bytes": tl.last_snap_size_bytes if tl else 0,
            "last_snap_path": (os.path.basename(tl.last_snap_path)
                               if tl and tl.last_snap_path else None),
            "last_snap_at": (tl.last_snap_at.isoformat()
                             if tl and tl.last_snap_at else None),
            # Snap-vs-telemetry sync skew (ms) for the most recent
            # frame; small numbers mean the EXIF GPS/heading was
            # sampled in the same wall-clock window as the JPEG.
            "last_sync_skew_ms": (tl.last_sync_skew_ms
                                  if tl and tl.last_sync_skew_ms is not None
                                  else -1.0),
            "snapshot_url": snapshot_url,
        }

        # Disk-free for the *active* recording target so the UI shows
        # the right number when writing to USB. Falls back to the local
        # extension volume otherwise.
        # A transect leg records through either the video session or the
        # timelapse session depending on its capture type, so check both;
        # keying transect on ``tl`` alone reported the SD card's free space
        # under the USB label for every video transect.
        active_dir = None
        if mode in (MODE_TIMELAPSE, MODE_TRANSECT) and tl is not None:
            active_dir = tl._survey_dir
        elif mode in (MODE_VIDEO, MODE_TRANSECT) and sess is not None:
            active_dir = sess._out_dir
        disk_free = _read_disk_free_mb(active_dir)
        # One ATTITUDE read shared by the optics tilt and the widget's
        # attitude indicator.
        status_attitude = get_towfish_attitude() or {}
        local_disk_free = _read_disk_free_mb(LOCAL_RECORDING_DIR)
        active_start = start_time if mode == MODE_VIDEO else (tl.start_time if (tl and mode == MODE_TIMELAPSE) else None)

        usb_status = usb_storage.get_status()

        resp = jsonify({
            "mode": mode,
            "recording": recording,
            "start_time": active_start.isoformat() if active_start else None,
            "duration_seconds": round((datetime.now() - active_start).total_seconds(), 1) if active_start else 0,
            "rtsp_process_alive": rtsp_alive,
            "rtsp_endpoint": RTSP_ENDPOINT,
            "file_size_mb": file_size_mb,
            "current_part": (os.path.basename(current_part_path)
                              if current_part_path else None),
            "restarts": restarts,
            "video_codec": video_codec,
            "last_exit": last_exit,
            # disk_free_mb tracks the active recording target so the UI
            # warns based on whichever drive the operator is actually
            # filling. local_disk_free_mb is the local extension volume,
            # always reported so the UI can compare both tiers.
            "disk_free_mb": disk_free,
            "local_disk_free_mb": local_disk_free,
            "gst_errors": gst_errors,
            "gst_warnings": gst_warnings,
            "file_stalls": file_stalls,
            "health": health,
            "container_format": container_format,
            "stream_protocol": stream_protocol,
            "timelapse": timelapse_block,
            # Storage selection + USB drive state for the storage card.
            "storage_preference": storage_preference,
            "usb_storage": usb_status,
            "usb_recording": usb_recording,
            "usb_failover_count": usb_failover_count,
            "usb_failover_reason": usb_failover_reason,
            "active_storage": "usb" if usb_recording else (
                "local" if mode != MODE_IDLE else None),
            # Per-poll snapshot of the automatic transect monitor. Null
            # when the monitor was never enabled; otherwise contains
            # the state machine state, last mission/nav telemetry, leg
            # count and per-event diagnostic strings (see
            # TransectMonitor.snapshot for the schema).
            "transect": (_transect_monitor.snapshot()
                         if _transect_monitor is not None else None),
            # Vehicle state -- armed bit + custom_mode string + baro depth
            # for the cockpit widget's persistent status strip.
            "vehicle": get_vehicle_status_snapshot(),
            # Live depth-jog RC3 override so the widget can show the
            # simulated pilot input the autopilot is actually receiving.
            "thrust": get_thrust_status_snapshot(),
            # Shore-launch interlock: armed MANUAL always commands full-up
            # wing collective so the passively diving fish cannot strike
            # bottom while the boat drives away.
            "launch_lift": _launch_lift_guard.snapshot(),
            "towed_position": _towfish_position.snapshot(),
            "transect_spacing": _transect_spacing.snapshot(),
            # Surf-track altitude-hold controller state. Always present
            # (populated by the module singleton) so the widget can
            # render the state machine without null checks.
            "surftrack": _surftrack.snapshot(),
            # Height above the seabed at the fish's estimated position,
            # whether or not SURF TRACK is on.
            "towfish_altitude": towfish_altitude_snapshot(),
            # Auto-righting: independent of SURF TRACK, plus the tether
            # twist count.
            "autoright": _autoright.snapshot(),
            "calibration": _calibration.snapshot(),
            # UTC clock bridge: whether the fish's autopilot has been
            # given a real epoch yet, and what source is behind it.
            # Widget uses this to warn when logs will open with an
            # RTC = 0 (dataflash) so the operator knows before arming.
            "time_sync": _time_sync.snapshot(),
            # The estimate streamed to the fish's autopilot as GPS_INPUT
            # (logged, never used by the EKF), and the one-time restart
            # prompt after GPS1_TYPE changes.
            "autopilot_position": _autopilot_position.snapshot(),
            # Boat-to-fish acoustic range against the model's prediction
            # (log only).
            "acoustic_range": _json_safe(_acoustic_ranger.snapshot()),
            # Result of the startup towfish parameter enforcement pass.
            # An operator seeing corrections here after every boot is
            # being told something else keeps resetting the autopilot.
            "param_enforce": _param_enforce_snapshot(),
            # ATC_ANG_RLL_P = 0 means nothing levels the fish in a turn.
            # The widget shows ``message`` whenever ``level`` is set.
            "roll_p_warning": roll_p_warning_snapshot(),
            # BlueBoat Ping sonar (DISTANCE_SENSOR) -- water depth under
            # the surface craft. Null when the boat is unreachable.
            "ping_sonar": get_ping_sonar_snapshot(),
            # Buffered soundings behind the altitude calculation. An
            # empty buffer or a null delay is why EXIF altitude would be
            # missing, so surface it rather than making the operator
            # discover it in the CSV after the survey.
            "sonar_history": _sonar_history.snapshot(),
            # Live tilt / focus / zoom PWM readouts so the OPTICS tab
            # can render a phosphor readout without a separate call.
            "optics": get_optics_snapshot(attitude=status_attitude),
            # Towfish roll/pitch (deg, +roll right-down, +pitch nose-up)
            # for the widget's attitude indicator.
            "attitude": {
                "roll": (round(status_attitude['roll'], 1)
                         if status_attitude.get('roll') is not None else None),
                "pitch": (round(status_attitude['pitch'], 1)
                          if status_attitude.get('pitch') is not None else None),
            },
            # Camera capability flag -- widget hides ZOOM/FOCUS controls,
            # mini cells, and presets when False. Kept on /status (rather
            # than a persisted config key) so a future on-the-fly picker
            # can promote it without changing the widget contract.
            "has_zoom_focus": HAS_ZOOM_FOCUS,
            # AWB timer state so the toggle UI can show whether the
            # 2-min loop is actively running.
            "awb_loop_enabled": awb_loop_enabled,
            "awb_loop_active": (_awb_thread is not None and _awb_thread.is_alive()),
            "awb_last_success_at": (_awb_last_success_at.isoformat()
                                     if _awb_last_success_at else None),
            "awb_last_error": _awb_last_error,
        })
        resp.headers['Cache-Control'] = 'no-store'
        return resp
    except Exception as e:
        logger.error(f"Error in status endpoint: {str(e)}")
        return jsonify({"success": False, "message": str(e)}), 500

def _recording_roots():
    """Yield ``(label, root_path)`` for each storage tier that may hold
    recordings. ``label`` is ``"local"`` or ``"usb"`` and matches the
    optional ``?storage=`` selector on /download. The USB tier is only
    yielded when the drive is currently mounted; an unmounted USB
    contributes nothing to the listing.
    """
    yield "local", LOCAL_RECORDING_DIR
    usb_root = usb_storage.get_base_dir()
    if usb_root:
        yield "usb", usb_root


@app.route('/list', methods=['GET'])
def list_videos():
    """Return on-disk recordings across local + USB storage tiers.

    Each entry carries a ``storage`` field (``"local"`` or ``"usb"``)
    so the UI knows which drive it lives on; the download route reads
    the same field from the ``?storage=`` query string.
    """
    try:
        os.makedirs(LOCAL_RECORDING_DIR, exist_ok=True)

        videos = []
        timelapses = []
        for storage, root in _recording_roots():
            if not os.path.isdir(root):
                continue
            try:
                names = os.listdir(root)
            except Exception:
                continue
            for name in names:
                full = os.path.join(root, name)
                if os.path.isdir(full) and (name.startswith("survey_")
                                            or name.startswith("timelapse_")
                                            or name.startswith("transect_")):
                    # Count JPEGs recursively. survey_* folders are flat
                    # (single-folder layout); legacy transect_* nested one
                    # wpNN/ subfolder per leg -- os.walk covers both.
                    jpgs = 0
                    try:
                        for _root, _dirs, _files in os.walk(full):
                            jpgs += sum(1 for f in _files if f.endswith('.jpg'))
                    except Exception:
                        jpgs = 0
                    if jpgs > 0 or name.startswith(("survey_", "timelapse_")):
                        timelapses.append({
                            "name": name,
                            "snap_count": jpgs,
                            "storage": storage,
                        })
                elif name.endswith(('.mp4', '.ts')):
                    videos.append({"name": name, "storage": storage})
        videos.sort(key=lambda v: v["name"], reverse=True)
        timelapses.sort(key=lambda t: t["name"], reverse=True)
        return jsonify({"videos": videos, "timelapses": timelapses})
    except Exception as e:
        logger.error(f"Error in list endpoint: {str(e)}")
        return jsonify({"success": False, "message": str(e)}), 500

@app.route('/download/<path:filename>')
def download(filename):
    """Download any file under the local extension volume *or* the USB
    Towfish/ root (incl. ``timelapse_*/<jpg>``).

    The optional ``?storage=`` query string picks which root to serve
    from: ``"local"`` (default, preserves the historical behaviour) or
    ``"usb"`` (the mounted USB drive's Towfish/ folder). Path-traversal
    is guarded by realpath comparison against the chosen root.
    """
    try:
        storage = request.args.get('storage', 'local').strip().lower()
        if storage == 'usb':
            usb_root = usb_storage.get_base_dir()
            if not usb_root or not os.path.isdir(usb_root):
                return jsonify({"success": False,
                                "message": "USB storage not mounted"}), 404
            root = os.path.realpath(usb_root)
        else:
            root = os.path.realpath(LOCAL_RECORDING_DIR)

        full = os.path.realpath(os.path.join(root, filename))
        # Path-traversal guard: never serve outside the chosen root.
        if not full.startswith(root + os.sep):
            return jsonify({"success": False, "message": "Invalid path"}), 400
        if not os.path.exists(full):
            return jsonify({"success": False, "message": "Not found"}), 404
        return send_file(full, as_attachment=True)
    except Exception as e:
        logger.error(f"Error in download endpoint: {str(e)}")
        return jsonify({"success": False, "message": str(e)}), 500

@app.route('/filesize', methods=['GET'])
def get_filesize():
    """Return the active recording's size, or the most-recent file if idle.

    For timelapse the "size" is the cumulative bytes written to the
    active session folder, and the "filename" is the folder name.
    """
    try:
        video_dir = LOCAL_RECORDING_DIR

        if mode == MODE_VIDEO:
            sess = _session
            if sess and sess.last_pattern and os.path.exists(sess.last_pattern):
                path = sess.last_pattern
                # Sum every part written so far so the displayed size matches
                # the *whole* recording, not just the current splitmuxsink fragment.
                total = sum(
                    os.path.getsize(p) for p in list_session_parts(sess.first_part_path)
                    if os.path.exists(p)
                )
                return jsonify({
                    "success": True,
                    "filename": os.path.basename(path),
                    "size_bytes": total,
                    "recording": True,
                    "mode": mode,
                })

        if mode == MODE_TRANSECT:
            # Video transect: current leg .ts size.
            sess = _session
            if sess and sess.last_pattern and os.path.exists(sess.last_pattern):
                path = sess.last_pattern
                # For transect we report just the *current leg* size --
                # one file per WP, so summing across legs would be
                # misleading. The total-session size is implicit in the
                # transect_*_manifest.ndjson sidecar.
                return jsonify({
                    "success": True,
                    "filename": os.path.basename(path),
                    "size_bytes": os.path.getsize(path),
                    "recording": True,
                    "mode": mode,
                })
            # Image transect: survey-day folder name + cumulative bytes
            # written this session (tracked incrementally so we don't
            # re-stat a whole day of files every poll).
            tl = _timelapse
            if tl is not None and tl.last_snap_path:
                return jsonify({
                    "success": True,
                    "filename": os.path.basename(tl._survey_dir),
                    "size_bytes": tl.bytes_written,
                    "recording": True,
                    "mode": mode,
                    "snap_count": tl.snap_count,
                })

        if mode == MODE_TIMELAPSE:
            tl = _timelapse
            if tl is not None:
                return jsonify({
                    "success": True,
                    "filename": os.path.basename(tl._survey_dir),
                    "size_bytes": tl.bytes_written,
                    "recording": True,
                    "mode": mode,
                    "snap_count": tl.snap_count,
                })

        # Idle: report the most recent on-disk video.
        path = None
        filename = None
        if os.path.exists(video_dir):
            files = [f for f in os.listdir(video_dir) if f.endswith(('.mp4', '.ts'))]
            files.sort(reverse=True)
            if files:
                filename = files[0]
                path = os.path.join(video_dir, filename)

        if path and os.path.exists(path):
            return jsonify({
                "success": True,
                "filename": filename,
                "size_bytes": os.path.getsize(path),
                "recording": False,
                "mode": mode,
            })
        return jsonify({
            "success": True,
            "filename": None,
            "size_bytes": 0,
            "recording": False,
            "mode": mode,
        })
    except Exception as e:
        logger.error(f"Error in filesize endpoint: {str(e)}")
        return jsonify({"success": False, "message": str(e)}), 500

# ---------------------------------------------------------------------------
# Timelapse (2 Hz HTTP snap) endpoints
# ---------------------------------------------------------------------------

@app.route('/timelapse/start', methods=['GET'])
def timelapse_start():
    """Start the 2 Hz HTTP-snap timelapse loop.

    Mutually exclusive with video recording (HTTP 409 if a recording
    is already running).
    """
    global _timelapse, usb_recording
    with _mode_lock:
        if mode == MODE_TIMELAPSE:
            return jsonify({"success": False, "message": "Timelapse already running"}), 400
        if mode == MODE_VIDEO:
            return jsonify({"success": False,
                            "message": "Video recording is active; stop it first"}), 409
        try:
            subfolder = _survey_day_subfolder()
            source_tag = _make_source_tag("tl")
            out_dir, on_usb = _resolve_recording_dir(subfolder=subfolder)
            session = TimelapseSession(snap_url=snapshot_url, out_dir=out_dir,
                                       source_tag=source_tag)
            session.on_usb = on_usb
            try:
                session.start()
            except Exception as e:
                logger.exception("Failed to start TimelapseSession")
                return jsonify({"success": False, "message": str(e)}), 500
            _timelapse = session
            usb_recording = on_usb
            _set_mode(MODE_TIMELAPSE)
            storage_label = "USB" if on_usb else "local"
            logger.info("Timelapse started: %s (snap_url=%s, storage=%s)",
                        out_dir, snapshot_url, storage_label)
            return jsonify({
                "success": True,
                "folder": os.path.basename(out_dir),
                "snapshot_url": snapshot_url,
                "storage": "usb" if on_usb else "local",
            })
        except Exception as e:
            logger.exception("Error in /timelapse/start")
            return jsonify({"success": False, "message": str(e)}), 500

@app.route('/timelapse/stop', methods=['GET'])
def timelapse_stop():
    """Stop the active timelapse loop and return final stats."""
    global _timelapse, usb_recording
    with _mode_lock:
        if mode != MODE_TIMELAPSE:
            return jsonify({"success": True, "message": "Not running"})
        try:
            session = _timelapse
            _timelapse = None
            stats = {"snap_count": 0, "miss_count": 0, "folder": None}
            if session is not None:
                session.stop()
                stats["snap_count"] = session.snap_count
                stats["miss_count"] = session.miss_count
                if session.last_snap_path:
                    stats["folder"] = os.path.basename(os.path.dirname(session.last_snap_path))
            usb_recording = False
            _set_mode(MODE_IDLE)
            logger.info("Timelapse stopped: snaps=%d misses=%d",
                        stats["snap_count"], stats["miss_count"])
            return jsonify({"success": True, **stats})
        except Exception as e:
            logger.exception("Error in /timelapse/stop")
            _set_mode(MODE_IDLE)
            return jsonify({"success": False, "message": str(e)}), 500

@app.route('/transect/enable', methods=['GET', 'POST'])
def transect_enable():
    """Enable the automatic transect monitor.

    The monitor begins polling the tow vehicle's mission state in the
    background. It will only stand up a real RecordingSession once the
    vehicle is armed, in AUTO, and actually navigating. Mutually
    exclusive with manual MODE_VIDEO and MODE_TIMELAPSE.
    """
    with _mode_lock:
        if mode == MODE_VIDEO:
            return jsonify({"success": False,
                            "message": "Manual recording is active; stop it first"}), 409
        if mode == MODE_TIMELAPSE:
            return jsonify({"success": False,
                            "message": "Timelapse is active; stop it first"}), 409
        if _transect_monitor is not None and _transect_monitor.state != "disabled":
            return jsonify({"success": False, "message": "Already enabled"}), 400
        try:
            _enable_transect_monitor()
            return jsonify({"success": True,
                            "state": _transect_monitor.state,
                            "tow_vehicle_ip": tow_vehicle_ip,
                            "awb_loop_enabled": awb_loop_enabled})
        except Exception as e:
            logger.exception("Error in /transect/enable")
            return jsonify({"success": False, "message": str(e)}), 500


def _enable_transect_monitor():
    """Start the transect monitor and remember that it is armed.

    Caller holds ``_mode_lock`` and has already checked that no manual
    recording is running.
    """
    global _transect_monitor, transect_armed, transect_armed_capture_type
    if _transect_monitor is None:
        _transect_monitor = TransectMonitor()
    _transect_monitor.enable()
    transect_armed = True
    transect_armed_capture_type = transect_capture_type
    _persist_config()
    logger.info("Transect monitor enabled (tow_vehicle=%s, capture=%s)",
                tow_vehicle_ip, transect_capture_type)
    # Kick the AWB loop only if the operator's toggle is on;
    # the timer immediately fires one AWB, then rearms itself
    # every AWB_LOOP_INTERVAL_S until transect is disabled.
    _apply_awb_loop_state_change()


def _restore_transect_after_restart():
    """Boot-time transect setup.

    A fresh start defaults the per-leg capture to timelapse stills; video
    is a deliberate per-survey choice, not something that should linger
    in the config from a previous day. If the monitor was still armed
    when the extension last stopped -- in the field that is almost always
    a Pi brownout, not an operator -- re-arm it with the capture type it
    was running, so the next leg the boat flies is recorded without
    anyone having to notice the reset.
    """
    global transect_capture_type
    if not transect_armed:
        if transect_capture_type != DEFAULT_TRANSECT_CAPTURE_TYPE:
            logger.info("Transect capture reset to %s on boot (was %s)",
                        DEFAULT_TRANSECT_CAPTURE_TYPE, transect_capture_type)
            transect_capture_type = DEFAULT_TRANSECT_CAPTURE_TYPE
            _persist_config()
        return
    transect_capture_type = (transect_armed_capture_type
                             or DEFAULT_TRANSECT_CAPTURE_TYPE)
    with _mode_lock:
        if mode != MODE_IDLE:
            return
        _enable_transect_monitor()
    log_event("transect_resumed",
              f"Transect monitor re-armed after restart ({transect_capture_type})")
    logger.warning("Transect monitor was armed at shutdown; re-armed (%s)",
                   transect_capture_type)

@app.route('/transect/disable', methods=['GET', 'POST'])
def transect_disable():
    """Disable the automatic transect monitor.

    If a session is in flight (mode == MODE_TRANSECT) it is stopped
    cleanly via :func:`_stop_video_session` and the trailing leg's
    manifest row is finalised first.
    """
    global _transect_monitor, transect_armed
    # An operator disable is the only thing that clears the armed flag, so
    # it is cleared even when the monitor had already stopped on its own.
    if transect_armed:
        transect_armed = False
        _persist_config()
    if _transect_monitor is None or _transect_monitor.state == "disabled":
        return jsonify({"success": True, "message": "Not enabled"})
    try:
        _transect_monitor.disable()
        # Always stop the AWB timer when transect is disabled -- the loop
        # is intentionally scoped to survey time.
        _stop_awb_loop()
        snap = _transect_monitor.snapshot()
        logger.info("Transect monitor disabled (legs=%d)", snap.get("leg_count", 0))
        return jsonify({"success": True, **snap})
    except Exception as e:
        logger.exception("Error in /transect/disable")
        return jsonify({"success": False, "message": str(e)}), 500

# ── Survey parameter checker ─────────────────────────────────────────────
# Reads and writes are slow enough (a MAVLink round-trip per parameter,
# retried on loss) that doing them inside a request would leave the page
# hanging for tens of seconds against an unreachable boat. Instead one
# background worker at a time owns the whole batch and the UI polls
# /params for progress.
_param_lock = threading.Lock()
_param_readings = {}
_param_links = {v: {"reachable": None, "checked_at": None}
                for v in PARAM_VEHICLES}
_param_job = {
    "running": False,
    "kind": None,
    "total": 0,
    "done": 0,
    "current": None,
    "started_at": None,
    "finished_at": None,
    "message": None,
    # Populated by an "enforce" pass: which parameters were found off
    # target and rewritten, and whether the pass had to stand down
    # because the fish was armed.
    "corrections": [],
    "deferred": False,
    "failures": 0,
}
_param_thread = None

# Outcome of the most recent enforce pass, kept separate from _param_job
# so a later operator-triggered check doesn't overwrite the record of
# what boot-time enforcement actually found.
_param_enforce_last = {
    "state": "pending",
    "checked": 0,
    "corrections": [],
    "failures": 0,
    "message": None,
    "finished_at": None,
}


def _param_enforce_snapshot():
    with _param_lock:
        return copy.deepcopy(_param_enforce_last)


def _param_client(vehicle):
    """Build a ParamClient aimed at one of the two vehicles.

    The boat's URL is rebuilt per call because the operator can change
    ``tow_vehicle_ip`` from this very page between batches.
    """
    if vehicle == "boat":
        sysid, comp = _boat_vehicle_ids()
        return ParamClient(
            f'http://{tow_vehicle_ip}/mavlink2rest',
            target_system=sysid,
            target_component=comp,
        )
    return ParamClient(LOCAL_MAVLINK2REST_URL)


def _param_matches(spec, current, target):
    """Is the vehicle's value close enough to the target to call it set?

    Parameters cross the wire as float32 and ArduPilot rounds integer
    parameters, so an exact compare would flag correctly-set values as
    mismatched. The tolerance is relative for large values and absolute
    for ones near zero.
    """
    if current is None or target is None:
        return None
    if spec.get("bits_set"):
        bits = int(round(float(target)))
        have = int(round(float(current)))
        return have < 0 or (have & bits) == bits
    return abs(float(current) - float(target)) <= max(1e-4,
                                                      abs(float(target)) * 1e-3)


def _param_write_value(spec, current, target):
    """The value to write for ``target``: a bits_set parameter keeps the
    vehicle's other bits and adds the required ones."""
    if spec.get("bits_set"):
        base = int(round(float(current))) if current is not None else 0
        if base < 0:
            # -1 skips every check already; nothing to add.
            return float(base)
        value = base | int(round(float(target)))
        if value > 1 << 24:
            # PARAM_SET carries REAL32: above 2^24 the low bits would be
            # lost, silently re-enabling or skipping other checks.
            raise ValueError(f"{spec['name']} {base} is too large to update "
                             "bit-wise over MAVLink; set it by hand")
        return float(value)
    return target


def _param_snapshot():
    """Assemble the /params payload under the lock."""
    with _param_lock:
        readings = dict(_param_readings)
        job = dict(_param_job)
        links = {k: dict(v) for k, v in _param_links.items()}
    targets = dict(param_targets)

    params = []
    for spec in PARAM_SPECS:
        name = spec["name"]
        reading = readings.get(name, {})
        current = reading.get("value")
        target = targets.get(name)
        params.append({
            **{k: spec[k] for k in ("name", "vehicle", "unit", "decimals",
                                    "min", "max", "desc")},
            "presets": spec.get("presets"),
            "default": spec["default"],
            # What this parameter was actually set to at the end of
            # mission 241, when we know. Equal to the target for the two
            # values the survey itself arrived at and we are preserving.
            "as_flown": spec.get("as_flown"),
            # Whether startup enforcement re-asserts this one.
            "enforce": bool(spec.get("enforce")),
            # True when the saved target is not the shipped recommendation.
            # Legitimate after a deliberate edit, but it is also what a
            # stale config looks like, so the console says so out loud
            # rather than quietly applying something we did not ship.
            "overridden": (target is not None
                           and _param_matches(spec, target,
                                              spec["default"]) is False),
            "target": target,
            "current": current,
            "matches": _param_matches(spec, current, target),
            "read_at": reading.get("read_at"),
            "error": reading.get("error"),
        })
    with _boat_ids_lock:
        boat_sys = _boat_ids["sys"] if _boat_ids["discovered"] else None
        boat_comp = _boat_ids["comp"] if _boat_ids["discovered"] else None
    return {
        "params": params,
        "job": job,
        "links": links,
        # Saved values the last config load dropped in favour of a newer
        # shipped recommendation, so a deliberate setting that was lost
        # on upgrade is recoverable rather than merely gone.
        "superseded": list(_param_supersessions),
        "boat_url": f'http://{tow_vehicle_ip}/mavlink2rest',
        "boat_system_id": boat_sys,
        "boat_component_id": boat_comp,
        "towfish_url": LOCAL_MAVLINK2REST_URL,
        "roll_p_warning": roll_p_warning_snapshot(),
    }


def _param_record(name, value=None, error=None, param_type=None):
    with _param_lock:
        _param_readings[name] = {
            "value": value,
            "error": error,
            "type": param_type,
            "read_at": datetime.now().isoformat(timespec="seconds"),
        }


def _param_job_update(**fields):
    with _param_lock:
        _param_job.update(fields)


def _param_worker(kind, names):
    """Run one check or apply batch across both vehicles.

    Vehicles are grouped so each ParamClient is built once and its
    reachability probed once; an unreachable vehicle short-circuits its
    whole group instead of burning a multi-second timeout per parameter.
    """
    try:
        by_vehicle = {}
        for name in names:
            spec = PARAM_SPECS_BY_NAME[name]
            by_vehicle.setdefault(spec["vehicle"], []).append(name)

        done = 0
        failures = 0
        corrections = []
        deferred = False
        for vehicle, vehicle_names in by_vehicle.items():
            client = _param_client(vehicle)
            reachable = client.is_reachable()
            with _param_lock:
                _param_links[vehicle] = {
                    "reachable": reachable,
                    "checked_at": datetime.now().isoformat(timespec="seconds"),
                }
            if not reachable:
                label = "tow boat" if vehicle == "boat" else "towfish"
                for name in vehicle_names:
                    _param_record(name, error=f"{label} not responding")
                    done += 1
                    failures += 1
                _param_job_update(done=done)
                continue

            # An enforce pass can rewrite mixer-shaping parameters --
            # MOT_PWM_MIN/MAX and MOT_THST_EXPO change what a given
            # thrust demand means at the servo. Doing that under an armed
            # autopilot would move the wings mid-tow, so enforcement
            # waits for the deck and retries.
            if (kind == "enforce" and vehicle == "towfish"
                    and _cached_heartbeat_snapshot().get("armed")):
                for name in vehicle_names:
                    _param_record(name, error="deferred: towfish armed")
                    done += 1
                    failures += 1
                deferred = True
                _param_job_update(done=done)
                continue

            for name in vehicle_names:
                _param_job_update(current=name, done=done)
                try:
                    spec = PARAM_SPECS_BY_NAME[name]
                    if kind == "apply":
                        was = None
                        if spec.get("bits_set") or spec.get("reboot"):
                            was = client.read(name).get("value")
                        result = client.write(
                            name, _param_write_value(spec, was, param_targets[name]))
                        if (spec.get("reboot") and vehicle == "towfish"
                                and _param_matches(spec, was, param_targets[name]) is False):
                            _flag_autopilot_restart(name)
                    elif kind == "enforce":
                        # Read first so an already-correct parameter is
                        # never rewritten: every write costs an EEPROM
                        # cycle and a mailbox round trip.
                        result = client.read(name)
                        target = param_targets[name]
                        was = result.get("value")
                        if _param_matches(spec, was, target) is False:
                            result = client.write(
                                name, _param_write_value(spec, was, target))
                            corrections.append({
                                "name": name,
                                "was": was,
                                "now": result.get("value"),
                            })
                            if spec.get("reboot") and vehicle == "towfish":
                                _flag_autopilot_restart(name)
                    else:
                        result = client.read(name)
                    _param_record(name, value=result.get("value"),
                                  param_type=result.get("type"))
                except ParamReadError as e:
                    _param_record(name, error=str(e))
                    failures += 1
                except Exception as e:
                    logger.warning("Parameter %s on %s failed: %s",
                                   name, vehicle, e)
                    _param_record(name, error=str(e))
                    failures += 1
                done += 1
                _param_job_update(done=done)

        if kind == "enforce":
            if deferred:
                message = "Deferred -- towfish armed"
            elif corrections:
                message = (f"Corrected {len(corrections)}/{done}: "
                           + ", ".join(c["name"] for c in corrections))
            else:
                message = f"All {done} parameters already on target"
            if failures and not deferred:
                message += f" -- {failures} failed"
            _param_job_update(message=message, corrections=corrections,
                              deferred=deferred, failures=failures)
            with _param_lock:
                _param_enforce_last.update({
                    "state": ("deferred" if deferred
                              else "failed" if failures else "ok"),
                    "checked": done,
                    "corrections": list(corrections),
                    "failures": failures,
                    "message": message,
                    "finished_at": datetime.now().isoformat(timespec="seconds"),
                })
            for c in corrections:
                logger.warning(
                    "Parameter drift corrected: %s was %s, now %s",
                    c["name"], c["was"], c["now"],
                )
        else:
            verb = "Applied" if kind == "apply" else "Checked"
            message = f"{verb} {done - failures}/{done} parameters"
            if failures:
                message += f" -- {failures} failed"
            _param_job_update(message=message, failures=failures)
    except Exception as e:
        logger.error("Parameter %s batch crashed: %s", kind, e)
        _param_job_update(message=f"Batch failed: {e}")
    finally:
        _param_job_update(running=False, current=None,
                          finished_at=datetime.now().isoformat(timespec="seconds"))


def _param_start_job(kind, names):
    """Spawn the worker unless one is already running.

    Returns ``(started, message)``.
    """
    global _param_thread
    with _param_lock:
        if _param_job["running"]:
            return False, "A parameter operation is already running"
        _param_job.update({
            "running": True,
            "kind": kind,
            "total": len(names),
            "done": 0,
            "current": None,
            "started_at": datetime.now().isoformat(timespec="seconds"),
            "finished_at": None,
            "message": None,
            "corrections": [],
            "deferred": False,
            "failures": 0,
        })
    _param_thread = threading.Thread(
        target=_param_worker, args=(kind, names),
        name=f"param-{kind}", daemon=True,
    )
    _param_thread.start()
    return True, None


# ── Towfish parameter enforcement ────────────────────────────────────────
# Targets have to be enforced, not merely offered. Mission 241 went to sea
# with all four of the roll-tuning targets this extension already shipped
# sitting at their stock values -- ATC_RAT_RLL_D was 0.0004 against a
# target of 0.0072, an 18x deficit in the one gain that damps the roll
# departures we were chasing. The console has an Apply button; nobody
# pressed it, and a check-only workflow gives an operator no way to
# notice that once the boat has left the dock. Parameters also revert
# behind you: a firmware update or a "reset to defaults" in another GCS
# silently undoes an apply that did happen.
#
# So the extension re-asserts the towfish set every time it starts. Only
# the towfish: the boat's parameters belong to whoever is driving it, and
# the boat may not even be the same hull between missions.
PARAM_ENFORCE_SETTLE_S = 25.0
PARAM_ENFORCE_RETRY_S = 60.0
PARAM_ENFORCE_MAX_ATTEMPTS = 15


def _param_enforce_pending(names):
    """Of ``names``, which are not yet confirmed on target?

    Read back from the recorded readings rather than trusting the job
    counters, so a parameter only leaves the retry list once a vehicle
    has actually told us it holds the target value.
    """
    with _param_lock:
        readings = {n: dict(_param_readings.get(n) or {}) for n in names}
    pending = []
    for name in names:
        reading = readings.get(name) or {}
        if reading.get("error"):
            pending.append(name)
            continue
        if _param_matches(PARAM_SPECS_BY_NAME[name], reading.get("value"),
                          param_targets.get(name)) is not True:
            pending.append(name)
    return pending


def _param_enforce_worker():
    """Re-assert the managed targets once the vehicles are up and safe.

    Retries narrow to the parameters still unconfirmed. That matters
    because the fish is routinely powered before the boat: without it, an
    offline boat would keep the whole batch failing and drag the towfish
    set through a pointless re-read every minute for a quarter of an hour.
    """
    names = [s["name"] for s in PARAM_SPECS if s.get("enforce")]
    if not names:
        return
    time.sleep(PARAM_ENFORCE_SETTLE_S)
    pending = list(names)
    for attempt in range(1, PARAM_ENFORCE_MAX_ATTEMPTS + 1):
        started, why = _param_start_job("enforce", pending)
        if not started:
            # An operator-triggered batch owns the PARAM_VALUE mailbox.
            # Theirs is the more specific intent, so stand down.
            logger.info("Parameter enforcement waiting: %s", why)
            time.sleep(PARAM_ENFORCE_RETRY_S)
            continue
        while True:
            time.sleep(1.0)
            with _param_lock:
                if not _param_job["running"]:
                    job = dict(_param_job)
                    break
        pending = _param_enforce_pending(pending)
        if not pending:
            logger.info("Parameter enforcement: %s", job.get("message"))
            return
        logger.info("Parameter enforcement attempt %d/%d: %s -- still "
                    "pending: %s", attempt, PARAM_ENFORCE_MAX_ATTEMPTS,
                    job.get("message"), ", ".join(pending))
        time.sleep(PARAM_ENFORCE_RETRY_S)
    logger.warning("Parameter enforcement gave up after %d attempts; "
                   "still off target: %s",
                   PARAM_ENFORCE_MAX_ATTEMPTS, ", ".join(pending))


def _start_param_enforcement():
    threading.Thread(target=_param_enforce_worker,
                     name="param-enforce", daemon=True).start()


# --- Roll angle gain watch -------------------------------------------------
# ATC_ANG_RLL_P = 0 leaves nothing pushing the fish back to level; on the
# 4 Nov 2026 tow that let every hairpin turn roll it inverted. The widget
# and the console warn whenever the fish (or the saved target that boot
# enforcement will write) is at 0. The fish value is re-read on its own
# slow cadence, kept apart from _param_readings so it never overwrites a
# card's "deferred: towfish armed" note, so a change made from QGC shows
# up without anyone pressing Check.
ROLL_P_PARAM = "ATC_ANG_RLL_P"
ROLL_P_WATCH_PERIOD_S = 60.0
_roll_p_reading = {"value": None, "read_at": None}
ROLL_P_WARNING_TEXT = (
    "ROLL P = 0: the autopilot will not level the fish. In turns it can "
    "roll past 90°, and ALT_HOLD will then hold it inverted at the "
    "surface. Set ATC_ANG_RLL_P in setup."
)
ROLL_P_TARGET_WARNING_TEXT = (
    "ATC_ANG_RLL_P saved target is 0: boot enforcement will write it to "
    "the fish, leaving nothing to level it in turns. Raise the target in "
    "setup."
)


def roll_p_warning_snapshot() -> dict:
    """Is the fish flying (or about to fly) with no roll angle gain?

    ``level`` is ``"danger"`` when the value on the fish, or failing a
    reading the saved target, is <= 0, and also when the fish is fine but
    the target is 0 (the next boot would write it); ``None`` otherwise.
    """
    with _param_lock:
        watched = dict(_roll_p_reading)
        reading = dict(_param_readings.get(ROLL_P_PARAM) or {})
    target = param_targets.get(ROLL_P_PARAM)
    value, source, read_at = None, None, None
    for candidate in (watched, reading):
        if isinstance(candidate.get("value"), (int, float)):
            value, source = float(candidate["value"]), "vehicle"
            read_at = candidate.get("read_at")
            break
    if value is None and isinstance(target, (int, float)):
        value, source = float(target), "target"
    level, message = None, None
    if value is None:
        level, message = "unknown", "ATC_ANG_RLL_P has not been read yet."
    elif value <= 0:
        level = "danger"
        message = (ROLL_P_WARNING_TEXT if source == "vehicle"
                   else ROLL_P_TARGET_WARNING_TEXT)
    elif isinstance(target, (int, float)) and target <= 0:
        level, message = "danger", ROLL_P_TARGET_WARNING_TEXT
    return {"level": level, "value": value, "source": source,
            "target": target, "read_at": read_at, "message": message}


def _roll_p_watch_worker():
    time.sleep(PARAM_ENFORCE_SETTLE_S)
    while True:
        with _param_lock:
            busy = bool(_param_job.get("running"))
        # A running batch owns the PARAM_VALUE mailbox; skip this round.
        if not busy:
            try:
                client = _param_client("towfish")
                if client.is_reachable():
                    result = client.read(ROLL_P_PARAM)
                    with _param_lock:
                        _roll_p_reading["value"] = result.get("value")
                        _roll_p_reading["read_at"] = (
                            datetime.now().isoformat(timespec="seconds"))
            except ParamReadError as e:
                logger.debug("Roll P watch read failed: %s", e)
            except Exception:
                logger.debug("Roll P watch failed", exc_info=True)
        time.sleep(ROLL_P_WATCH_PERIOD_S)


def _start_roll_p_watch():
    threading.Thread(target=_roll_p_watch_worker,
                     name="roll-p-watch", daemon=True).start()


def _param_names_from_request(data):
    """Resolve a ``names``/``vehicles`` request body to a spec-name list.

    An empty body means "everything", which is what both toolbar buttons
    send.
    """
    names = data.get("names")
    if names:
        unknown = [n for n in names if n not in PARAM_SPECS_BY_NAME]
        if unknown:
            return None, f"Unknown parameter(s): {', '.join(unknown)}"
        return list(names), None

    vehicles = data.get("vehicles")
    if vehicles:
        unknown = [v for v in vehicles if v not in PARAM_VEHICLES]
        if unknown:
            return None, f"Unknown vehicle(s): {', '.join(unknown)}"
        return [s["name"] for s in PARAM_SPECS
                if s["vehicle"] in vehicles], None

    return [s["name"] for s in PARAM_SPECS], None


@app.route('/params', methods=['GET'])
def params_state():
    resp = jsonify(_param_snapshot())
    resp.headers['Cache-Control'] = 'no-store'
    return resp


@app.route('/params/targets', methods=['POST'])
def params_set_targets():
    """Persist operator-edited target values without touching a vehicle."""
    global param_targets
    data = request.get_json(silent=True) or {}
    incoming = data.get("targets")
    if not isinstance(incoming, dict) or not incoming:
        return jsonify({"success": False,
                        "message": "targets object required"}), 400

    unknown = [n for n in incoming if n not in PARAM_SPECS_BY_NAME]
    if unknown:
        return jsonify({"success": False,
                        "message": f"Unknown parameter(s): {', '.join(unknown)}"}), 400

    merged = dict(param_targets)
    merged.update(incoming)
    param_targets = _sanitize_param_targets(merged)
    _persist_config()
    return jsonify({"success": True, "targets": param_targets})


@app.route('/params/check', methods=['POST'])
def params_check():
    data = request.get_json(silent=True) or {}
    names, error = _param_names_from_request(data)
    if error:
        return jsonify({"success": False, "message": error}), 400
    started, message = _param_start_job("check", names)
    if not started:
        return jsonify({"success": False, "message": message}), 409
    return jsonify({"success": True, "queued": len(names)})


@app.route('/params/apply', methods=['POST'])
def params_apply():
    """Write the saved targets for the requested parameters.

    Targets come from the persisted config rather than the request body,
    so the UI has to save an edit before it can push it -- that keeps
    what the operator sees on screen and what lands on the autopilot from
    drifting apart.
    """
    data = request.get_json(silent=True) or {}
    names, error = _param_names_from_request(data)
    if error:
        return jsonify({"success": False, "message": error}), 400
    started, message = _param_start_job("apply", names)
    if not started:
        return jsonify({"success": False, "message": message}), 409
    return jsonify({"success": True, "queued": len(names)})


@app.route('/widget')
def widget():
    return app.send_static_file('widget.html')

@app.route('/telemetry', methods=['GET'])
def get_telemetry():
    try:
        depth = get_depth_data()
        vfr_data = get_vfr_hud_data()
        baro_data = get_baro_data()
        light_percentage = get_light_output()
        
        # Get BlueBoat position and altitude
        bb_lat, bb_lon, bb_alt = get_blueboat_gps_position()
        
        # Get towfish heading for offset calculation
        towfish_heading = get_towfish_heading()
        
        # Estimated towfish position: boat fix laid back per config
        gps_lat, gps_lon = offset_towed_position(bb_lat, bb_lon, towfish_heading)
        
        logger.info(f"Sending telemetry: depth={depth}, climb={vfr_data}, temp={baro_data}, lights={light_percentage}%, GPS=({gps_lat}, {gps_lon}), heading={towfish_heading}")
        
        response_data = {
            "success": True,
            "depth": round(depth, 1),
            "climb": round(vfr_data, 2),
            "temperature": round(baro_data, 1),
            "lights": light_percentage,
            "timestamp": datetime.now().strftime('%H:%M:%S')
        }
        
        # Add GPS data if available (offset position)
        if gps_lat is not None and gps_lon is not None:
            response_data["gps_lat"] = round(gps_lat, 6)
            response_data["gps_lon"] = round(gps_lon, 6)
        else:
            response_data["gps_lat"] = None
            response_data["gps_lon"] = None
        
        # Add altitude from BlueBoat
        response_data["altitude"] = round(bb_alt, 1) if bb_alt is not None else None
        
        # Add towfish heading
        response_data["towfish_heading"] = round(towfish_heading, 1) if towfish_heading is not None else None
        
        return jsonify(response_data)
    except Exception as e:
        logger.error(f"Error in telemetry endpoint: {str(e)}")
        return jsonify({"success": False, "message": str(e)}), 500

if __name__ == '__main__':
    # Kick off the USB probe before the Flask app starts so the first
    # /status / /config request after boot already has accurate mount
    # state.  The probe also handles drives that get hot-plugged after
    # the container is running.
    try:
        os.makedirs(LOCAL_RECORDING_DIR, exist_ok=True)
    except Exception as e:
        logger.warning(f"Could not create local recording dir: {e}")
    try:
        usb_storage.start_probe()
    except Exception as e:
        logger.warning(f"USB probe failed to start: {e}")
    try:
        _start_usb_health_watcher()
    except Exception as e:
        logger.warning(f"USB health watcher failed to start: {e}")

    # Reseat the held tilt + zoom-Out once as soon as the extension is up so
    # the operator doesn't have to touch the widget just to prep the
    # camera. Runs in a background thread with bounded retries in case
    # mavlink2rest is still coming up.
    try:
        _kick_off_startup_optics()
    except Exception as e:
        logger.warning(f"Startup optics init failed to start: {e}")

    # Bridge the boat's GPS-derived UTC to the fish's autopilot so
    # dataflash logs open with a real RTC epoch instead of 0. Falls
    # back to the Pi's own clock when the boat is offline, so the
    # extension's own sidecars stay UTC-aligned regardless.
    try:
        _time_sync.start()
    except Exception as e:
        logger.warning(f"Time-sync monitor failed to start: {e}")

    # Soundings have to be buffered continuously, not just while
    # recording: the altitude for the very first frame of a leg needs a
    # sounding taken one tow-delay before that frame existed.
    try:
        _sonar_history.start()
    except Exception as e:
        logger.warning(f"Sonar history sampler failed to start: {e}")

    # Towfish position model: always running, so the first geotag of a
    # leg already has the chain settled behind the boat.
    try:
        _towfish_position.start()
    except Exception as e:
        logger.warning(f"Towfish position tracker failed to start: {e}")

    # Stream that estimate to the fish's autopilot so its own log carries
    # a position (GPS_INPUT, log only).
    try:
        _autopilot_position.start()
    except Exception as e:
        logger.warning(f"Autopilot position feed failed to start: {e}")

    # Acoustic range to the boat, when a Delphis modem port is configured.
    try:
        _acoustic_ranger.start()
    except Exception as e:
        logger.warning(f"Acoustic ranger failed to start: {e}")

    # Re-assert the towfish parameter targets. ArduSub's stock values
    # describe a thruster ROV, and mission 241 proved that leaving the
    # correction to an operator button means it silently does not happen.
    try:
        _start_param_enforcement()
    except Exception as e:
        logger.warning(f"Parameter enforcement failed to start: {e}")

    # Hold both control surfaces fully up whenever the fish is armed in
    # MANUAL. This is the shore-launch safety posture: the fish can be
    # driven away from land without its passive dive tendency carrying it
    # into the bottom.
    try:
        _launch_lift_guard.start()
    except Exception as e:
        logger.warning(f"Launch lift guard failed to start: {e}")

    # Default per-leg capture to timelapse, or re-arm a transect that a
    # brownout interrupted. After the samplers above so the monitor's first
    # tick already has boat telemetry to look at.
    try:
        _restore_transect_after_restart()
    except Exception as e:
        logger.warning(f"Transect restore after restart failed: {e}")

    # Keep the no-roll-P warning honest against edits made outside this
    # extension (QGC, a reflash).
    try:
        _start_roll_p_watch()
    except Exception as e:
        logger.warning(f"Roll P watch failed to start: {e}")

    # Auto-righting watches whenever it is enabled, SURF TRACK or not.
    if autoright_enabled:
        try:
            _autoright.enable()
        except Exception as e:
            logger.warning(f"Auto-righting failed to start: {e}")

    start_data_lake_server()
    app.run(host='0.0.0.0', port=5423)
