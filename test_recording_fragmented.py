#!/usr/bin/env python3
"""MP4 recordings are fragmented MP4, one pipeline per part, so a part cut
short (watchdog restart, Pi freeze, power cut) still plays; MPEG-TS keeps
splitmuxsink. Runs without GStreamer: Gst is a stub."""
from __future__ import annotations

import sys
import tempfile
import types
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "app"))

FAILURES: list[str] = []


def check(label, condition, detail=""):
    print(f"  {'ok  ' if condition else 'FAIL'} {label}" + (f" {detail}" if detail and not condition else ""))
    if not condition:
        FAILURES.append(label)


def stub(name, **attrs):
    mod = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(mod, key, value)
    sys.modules[name] = mod
    return mod


stub("flask", Flask=mock.MagicMock(), jsonify=mock.MagicMock(),
     request=mock.MagicMock(), send_file=mock.MagicMock())
stub("requests", get=mock.MagicMock(), post=mock.MagicMock(),
     exceptions=mock.MagicMock(), Session=mock.MagicMock(), adapters=mock.MagicMock())
gi = stub("gi", require_version=lambda *a, **k: None)
stub("gi.repository", Gst=mock.MagicMock())
gi.repository = sys.modules["gi.repository"]
stub("websockets", serve=mock.MagicMock())
stub("websockets.exceptions", ConnectionClosed=Exception)
sys.modules["websockets"].exceptions = sys.modules["websockets.exceptions"]
stub("usb_storage", get_base_dir=lambda: None, start_probe=lambda: None)
stub("photogrammetry_meta")

import main  # noqa: E402

# No camera here: every session's codec probe answers H.264.
main._probe_rtsp_codec = lambda *a, **k: "h264"

URL = "rtsp://cam/stream_0"

print("pipeline descriptions")
frag = main._build_pipeline_description(URL, "mp4", "udp", fragmented_mp4=True)
check("MP4: fragmenting mp4mux into a filesink",
      f"mp4mux name=muxsink fragment-duration={main.MP4_FRAGMENT_MS} ! filesink name=fsink" in frag, frag)
check("MP4: no splitmuxsink", "splitmuxsink" not in frag)
ts = main._build_pipeline_description(URL, "mpegts", "udp", fragmented_mp4=True)
check("MPEG-TS keeps splitmuxsink with mpegtsmux", "splitmuxsink" in ts and "muxer-factory=mpegtsmux" in ts, ts)
plain = main._build_pipeline_description(URL, "mp4", "udp")
check("without the flag, the old splitmuxsink path is unchanged", "splitmuxsink" in plain and "muxer-factory=mp4mux" in plain)

print("\nsession mode")
out = tempfile.mkdtemp()
with mock.patch.object(main, "_mp4mux_can_fragment", return_value=True):
    s_mp4 = main.RecordingSession(URL, out, "video_rtsp_X", ".mp4", "mp4", "udp")
    s_ts = main.RecordingSession(URL, out, "video_rtsp_Y", ".ts", "mpegts", "udp")
with mock.patch.object(main, "_mp4mux_can_fragment", return_value=False):
    s_old = main.RecordingSession(URL, out, "video_rtsp_Z", ".mp4", "mp4", "udp")
check("MP4 sessions are fragmented", s_mp4._fragmented is True)
check("MPEG-TS sessions are not", s_ts._fragmented is False)
check("a GStreamer whose mp4mux can't fragment keeps the old path", s_old._fragmented is False)

print("\nbuilding a fragmented pipeline")


class FakeElement:
    def __init__(self):
        self.props, self.connected = {}, []

    def set_property(self, k, v):
        self.props[k] = v

    def connect(self, sig, cb):
        self.connected.append(sig)


class FakePipeline:
    def __init__(self):
        self.els = {"muxsink": FakeElement(), "fsink": FakeElement()}

    def get_by_name(self, n):
        return self.els.get(n)


with mock.patch.object(main.Gst, "parse_launch", side_effect=lambda d: FakePipeline()), \
        mock.patch.object(main.Gst, "Pipeline", FakePipeline):
    pl = s_mp4._build_pipeline()
loc = pl.els["fsink"].props.get("location", "")
check("the filesink writes this part's file", loc.endswith("video_rtsp_X_part00_00000.mp4"), loc)
check("no format-location callback in fragmented mode", pl.els["muxsink"].connected == [])
check("the first part is remembered", s_mp4.first_part_path == loc)

print("\nsplits")
check("split_now with no pipeline does nothing", s_ts.split_now("wp02") is False)
ok = s_mp4.split_now("wp03")
check("split_now asks the watchdog for a new part", ok and s_mp4._split_requested and s_mp4.split_count == 1)
s_mp4._split_requested = False
with mock.patch.object(main.Gst, "parse_launch", side_effect=lambda d: FakePipeline()), \
        mock.patch.object(main.Gst, "Pipeline", FakePipeline):
    s_mp4._current_part = 1
    pl2 = s_mp4._build_pipeline()
check("the next part carries the waypoint label", pl2.els["fsink"].props["location"].endswith("_part01_00000_wp03.mp4"),
      pl2.els["fsink"].props["location"])

print("\nwatchdog")
s = None
with mock.patch.object(main, "_mp4mux_can_fragment", return_value=True):
    s = main.RecordingSession(URL, out, "video_rtsp_W", ".mp4", "mp4", "udp")
results = iter([("split", 30.0), ("split", 30.0), ("error:rtsp", 30.0)])
waits = []


def fake_run_one():
    try:
        return next(results)
    except StopIteration:
        s._stop_event.set()
        return ("unknown", 1.0)


orig_wait = s._stop_event.wait
s._stop_event.wait = lambda timeout=None: (waits.append(timeout), False)[1]
s._run_one = fake_run_one
s._watchdog()
check("two splits and one failure: three new parts", s._current_part == 3, str(s._current_part))
check("only the failure counts as a restart", s.restart_count == 1, str(s.restart_count))
check("only the failure waits out a backoff", len(waits) == 1, str(waits))

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all fragmented recording checks passed")
