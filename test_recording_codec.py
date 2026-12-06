#!/usr/bin/env python3
"""The recorder takes H.264 or H.265, whichever the camera serves: it asks the
stream with ffprobe at the start of a session and after a failed pipeline
(never on a planned split), and takes only the video stream so an audio
track can't stop the pipeline. Runs without GStreamer: Gst is a stub."""
from __future__ import annotations

import subprocess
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

URL = "rtsp://cam/stream_0"
main._element_prop_cache.update({("rtph264depay", "wait-for-keyframe"): False,
                                 ("rtph265depay", "wait-for-keyframe"): False})

print("pipeline descriptions")
for frag in (True, False):
    d265 = main._build_pipeline_description(URL, "mp4", "udp", fragmented_mp4=frag, codec="h265")
    d264 = main._build_pipeline_description(URL, "mp4", "udp", fragmented_mp4=frag, codec="h264")
    tag = "fragmented" if frag else "splitmux"
    check(f"{tag}: H.265 uses rtph265depay ! h265parse",
          "! rtph265depay ! h265parse config-interval=-1" in d265 and "264" not in d265, d265)
    check(f"{tag}: H.264 uses rtph264depay ! h264parse",
          "! rtph264depay ! h264parse config-interval=-1" in d264 and "265" not in d264, d264)
    check(f"{tag}: rtspsrc is named for stream selection", d265.startswith("rtspsrc name=src "))
ts = main._build_pipeline_description(URL, "mpegts", "udp", codec="h265")
check("MPEG-TS with H.265", "rtph265depay" in ts and "muxer-factory=mpegtsmux" in ts, ts)
check("unknown codec falls back to H.264",
      "rtph264depay" in main._build_pipeline_description(URL, "mp4", "udp", codec="vp9"))

print("\nffprobe answer")


def answer(stdout="", rc=0, exc=None):
    def run(*a, **k):
        if exc:
            raise exc
        return subprocess.CompletedProcess(a[0], rc, stdout=stdout, stderr="")
    return run


cases = [("hevc\n", "h265"), ("h264\n", "h264"), ("H264\n", "h264"), ("", None), ("mjpeg\n", None)]
for out, want in cases:
    with mock.patch.object(main.subprocess, "run", side_effect=answer(out)):
        check(f"ffprobe {out.strip()!r} -> {want}", main._probe_rtsp_codec(URL) == want)
with mock.patch.object(main.subprocess, "run", side_effect=answer(exc=subprocess.TimeoutExpired("ffprobe", 10))):
    check("timeout -> None", main._probe_rtsp_codec(URL) is None)
with mock.patch.object(main.subprocess, "run", side_effect=answer(exc=FileNotFoundError("ffprobe"))):
    check("no ffprobe -> None", main._probe_rtsp_codec(URL) is None)
with mock.patch.object(main.subprocess, "run", side_effect=answer("hevc\n")) as run:
    main._probe_rtsp_codec(URL)
    argv = run.call_args[0][0]
    check("asks over TCP for the first video stream",
          argv[:1] == ["ffprobe"] and "tcp" in argv and "v:0" in argv and argv[-1] == URL, str(argv))

print("\nstream selection")


class Caps:
    def __init__(self, media):
        self.media = media

    def get_structure(self, _i):
        return types.SimpleNamespace(get_string=lambda k: self.media if k == "media" else None)


check("video stream taken", main._rtsp_select_video(None, 0, Caps("video")) is True)
check("audio stream refused", main._rtsp_select_video(None, 1, Caps("audio")) is False)
check("caps without media taken", main._rtsp_select_video(None, 0, Caps(None)) is True)


class FakeElement:
    def __init__(self):
        self.props, self.connected = {}, []

    def set_property(self, k, v):
        self.props[k] = v

    def connect(self, sig, cb):
        self.connected.append((sig, cb))


class FakePipeline:
    def __init__(self, desc=""):
        self.desc = desc
        self.els = {"muxsink": FakeElement(), "fsink": FakeElement(), "src": FakeElement()}

    def get_by_name(self, n):
        return self.els.get(n)


print("\nsession: when the stream is asked")
out_dir = tempfile.mkdtemp()
probes = []


def fake_probe(url, *a, **k):
    probes.append(url)
    return answers.pop(0)


answers = ["h265", "h264", None]
with mock.patch.object(main, "_mp4mux_can_fragment", return_value=True), \
        mock.patch.object(main, "_probe_rtsp_codec", side_effect=fake_probe), \
        mock.patch.object(main.Gst, "parse_launch", side_effect=lambda d: FakePipeline(d)), \
        mock.patch.object(main.Gst, "Pipeline", FakePipeline):
    s = main.RecordingSession(URL, out_dir, "video_rtsp_C", ".mp4", "mp4", "udp")
    pl = s._build_pipeline()
    check("first part asks the stream and records H.265", len(probes) == 1 and "rtph265depay" in pl.desc and s.codec == "h265")
    check("only the video stream is selected",
          [c for c in pl.els["src"].connected] == [("select-stream", main._rtsp_select_video)])
    s._current_part = 1
    pl = s._build_pipeline()                          # a planned split: no new question
    check("a split does not ask again", len(probes) == 1 and "rtph265depay" in pl.desc)

    results = iter([("error:rtsp", 30.0)])

    def run_one():
        try:
            r = next(results)
        except StopIteration:
            s._stop_event.set()
            return ("unknown", 1.0)
        return r

    s._run_one = run_one
    s._stop_event.wait = lambda timeout=None: False
    s._watchdog()
    check("a failed pipeline marks the stream to be asked again", s._probe_codec is True)
    pl = s._build_pipeline()
    check("after the failure the camera's new codec is used", len(probes) == 2 and "rtph264depay" in pl.desc and s.codec == "h264")
    s._probe_codec = True
    pl = s._build_pipeline()
    check("a failed question keeps the last known codec", len(probes) == 3 and s.codec == "h264" and "rtph264depay" in pl.desc)

answers = [None]
with mock.patch.object(main, "_mp4mux_can_fragment", return_value=True), \
        mock.patch.object(main, "_probe_rtsp_codec", side_effect=fake_probe), \
        mock.patch.object(main.Gst, "parse_launch", side_effect=lambda d: FakePipeline(d)), \
        mock.patch.object(main.Gst, "Pipeline", FakePipeline):
    s2 = main.RecordingSession(URL, out_dir, "video_rtsp_D", ".mp4", "mp4", "udp")
    pl = s2._build_pipeline()
check("no answer at all: the default codec", s2.codec == main.DEFAULT_VIDEO_CODEC and
      main.VIDEO_CODECS[main.DEFAULT_VIDEO_CODEC][0] in pl.desc)

print()
if FAILURES:
    print(f"{len(FAILURES)} FAILED: {', '.join(FAILURES)}")
    sys.exit(1)
print("all codec checks passed")
