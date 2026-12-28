"""Shared paths and loaders for the real-flight-session tools (see docs/SESSIONS.md)."""
import os, re, glob, json, subprocess, shutil

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
# Work folder: decoder build, venv, caches. Override with LIBFPV_SESSIONS_WORK.
WORK = os.environ.get('LIBFPV_SESSIONS_WORK', os.path.join(ROOT, 'data', 'sessions', '_work'))

BBL_EXT = ('.bbl', '.bfl', '.BBL', '.BFL')
VIDEO_EXT = ('.mov', '.mp4', '.avi', '.mkv', '.MOV', '.MP4', '.AVI', '.MKV')
AUDIO_EXT = ('.m4a', '.wav', '.mp3', '.aac', '.ogg', '.flac', '.opus', '.M4A', '.WAV', '.MP3')


def decoder():
    """blackbox_decode: $BLACKBOX_DECODE, the work folder's build, or PATH."""
    for p in (os.environ.get('BLACKBOX_DECODE'), os.path.join(WORK, 'blackbox-tools', 'obj', 'blackbox_decode'),
              shutil.which('blackbox_decode')):
        if p and os.path.exists(p):
            return p
    raise SystemExit('blackbox_decode not found: run tools/sessions/setup.sh (or set BLACKBOX_DECODE)')


def files(sess, ext):
    return sorted(f for f in glob.glob(os.path.join(sess, '*')) if f.endswith(ext) and os.path.isfile(f))


def session_work(sess):
    d = os.path.join(WORK, os.path.basename(os.path.abspath(sess)))
    os.makedirs(d, exist_ok=True)
    return d


def safe(name):
    return re.sub(r'[^A-Za-z0-9._-]+', '_', name)


def bbl_headers(path):
    """Header key/values of every log in a dump, in order (log 1 first)."""
    data = open(path, 'rb').read()
    starts = [m.start() for m in re.finditer(rb'H Product:Blackbox flight data recorder', data)]
    out = []
    for i, s in enumerate(starts):
        block = data[s:starts[i + 1] if i + 1 < len(starts) else len(data)]
        h = {}
        for line in re.findall(rb'H ([^:\n]+):([^\n]*)\n', block[:200000]):
            k, v = line[0].decode('latin-1').strip(), line[1].decode('latin-1').strip()
            h.setdefault(k, v)
        out.append(h)
    return out


def flash_used(path):
    data = open(path, 'rb').read()
    return len(data.rstrip(b'\xff')) / max(1, len(data))


def media_fps(path):
    r = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=r_frame_rate',
                        '-of', 'csv=p=0', path], capture_output=True, text=True).stdout.strip()
    a, _, b = r.partition('/')
    return float(a) / float(b or 1) if a else 60.0


def media_duration(path):
    r = subprocess.run(['ffprobe', '-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', path],
                       capture_output=True, text=True).stdout.strip()
    return float(r or 0)


def to_seconds(x):
    """12.5, '12.5', '1:23.4' or '1:02:03' -> seconds."""
    if isinstance(x, (int, float)):
        return float(x)
    s = 0.0
    for part in str(x).split(':'):
        s = s * 60 + float(part)
    return s


def load_notes(sess):
    """<session>/notes.json: what the pilot or a DVR watch adds by hand (see docs/SESSIONS.md)."""
    p = os.path.join(sess, 'notes.json')
    return json.load(open(p)) if os.path.exists(p) else {}


def load_flight(path):
    return np.load(path)
