#!/usr/bin/env python3
"""Local web recording control. Run with the stm32 Python environment."""
import argparse
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from math import isfinite
from pathlib import Path
import secrets
import subprocess
import sys
import threading
import time
import webbrowser
from serial.tools import list_ports
from orientation import BowOrientation
from read import main as record
from serial_transport import TRANSPORTS

ROOT = Path(__file__).resolve().parents[1]
SUPPORTED_BAUD_RATES = (115_200, 1_500_000, 3_000_000)
EVENT_PREFIXES = {
    'gap': ('# GAP ',),
    'stream': ('# STREAM ',),
    'boot': ('# Bow hardware ',),
    'boot_reset': ('# V3_DEBUG ',),
    'mcu_debug': ('# MCU DEBUG ',),
    'raw_capture': ('# RAW ',),
    'serial_error': ('Error:', 'Recorder failed:'),
}


class Recorder:
    def __init__(self, raw_capture=False, transport='auto'):
        self.lock = threading.RLock()
        self.state = 'idle'
        self.logs = deque(maxlen=120)
        self.events = {}
        self.thread = None
        self.output = ''
        self.started = None
        self.connection = None
        self.shutting_down = False
        self.last_output = ''
        self.raw_capture = raw_capture
        self.transport = transport
        self.recorded = deque(maxlen=500)
        self.was_recording = False
        self.preview_epoch = None
        self.preview_origin = None
        self.preview = {k: deque(maxlen=500) for k in ('ACC', 'GYRO', 'H', 'F')}
        self.preview_arrival = {}
        self.orientation = BowOrientation()
        self.orientation_generation = 0

    def report(self, *args, **kwargs):
        line = ' '.join(map(str, args))
        with self.lock:
            self.logs.append(line)
            for event, prefixes in EVENT_PREFIXES.items():
                if line.startswith(prefixes):
                    self.events[event] = line
                    break

    def control(self):
        with self.lock:
            return self.state

    def sample(self, row):
        """20ms min/max buckets for display only; CSV samples remain untouched."""
        epoch = row['epoch']
        stamp = row.get('sample_mcu_us', row['mcu_read_us_unwrapped'])
        if row['record_type'] == 'IMU':
            groups = {'ACC': [row[k] for k in ('ax_g', 'ay_g', 'az_g')],
                      'GYRO': [row[k] for k in ('gx_dps', 'gy_dps', 'gz_dps')]}
        else:
            groups = {row['channel']: [row['diff_mV']]}
        with self.lock:
            if epoch != self.preview_epoch:
                for points in self.preview.values(): points.clear()
                self.preview_arrival.clear()
                self.reset_orientation()
                self.recorded.clear()
                self.was_recording = False
                self.preview_epoch, self.preview_origin = epoch, stamp
            t = (stamp-self.preview_origin)/1000000
            recording = row.get('recording', False)
            if recording:
                if self.was_recording and self.recorded:
                    self.recorded[-1][1] = max(self.recorded[-1][1], t)
                else:
                    self.recorded.append([t, t])
            self.was_recording = recording
            bucket = int(t*50)
            if row['record_type'] == 'IMU':
                self.orientation.update(row.get('sensor_us_unwrapped', stamp),
                                        groups['ACC'], groups['GYRO'],
                                        segment=row.get('imu_time_segment'))
            arrival = time.monotonic()
            for name, values in groups.items():
                points = self.preview[name]
                self.preview_arrival[name] = arrival
                if points and points[-1][0] == bucket:
                    p = points[-1]
                    p[2] = [min(a,b) for a,b in zip(p[2], values)]
                    p[3] = [max(a,b) for a,b in zip(p[3], values)]
                    p[4] = values
                else:
                    points.append([bucket, t, list(values), list(values), values])

    def chart(self):
        with self.lock:
            now = time.monotonic()
            return dict(epoch=self.preview_epoch, recorded=[p[:] for p in self.recorded],
                        series={k: [[p[1], p[2][:], p[3][:], p[4][:]] for p in v] for k,v in self.preview.items()},
                        stale={k: now-self.preview_arrival.get(k, now-10)>1 for k in self.preview})

    def orientation_state(self):
        with self.lock:
            arrival = self.preview_arrival.get('ACC')
            return dict(quaternion=self.orientation.viewer_quaternion,
                        generation=self.orientation_generation,
                        stale=arrival is None or time.monotonic() - arrival > 1)

    def reset_orientation(self):
        with self.lock:
            self.orientation.reset()
            self.orientation_generation += 1

    def start(self, port, directory, name, baud, preview_only=False, preserve=False):
        with self.lock:
            promoting = self.state == 'previewing' and not preview_only
            if self.thread and self.thread.is_alive() and not promoting:
                raise ValueError('A recording is active or merged.csv is being generated.')
            if port not in {p.device for p in list_ports.comports()}:
                raise ValueError('Serial port unavailable. Refresh the device list.')
            output = None
            if not preview_only:
                if not name or name in ('.', '..') or '/' in name or '\\' in name:
                    raise ValueError('Enter a single folder name for the recording.')
                parent = Path(directory).expanduser().resolve()
                if not parent.is_dir():
                    raise ValueError('Select an existing output folder.')
                output = parent/name
                if output.exists():
                    raise ValueError('That recording folder already exists. Enter a new name.')
            baud = int(baud)
            if baud not in SUPPORTED_BAUD_RATES:
                raise ValueError('Select a supported baud rate.')
            if promoting:
                if self.connection != (port, baud):
                    raise ValueError('Close the preview before changing the port or baud rate.')
                self.output = str(output)
                self.state = 'recording'
                self.report('Recording started on the current serial connection. Only new samples are saved.')
                return
            self.connection = (port, baud)
            self.reset_orientation()
            if not preserve:
                self.logs.clear()
                self.events.clear()
                self.preview_epoch = None
                for points in self.preview.values(): points.clear()
                self.preview_arrival.clear()
            self.output, self.state, self.started = (str(output) if output else ''), ('previewing' if preview_only else 'recording'), time.time()
            args = ['--port', port, '--baud', str(baud), '--diagnostics',
                    '--transport', self.transport]
            if output: args += ['--output', str(output)]
            if self.raw_capture: args += ['--raw-capture']
            self.thread = threading.Thread(target=self._run, args=(args,), daemon=False)
            self.thread.start()

    def _run(self, args):
        code = 1
        try:
            code = record(args, control=self.control, report=self.report, on_sample=self.sample, output_provider=lambda: self.output)
        except BaseException as exc:
            self.report(f'Recorder failed: {exc}')
        finally:
            with self.lock:
                was_capture = bool(self.output)
                if was_capture: self.last_output = self.output
                self.state = ('finished' if was_capture else 'idle') if code == 0 else 'error'
                if code == 0:
                    self.report('Recording saved. merged.csv is ready.' if was_capture else 'Preview closed.')
                else:
                    self.report('Check the log. Saved CSV files can be used to regenerate merged.csv.')
                self.was_recording = False
                if code == 0 and was_capture and not self.shutting_down:
                    port, baud = self.connection
                    self.thread = None
                    self.start(port, '', '', baud, preview_only=True, preserve=True)

    def switch_preview(self, port, baud):
        baud = int(baud)
        with self.lock:
            if self.state in ('recording', 'paused', 'stopping'):
                raise ValueError('Serial settings are locked while recording or saving.')
            if port not in {p.device for p in list_ports.comports()}:
                raise ValueError('Serial port unavailable. Refresh the device list.')
            if baud not in SUPPORTED_BAUD_RATES:
                raise ValueError('Select a supported baud rate.')
            if self.state == 'previewing' and self.connection == (port, baud):
                return
            worker = self.thread
            if worker and worker.is_alive():
                self.state = 'stopping'
        # Reader needs the lock to close; never join it while holding that lock.
        if worker and worker.is_alive():
            worker.join(timeout=5)
            if worker.is_alive():
                raise ValueError('The previous serial connection is still closing. Try again shortly.')
        self.start(port, '', '', baud, preview_only=True)

    def transition(self, action):
        with self.lock:
            allowed = {'pause': ('recording', 'paused'), 'resume': ('paused', 'recording')}
            if action == 'stop':
                if self.state not in ('recording', 'paused', 'previewing'):
                    raise ValueError('There is no active recording or preview to stop.')
                self.state = 'stopping'
                self.report('Saving the recording and generating merged.csv…' if self.output else 'Closing preview…')
            elif action in allowed:
                old, new = allowed[action]
                if self.state != old:
                    raise ValueError('This action is unavailable in the current recorder state.')
                self.state = new
                self.report('Saving paused. Serial preview continues.' if action == 'pause' else 'Recording resumed.')
            else:
                raise ValueError('Unknown recorder action.')

    def snapshot(self):
        with self.lock:
            return dict(state=self.state, connection=self.connection,
                        output=self.output or self.last_output, logs=list(self.logs),
                        events=dict(self.events), started=self.started)


def choose_directory():
    if sys.platform != 'darwin':
        raise ValueError('Enter the absolute path of the output folder in the browser.')
    # No user-provided text is interpolated into AppleScript.
    result = subprocess.run(['osascript', '-e',
        'POSIX path of (choose folder with prompt "Choose a folder for recordings")'],
        capture_output=True, text=True, timeout=120)
    if result.returncode:
        raise ValueError('Folder picker canceled or unavailable. You can enter the path manually.')
    return result.stdout.strip()


def make_handler(recorder, token, bow_length_m=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args): pass

        def respond(self, data, status=200):
            body = json.dumps(data, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            # Prevent unrelated websites from operating the local recorder.
            return secrets.compare_digest(self.headers.get('X-Recorder-Token', ''), token)

        def valid_host(self):
            return self.headers.get('Host') in (f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}')

        def do_GET(self):
            if not self.valid_host():
                self.respond({'error': 'Invalid host'}, 403); return
            if self.path in ('/', '/bow_view.js'):
                page = self.path == '/'
                asset = Path(__file__).with_name('recorder.html' if page else 'bow_view.js')
                body = asset.read_text(encoding='utf-8')
                if page:
                    body = body.replace('__TOKEN__', token).replace(
                        '__BOW_LENGTH_M__', json.dumps(bow_length_m))
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8' if page else
                                 'text/javascript; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Frame-Options', 'DENY')
                self.end_headers()
                self.wfile.write(body.encode())
                return
            if not self.valid_host() or not self.authorized():
                self.respond({'error': 'Unauthorized'}, 403); return
            if self.path == '/api/status':
                self.respond(recorder.snapshot())
            elif self.path == '/api/chart':
                self.respond(recorder.chart())
            elif self.path == '/api/orientation':
                self.respond(recorder.orientation_state())
            elif self.path == '/api/config':
                parent = ROOT/'out'
                parent.mkdir(exist_ok=True)
                self.respond(dict(directory=str(parent), name=datetime.now().strftime('run_%Y%m%d_%H%M%S'),
                                  ports=[dict(device=p.device, description=p.description) for p in list_ports.comports()]))
            else:
                self.respond({'error': 'Not found'}, 404)

        def do_POST(self):
            if not self.valid_host() or not self.authorized():
                self.respond({'error': 'Unauthorized'}, 403); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 <= length <= 8192: raise ValueError('Request body too large.')
                data = json.loads(self.rfile.read(length) or b'{}')
                if self.path == '/api/preview':
                    recorder.start(data['port'], '', '', data['baud'], preview_only=True)
                    self.respond(recorder.snapshot())
                elif self.path == '/api/connection':
                    recorder.switch_preview(data['port'], data['baud'])
                    self.respond(recorder.snapshot())
                elif self.path == '/api/start':
                    recorder.start(data['port'], data['directory'], data['name'], data['baud'])
                    self.respond(recorder.snapshot())
                elif self.path == '/api/choose':
                    self.respond({'directory': choose_directory()})
                elif self.path == '/api/orientation/reset':
                    recorder.reset_orientation()
                    self.respond(recorder.orientation_state())
                elif self.path in ('/api/pause', '/api/resume', '/api/stop'):
                    recorder.transition(self.path.rsplit('/', 1)[1])
                    self.respond(recorder.snapshot())
                else:
                    self.respond({'error': 'Not found'}, 404)
            except (ValueError, KeyError, OSError, subprocess.TimeoutExpired) as exc:
                self.respond({'error': str(exc)}, 400)
    return Handler


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, default=0, help='Local webpage port; default chooses a free port')
    p.add_argument('--no-browser', action='store_true')
    p.add_argument('--raw-capture', action='store_true',
                   help='also save a bounded copy of the serial input for each recording')
    p.add_argument('--transport', choices=TRANSPORTS, default='auto',
                   help='receive transport for the selected recorder port')
    p.add_argument('--bow-length-m', type=float,
                   help='usable bow-hair length in metres for the orientation viewer (default 0.61)')
    args = p.parse_args()
    if args.bow_length_m is not None and (not isfinite(args.bow_length_m) or args.bow_length_m <= 0):
        p.error('--bow-length-m must be a positive finite length')
    recorder = Recorder(raw_capture=args.raw_capture, transport=args.transport)
    handler = make_handler(recorder, secrets.token_hex(32), args.bow_length_m)
    server = ThreadingHTTPServer(('127.0.0.1', args.port), handler)
    url = f'http://127.0.0.1:{server.server_port}/'
    print(f'Recorder: {url}\nUse "Stop and save" in the browser to save your recording. '
          'Recording continues if you close the page.', flush=True)
    if not args.no_browser: webbrowser.open(url)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        recorder.shutting_down = True
        if recorder.control() in ('recording', 'paused', 'previewing'): recorder.transition('stop')
        if recorder.thread: recorder.thread.join()
        server.server_close()


if __name__ == '__main__':
    main()
