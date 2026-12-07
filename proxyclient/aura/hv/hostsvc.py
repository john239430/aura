# SPDX-License-Identifier: MIT
"""Host services for the Windows personality (mirror of src/hv/windows/hv_hostsvc.h).

Two things the Mac can do for a running guest:

  * back the emulated USB mass-storage disks with image files (HV_HOSTSVC events);
  * a control channel: screenshots of the guest's screen and key injection into the emulated keyboard,
    driven by small JSON files dropped in ``<ctl_dir>/inbox`` (see tools/aura_ctl.py).

The proxy only listens while EL2 is stopped in an event, so the control channel works by waking EL2:
any byte on the proxy port makes hv_tick() raise HV_USER_INTERRUPT, whose handler lands in
``HostService.on_interrupt``.  A kicker thread writes that byte only while commands are pending, so an
idle session costs nothing.
"""
import json
import os
import struct
import threading
import time
import zlib
from pathlib import Path

HOSTSVC_MAGIC = 0x43565348
HOSTSVC_VERSION = 5
MAX_DISKS = 2
MAX_KEYS = 24
MAX_MOUSE = 16
LED_NONE, LED_SET, LED_PULSE = 0, 1, 2
DISK_RO = 1
DISK_CDROM = 2

OP_DISK_READ = 1
OP_DISK_WRITE = 2
OP_DISK_WRITEV = 3  # gather write: off = address of `count` (off, len) entries, buf = the runs back to back
ST_OK = 0
ST_IO = 5

LINE = 64 * 1024

# struct hostsvc_shared, little-endian, no padding (every field is naturally aligned as laid out)
SHARED = struct.Struct("<II" "QQ" "II" "Q" "IIII" "QQ" "II" "II" "192s" "IIII" "64s" "QIIII" "IIII")
SHARED_FIELDS = ("magic", "version", "disk0_bytes", "disk1_bytes", "disk0_flags", "disk1_flags", "fb_base",
                 "fb_width", "fb_height", "fb_stride", "fb_valid", "counter", "cntfrq", "events",
                 "keys_dropped", "nkeys", "flags", "keys", "nmouse", "led_cmd", "led_bits", "led_ms", "mouse",
                 "tpfw_buf", "tpfw_cap", "tpfw_len", "tpfw_iface_off", "tpfw_pad",
                 "tp_div", "tp_wheel_div", "tp_spare0", "tp_spare1")
OFF_DISKS = 8
OFF_NKEYS = 80
OFF_NMOUSE = 280
OFF_TPFW = 360
OFF_TP = 384
assert SHARED.size == 400
# struct hostsvc_req
REQ = struct.Struct("<IIIIQQQQ")


class HostDisk:
    """An image file on the Mac. New images are sparse. A `cdrom` is an ISO shown to the guest as a
    DVD-ROM drive (2048-byte blocks, always read-only); anything else is a 512-byte-block disk."""

    def __init__(self, path, size=None, readonly=False, cdrom=False):
        self.path = Path(path).expanduser()
        self.cdrom = cdrom
        self.readonly = readonly or cdrom
        if not self.path.exists():
            if self.readonly or not size:
                raise FileNotFoundError(f"{self.path} does not exist (a new read-write disk needs a size)")
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.path, "wb") as f:
                f.truncate(size)
        self.fd = os.open(self.path, os.O_RDONLY if self.readonly else os.O_RDWR)
        actual = os.fstat(self.fd).st_size
        if size and not self.readonly and actual < size:
            os.ftruncate(self.fd, size)
            actual = size
        block = 2048 if cdrom else 512
        self.bytes = actual - actual % block
        if not self.bytes:
            raise ValueError(f"{self.path} is empty")
        self.reads = self.writes = self.read_bytes = self.write_bytes = 0

    def read(self, off, n):
        data = os.pread(self.fd, n, off)
        if len(data) < n:
            data += bytes(n - len(data))
        self.reads += 1
        self.read_bytes += n
        return data

    def write(self, off, data):
        if self.readonly:
            raise PermissionError("read-only disk")
        view = memoryview(data)
        done = 0
        while done < len(view):
            done += os.pwrite(self.fd, view[done:], off + done)
        self.writes += 1
        self.write_bytes += len(data)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


def parse_disk_spec(spec):
    """``path[:opt[,opt...]]`` with opt = ro | rw | cd | <N>g (size in GiB, used when creating)."""
    if ":" in spec:
        path, opts = spec.rsplit(":", 1)
    else:
        path, opts = spec, ""
    readonly, size, cdrom = None, None, False
    for opt in filter(None, opts.split(",")):
        if opt == "ro":
            readonly = True
        elif opt == "rw":
            readonly = False
        elif opt == "cd":
            cdrom = True
        elif opt.endswith("g") and opt[:-1].isdigit():
            size = int(opt[:-1]) << 30
        else:  # a ':' that belonged to the path
            path = spec
            readonly, size, cdrom = None, None, False
            break
    return path, size, bool(readonly), cdrom


# ---------------------------------------------------------------- keyboard

_HID = {}
for _i, _c in enumerate("abcdefghijklmnopqrstuvwxyz"):
    _HID[_c] = 0x04 + _i
for _i, _c in enumerate("1234567890"):
    _HID[_c] = 0x1E + _i
_HID.update({"enter": 0x28, "return": 0x28, "esc": 0x29, "escape": 0x29, "backspace": 0x2A, "tab": 0x2B,
             "space": 0x2C, "-": 0x2D, "=": 0x2E, "[": 0x2F, "]": 0x30, "\\": 0x31, ";": 0x33, "'": 0x34,
             "`": 0x35, ",": 0x36, ".": 0x37, "/": 0x38, "capslock": 0x39, "printscreen": 0x46,
             "scrolllock": 0x47, "pause": 0x48, "insert": 0x49, "home": 0x4A, "pageup": 0x4B, "delete": 0x4C,
             "del": 0x4C, "end": 0x4D, "pagedown": 0x4E, "right": 0x4F, "left": 0x50, "down": 0x51,
             "up": 0x52, "menu": 0x65})
for _i in range(12):
    _HID[f"f{_i + 1}"] = 0x3A + _i
_SHIFTED = {"!": "1", "@": "2", "#": "3", "$": "4", "%": "5", "^": "6", "&": "7", "*": "8", "(": "9",
            ")": "0", "_": "-", "+": "=", "{": "[", "}": "]", "|": "\\", ":": ";", '"': "'", "~": "`",
            "<": ",", ">": ".", "?": "/"}
_MOD = {"ctrl": 1, "control": 1, "shift": 2, "alt": 4, "gui": 8, "win": 8, "windows": 8, "cmd": 8, "super": 8}


def _tap(mod, usage):
    return [bytes([mod, 0, usage, 0, 0, 0, 0, 0]), bytes(8)]


def keys_for_text(text):
    """Press/release HID reports typing `text` on a US keyboard."""
    reports = []
    for ch in text:
        if ch == "\n":
            reports += _tap(0, _HID["enter"])
        elif ch == "\t":
            reports += _tap(0, _HID["tab"])
        elif ch == " ":
            reports += _tap(0, _HID["space"])
        elif ch.isupper() and ch.lower() in _HID:
            reports += _tap(_MOD["shift"], _HID[ch.lower()])
        elif ch in _SHIFTED:
            reports += _tap(_MOD["shift"], _HID[_SHIFTED[ch]])
        elif ch in _HID:
            reports += _tap(0, _HID[ch])
        else:
            raise ValueError(f"cannot type {ch!r}")
    return reports


def keys_for_combo(combo):
    """'shift+f10', 'ctrl+alt+delete', 'enter' -> press/release reports."""
    mod, usage = 0, None
    for part in combo.lower().split("+"):
        part = part.strip()
        if part in _MOD:
            mod |= _MOD[part]
        elif part in _HID:
            usage = _HID[part]
        else:
            raise ValueError(f"unknown key {part!r} in {combo!r}")
    if usage is None:  # modifier-only chord, e.g. a lone Windows key
        return [bytes([mod, 0, 0, 0, 0, 0, 0, 0]), bytes(8)]
    return _tap(mod, usage)


# ---------------------------------------------------------------- screenshots

def _png(path, width, height, rows):
    def chunk(tag, data):
        body = tag + data
        return struct.pack(">I", len(data)) + body + struct.pack(">I", zlib.crc32(body) & 0xFFFFFFFF)

    raw = b"".join(b"\x00" + row for row in rows)
    data = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(raw, 3)) + chunk(b"IEND", b""))
    Path(path).write_bytes(data)


def _bgra_to_rgb_row(row, scale):
    """One row of BGRA pixels -> RGB bytes, keeping every `scale`-th pixel."""
    step = 4 * scale
    r, g, b = row[2::step], row[1::step], row[0::step]
    out = bytearray(len(r) * 3)
    out[0::3], out[1::3], out[2::3] = r, g, b
    return bytes(out)


def _clamp(v):
    return max(-127, min(127, int(v)))


def mouse_reports(cmd):
    """{"cmd":"mouse","dx":..,"dy":..,"wheel":..,"click":"left|right|middle|double","buttons":N} -> HID reports.

    Large moves are split into steps of at most 127; a click is press + release at the current position."""
    dx, dy, wheel = int(cmd.get("dx", 0)), int(cmd.get("dy", 0)), int(cmd.get("wheel", 0))
    buttons = {"left": 1, "right": 2, "middle": 4}.get(cmd.get("click"), int(cmd.get("buttons", 0)) & 7)
    reports = []
    while dx or dy:
        sx, sy = _clamp(dx), _clamp(dy)
        reports.append(struct.pack("<Bbbb", 0, sx, sy, 0))
        dx -= sx
        dy -= sy
    if wheel:
        reports.append(struct.pack("<Bbbb", 0, 0, 0, _clamp(wheel)))
    if cmd.get("click") == "double":
        reports += [struct.pack("<Bbbb", 1, 0, 0, 0), bytes(4)] * 2
    elif buttons:
        reports += [struct.pack("<Bbbb", buttons, 0, 0, 0), bytes(4)]
    return reports


class HostService:
    def __init__(self, ctl_dir, disks=(), log=print):
        self.log = log
        self.ctl_dir = Path(ctl_dir)
        self.disks = list(disks)  # index = HOSTSVC disk number
        self.lock = threading.RLock()
        self.shared_addr = None
        self.kick_pending = False
        self.kick_time = 0.0
        self.last_event = 0.0
        self.cmds = []          # parsed commands waiting for an event
        self.keyq = []          # HID reports waiting to be handed to EL2
        self.mouseq = []        # HID mouse reports waiting to be handed to EL2
        self.mouse_waiters = []
        self.key_waiters = []   # command ids to answer once keyq drains
        self.key_next = 0.0
        self.stats = {"events": 0, "disk_events": 0}
        self._stop = False
        self._thread = None
        for sub in ("inbox", "outbox", "shots"):
            (self.ctl_dir / sub).mkdir(parents=True, exist_ok=True)
        for old in (self.ctl_dir / "inbox").glob("*.json"):  # a previous session's leftovers
            old.unlink()

    # ---- transport: every proxy transaction made from an event handler gets a timeout and a resync-retry.
    # The proxy link is plain USB CDC with no recovery of its own, and a handler blocked on a short read
    # holds the whole guest stopped in EL2 forever (seen 2026-11-24: a screenshot read hung the Air).
    def _io(self, hv, fn, *args, retries=3, timeout=8.0):
        from ..proxy import UartChecksumError, UartCMDError, UartTimeout
        dev = hv.iface.dev
        old = dev.timeout
        try:
            for attempt in range(retries + 1):
                dev.timeout = timeout
                try:
                    return fn(*args)
                except (UartTimeout, UartChecksumError, UartCMDError) as exc:
                    self.stats["retries"] = self.stats.get("retries", 0) + 1
                    self.log(f"HostSvc: transport hiccup ({exc!r}); resync, retry {attempt + 1}/{retries}")
                    if attempt == retries:
                        raise
                    try:
                        dev.reset_input_buffer()
                        time.sleep(0.2)
                        dev.timeout = 3
                        hv.iface.nop()
                    except Exception:  # noqa: BLE001 -- the retry below decides
                        pass
        finally:
            dev.timeout = old

    def _rd(self, hv, addr, n):
        return self._io(hv, hv.iface.readmem, addr, n)

    def _wr(self, hv, addr, data):
        return self._io(hv, hv.iface.writemem, addr, data)

    # ---- lifecycle
    def configure(self, hv):
        """Tell EL2 which disks exist.  Must run before the guest-side MTP bring-up (hv.init()): the xHCI
        topology is fixed when hv_map_xhci() runs, which is long before the guest starts."""
        self.hv = hv
        addr = hv.p.hv_windows_hostsvc()
        magic, version = struct.unpack("<II", hv.iface.readmem(addr, 8))
        if magic != HOSTSVC_MAGIC or version != HOSTSVC_VERSION:
            raise RuntimeError(f"host-service ABI mismatch: resident {magic:#x} v{version}, "
                               f"host {HOSTSVC_MAGIC:#x} v{HOSTSVC_VERSION}")
        self.shared_addr = addr
        self._load_trackpad_firmware(hv, addr)
        sizes = [0] * MAX_DISKS
        flags = [0] * MAX_DISKS
        for i, disk in enumerate(self.disks[:MAX_DISKS]):
            if disk is not None:
                sizes[i] = disk.bytes
                flags[i] = (DISK_RO if disk.readonly else 0) | (DISK_CDROM if disk.cdrom else 0)
        hv.iface.writemem(addr + OFF_DISKS, struct.pack("<QQII", sizes[0], sizes[1], flags[0], flags[1]))
        for i, disk in enumerate(self.disks[:MAX_DISKS]):
            if disk is not None:
                self.log(f"HostSvc: disk {i}: {disk.path} ({disk.bytes >> 20} MiB"
                         f"{', DVD-ROM' if disk.cdrom else ''}{', read-only' if disk.readonly else ''})")
        self.log(f"HostSvc: shared block at {addr:#x}; control spool {self.ctl_dir}")

    def _load_trackpad_firmware(self, hv, addr):
        """Put the trackpad's multitouch firmware blob (tools/make_tpmtfw.py output) where EL2's MTP bring-up
        will map it for the coprocessor.  Optional: without the file the trackpad simply stays off."""
        path = Path(os.environ.get("AURA_TPFW") or Path(__file__).resolve().parents[5] / "firmware" / "j715" / "tpmtfw-j715.bin")
        if not path.exists():
            self.log(f"HostSvc: no trackpad firmware at {path}")
            return
        data = path.read_bytes()
        magic, version, hdr_len, blob_len, iface_off = struct.unpack("<4sIIII", data[:20])
        if magic != b"HIDF" or version != 1 or hdr_len + blob_len != len(data) or iface_off >= blob_len:
            self.log(f"HostSvc: {path} is not a valid HIDF trackpad firmware; ignored")
            return
        buf, cap = struct.unpack("<QI", hv.iface.readmem(addr + OFF_TPFW, 12))
        if not buf or blob_len > cap:
            self.log(f"HostSvc: trackpad firmware ({blob_len} B) does not fit EL2's buffer ({cap} B)")
            return
        hv.iface.writemem(buf, data[hdr_len:])
        hv.iface.writemem(addr + OFF_TPFW + 12, struct.pack("<II", blob_len, iface_off))
        self.log(f"HostSvc: trackpad firmware {path.name}: {blob_len} bytes handed to EL2 at {buf:#x}")

    def start(self, hv):
        """Start the control channel (just before the guest runs: from here the proxy port is half-duplex
        around hv_start(), and the kicker may write)."""
        self.hv = hv
        self._thread = threading.Thread(target=self._kicker, name="hostsvc-kicker", daemon=True)
        self._thread.start()

    def close(self):
        self._stop = True
        for disk in self.disks:
            if disk is not None:
                disk.close()

    def summary(self):
        out = dict(self.stats)
        for i, disk in enumerate(self.disks):
            if disk is not None:
                out[f"disk{i}"] = {"path": str(disk.path), "reads": disk.reads, "writes": disk.writes,
                                   "read_bytes": disk.read_bytes, "write_bytes": disk.write_bytes}
        return out

    # ---- kicker thread: wakes EL2 only while there is something to do
    def _poll_inbox(self):
        for path in sorted((self.ctl_dir / "inbox").glob("*.json")):
            try:
                cmd = json.loads(path.read_text())
            except (OSError, ValueError):
                continue  # half-written; next pass
            cmd.setdefault("id", path.stem)
            try:
                path.unlink()
            except OSError:
                pass
            with self.lock:
                self.cmds.append(cmd)

    def _wants_service(self):
        with self.lock:
            return (bool(self.cmds) or ((bool(self.keyq) or bool(self.mouseq)) and time.time() >= self.key_next))

    def _kicker(self):
        # Never write before the guest runs: the proxy protocol is half-duplex around hv_start().
        time.sleep(15)
        last_error = None
        while not self._stop:
            time.sleep(0.1)
            try:
                self._poll_inbox()
                now = time.time()
                if self.kick_pending and now - self.kick_time < 10:
                    continue
                if self._wants_service():
                    with self.lock:  # never inside a handler: the byte would corrupt a frame
                        self.hv.iface.dev.write(b"!")
                        self.kick_pending = True
                        self.kick_time = now
            except Exception as exc:  # noqa: BLE001 -- the control channel must never take the run down
                if repr(exc) != last_error:  # a dead port repeats forever; say it once
                    self.log(f"HostSvc: kicker: {exc!r}")
                    last_error = repr(exc)
                time.sleep(1)

    # ---- disk requests (HV_HOSTSVC)
    def on_disk_event(self, hv, info):
        from ..proxy import ExcInfo
        ctx = ExcInfo.parse(self._rd(hv, info, ExcInfo.sizeof()))
        op, _status, disk_no, count, off, length, buf, _result = REQ.unpack(self._rd(hv, ctx.data, REQ.size))
        status, result = ST_IO, 0
        disk = self.disks[disk_no] if disk_no < len(self.disks) else None
        try:
            if disk is not None and op == OP_DISK_WRITEV:
                status, result = self._writev(hv, disk, off, count, buf, length)
            elif disk is not None and off + length <= disk.bytes:
                if op == OP_DISK_READ:
                    self._wr(hv, buf, disk.read(off, length))
                    status, result = ST_OK, length
                elif op == OP_DISK_WRITE:
                    disk.write(off, self._rd(hv, buf, length))
                    status, result = ST_OK, length
        except Exception as exc:  # noqa: BLE001
            self.log(f"HostSvc: disk {disk_no} op {op} off {off:#x} len {length:#x}: {exc!r}")
        self.stats["disk_events"] += 1
        self._wr(hv, ctx.data, REQ.pack(op, status, disk_no, count, off, length, buf, result))

    def _writev(self, hv, disk, ents_addr, count, buf, total):
        """Gather write: `count` (offset, length) entries at EL2 address `ents_addr`, their data back to back at `buf`.
        Nothing is stored unless every entry checks out, so a bad request cannot leave half of it written."""
        if not 0 < count <= 65536 or total <= 0 or total > (64 << 20):
            return ST_IO, 0
        raw = self._rd(hv, ents_addr, 16 * count)
        ents = [struct.unpack_from("<QQ", raw, 16 * k) for k in range(count)]
        if sum(n for _o, n in ents) != total or any(n <= 0 or o + n > disk.bytes for o, n in ents):
            self.log(f"HostSvc: refusing a malformed gather write ({count} runs, {total} bytes)")
            return ST_IO, 0
        data = self._rd(hv, buf, total)
        pos = 0
        for o, n in ents:
            disk.write(o, data[pos:pos + n])
            pos += n
        return ST_OK, total

    # ---- control events (HV_USER_INTERRUPT)
    def read_shared(self, hv):
        return dict(zip(SHARED_FIELDS, SHARED.unpack(self._rd(hv, self.shared_addr, SHARED.size))))

    def on_interrupt(self, hv, info):
        from ..proxy import ExcInfo
        ctx = ExcInfo.parse(self._rd(hv, info, ExcInfo.sizeof()))
        self.shared_addr = ctx.data or self.shared_addr
        self.kick_pending = False
        self.last_event = time.time()
        self.stats["events"] += 1
        with self.lock:
            cmds, self.cmds = self.cmds, []
        for cmd in cmds:
            self._run(hv, cmd)
        self._flush_keys(hv)

    def _done(self, cmd, **result):
        result.setdefault("ok", True)
        result["cmd"] = cmd.get("cmd")
        (self.ctl_dir / "outbox" / f"{cmd['id']}.json").write_text(json.dumps(result, indent=1))

    def _run(self, hv, cmd):
        name = cmd.get("cmd")
        try:
            if name == "shot":
                self._done(cmd, **self._shot(hv, cmd))
            elif name in ("type", "key"):
                if name == "type":
                    reports = keys_for_text(cmd["text"])
                else:
                    reports = []
                    for combo in cmd["keys"]:
                        reports += keys_for_combo(combo)
                with self.lock:
                    self.keyq += reports
                    self.key_waiters.append(cmd)
            elif name == "mouse":
                reports = mouse_reports(cmd)
                with self.lock:
                    self.mouseq += reports
                    self.mouse_waiters.append(cmd)
            elif name == "led":
                self._led(hv, cmd)
                self._done(cmd, led=cmd.get("mode"))
            elif name == "power":
                # one press of the Air's power button for Windows (hv_battery.c watches power_button)
                cur = struct.unpack("<I", hv.iface.readmem(self.shared_addr + OFF_TP + 8, 4))[0]
                self._wr(hv, self.shared_addr + OFF_TP + 8, struct.pack("<I", (cur + 1) & 0xffffffff))
                self._done(cmd, presses=cur + 1)
            elif name == "trackpad":
                div, wdiv = int(cmd.get("speed", 0)), int(cmd.get("scroll", 0))
                self._wr(hv, self.shared_addr + OFF_TP, struct.pack("<II", div, wdiv))
                self._done(cmd, tp_div=div, tp_wheel_div=wdiv)
            elif name == "status":
                sh = self.read_shared(hv)
                for key in ("keys", "mouse"):
                    sh.pop(key, None)
                self._done(cmd, shared=sh, service=self.summary())
            else:
                self._done(cmd, ok=False, error=f"unknown command {name!r}")
        except Exception as exc:  # noqa: BLE001
            self.log(f"HostSvc: command {name!r} failed: {exc!r}")
            self._done(cmd, ok=False, error=repr(exc))

    def _led(self, hv, cmd):
        mode = cmd.get("mode", "pulse")
        if mode == "pulse":
            fields = (LED_PULSE, 0x02, int(cmd.get("ms", 2000)))
        elif mode == "on":
            fields = (LED_SET, 0x02, 0)
        elif mode == "off":
            fields = (LED_SET, 0x00, 0)
        elif mode == "all":
            fields = (LED_SET, 0x07, 0)
        else:
            raise ValueError(f"unknown LED mode {mode!r}")
        # nmouse stays as it is; write only the LED words (led_cmd, led_bits, led_ms at OFF_NMOUSE+4)
        self._wr(hv, self.shared_addr + OFF_NMOUSE + 4, struct.pack("<III", *fields))

    def _flush_mouse(self, hv):
        with self.lock:
            if not self.mouseq:
                return
            batch, self.mouseq = self.mouseq[:MAX_MOUSE], self.mouseq[MAX_MOUSE:]
            waiters = []
            if not self.mouseq:
                waiters, self.mouse_waiters = self.mouse_waiters, []
            self.key_next = max(self.key_next, time.time() + 0.1)
        self._wr(hv, self.shared_addr + OFF_NMOUSE,
                          struct.pack("<I", len(batch)))
        self._wr(hv, self.shared_addr + OFF_NMOUSE + 16,
                          b"".join(batch) + bytes(4 * (MAX_MOUSE - len(batch))))
        for cmd in waiters:
            self._done(cmd, delivered=True)

    def _flush_keys(self, hv):
        self._flush_mouse(hv)
        with self.lock:
            if not self.keyq:
                return
            batch, self.keyq = self.keyq[:8], self.keyq[8:]
            waiters = []
            if not self.keyq:
                waiters, self.key_waiters = self.key_waiters, []
            self.key_next = time.time() + 0.35  # let the guest drain EL2's 32-entry report queue
        self._wr(hv, self.shared_addr + OFF_NKEYS,
                          struct.pack("<II", len(batch), 0) + b"".join(batch) +
                          bytes(8 * (MAX_KEYS - len(batch))))
        for cmd in waiters:
            self._done(cmd, delivered=True)

    def _shot(self, hv, cmd):
        sh = self.read_shared(hv)
        if not sh["fb_valid"]:
            raise RuntimeError("the guest has no framebuffer shadow yet")
        scale = int(cmd.get("scale", 1))
        fw, fh, stride, base = sh["fb_width"], sh["fb_height"], sh["fb_stride"], sh["fb_base"]
        x0, y0, w, h = cmd.get("crop") or (0, 0, fw, fh)
        x0, y0 = max(0, min(x0, fw - 1)), max(0, min(y0, fh - 1))
        w, h = max(1, min(w, fw - x0)), max(1, min(h, fh - y0))
        started = time.time()
        rows = []
        if scale == 1 and w == fw and x0 == 0:
            band = 32
            for y in range(y0, y0 + h, band):
                n = min(band, y0 + h - y)
                block = self._rd(hv, base + y * stride, n * stride)
                for r in range(n):
                    rows.append(_bgra_to_rgb_row(block[r * stride:r * stride + w * 4], 1))
        else:
            for y in range(y0, y0 + h, scale):
                row = self._rd(hv, base + y * stride + x0 * 4, w * 4)
                rows.append(_bgra_to_rgb_row(row, scale))
        out_w = len(rows[0]) // 3
        path = cmd.get("path") or str(self.ctl_dir / "shots" / f"shot-{time.strftime('%H%M%S')}.png")
        _png(path, out_w, len(rows), rows)
        return {"path": path, "width": out_w, "height": len(rows), "seconds": round(time.time() - started, 1),
                "source": f"{fw}x{fh}"}
