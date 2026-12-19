"""Petoi (OpenCat) serial driver. Only this file talks to the robot.

* Sends ASCII skill tokens such as kwkF, kbalance (see config.commands).
* Gait commands are only sent when they change, never faster than serial.min_interval.
* Skills (pick / place) are always sent.
* On stop or exit the robot gets the stop token (kbalance) so it stands still.
"""
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pragma: no cover
    serial = None


def list_ports():
    if serial is None:
        return []
    return [(p.device, p.description) for p in serial.tools.list_ports.comports()]


def guess_port():
    """Pick the most likely Petoi port (USB serial adapters / Bluetooth SPP)."""
    ports = list_ports()
    keys = ("usb", "ch340", "ch910", "cp210", "ftdi", "uart", "bittle", "petoi", "bluetooth", "acm", "usbmodem", "wch")
    for dev, desc in ports:
        if any(k in (dev + " " + desc).lower() for k in keys):
            return dev
    # skip built-in motherboard ports (Linux ttyS*, Windows COM1 without description)
    rest = [d for d, desc in ports if not d.startswith("/dev/ttyS") and not (d == "COM1" and "usb" not in desc.lower())]
    return rest[0] if rest else None


class PetoiSerial:
    def __init__(self, cfg, logger=None):
        if serial is None:
            raise RuntimeError("pyserial missing: pip install -r requirements.txt")
        sc = cfg.serial
        port = sc.port if sc.port != "auto" else guess_port()
        if not port:
            raise RuntimeError("No serial port found. Plug in the Petoi (USB or pair Bluetooth) and run "
                               "'python run.py check'.")
        self.cfg = cfg
        self.cmds = cfg.commands
        self.term = sc.terminator.encode().decode("unicode_escape")
        self.min_interval = sc.min_interval
        self.echo = sc.echo
        self.log = logger
        print(f"[petoi] opening {port} @ {sc.baud}")
        self.ser = serial.Serial(port, sc.baud, timeout=0.05, write_timeout=1)
        self.port = port
        time.sleep(sc.startup_wait)  # boards reset when the port opens
        self.ser.reset_input_buffer()
        self.last = None
        self.last_time = 0.0
        self._lock = threading.Lock()
        self._run = True
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        self.stop()

    def _read_loop(self):
        buf = b""
        while self._run:
            try:
                data = self.ser.read(256)
            except Exception:
                time.sleep(0.2)
                continue
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    txt = line.decode(errors="replace").strip()
                    if txt and self.echo:
                        print(f"[petoi<] {txt}")

    def _write(self, token):
        with self._lock:
            wait = self.min_interval - (time.monotonic() - self.last_time)
            if wait > 0:
                time.sleep(wait)
            try:
                self.ser.write((token + self.term).encode())
            except Exception as e:  # reconnect once
                print(f"[petoi] write failed ({e}), reconnecting")
                try:
                    self.ser.close()
                    self.ser.open()
                    self.ser.write((token + self.term).encode())
                except Exception as e2:
                    print(f"[petoi] reconnect failed: {e2}")
                    return
            self.last_time = time.monotonic()
        if self.log:
            self.log.command(token)

    # --- public API (same as SimPetoi)
    def command(self, name):
        """Gait / posture by abstract name, sent only if it changed."""
        token = self.cmds[name]
        if token != self.last:
            self._write(token)
            self.last = token

    def skill(self, name):
        token = self.cmds[name]
        self._write(token)
        self.last = token

    def raw(self, token):
        self._write(token)
        self.last = token

    def stop(self):
        self.command("stop")

    @property
    def busy(self):
        return False

    def close(self):
        try:
            self.raw(self.cmds.stop)
            time.sleep(0.5)
            self.raw(self.cmds.rest)
            time.sleep(0.3)
        finally:
            self._run = False
            self.ser.close()


class NullPetoi:
    """Used by 'view' and '--replay': accepts commands and does nothing."""

    def __init__(self, cfg, logger=None):
        self.cmds = cfg.commands
        self.last = None
        self.log = logger

    def command(self, name):
        tok = self.cmds[name]
        if tok != self.last and self.log:
            self.log.command(tok)
        self.last = tok

    def skill(self, name):
        self.last = self.cmds[name]
        if self.log:
            self.log.command(self.last)

    def raw(self, token):
        self.last = token

    def stop(self):
        self.command("stop")

    busy = False

    def close(self):
        pass
