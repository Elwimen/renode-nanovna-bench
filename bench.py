#!/usr/bin/env python3
# renode-nanovna-bench: a window on the Renode simulation of the NanoVNA-H4. GPLv3 or later (see LICENSE).
#
# The firmware exactly as built for the unit, with its screen, the jog, the touch panel and a bench
# of parts on its ports. The simulation itself (Renode models, platform, h4.resc) is the folder
# nanovna-h4/ of the patched Renode (github.com/Elwimen/renode, branch nanovna-h4), which
# GrimoireVNA (github.com/Elwimen/GrimoireVNA) has as its submodule third_party/renode.
#
#   ./bench.py [--renode-dir ../renode] [--elf firmware.elf] [--landscape] [--scale 2]
#
#   screen   left button: touch (press, drag, release)
#   jog      mouse wheel anywhere in the window, or Up / Down: the lever (wheel up = lever up,
#            GPIOA_LEVER2; "Reverse wheel" swaps it); middle button, Enter or Space: push (hold for long)
#   zoom     1x to 3x, scaled Sharp / Scale2x (EPX) / Smooth / Nearest: see upscale.py
#   ports    the calibration kit: on PORT 1 open, short, 50 / 75 / 100 ohm loads (other model
#            strings can be typed into the list, Enter); between PORT 1 and PORT 2 nothing, the
#            coax as the thru, an attenuator, or a low / high / band pass filter (frequency, width,
#            order, loss); a 15 cm coax on PORT 1 (the part at its far end) or on PORT 2.
#            i2c1.codec Port0 / Between / BetweenLoss / Coax.
#
# Renode runs headless with its monitor on a local TCP port. The window drives it in slices of
# virtual time (emulation RunFor), so a jog push or a touch lasts a known virtual time however fast
# the host is; between slices it reads the screen (spi1.bus.lcd DumpPicture, RGB565).
# The flash storage and SD card are nanovna-h4/out/flash_storage.bin and out/sd.img in the Renode
# checkout, kept between runs as h4.resc keeps them; Renode's log goes to nanovna-h4/out/bench.log.
#
# Needs PyQt6, numpy and OpenCV (requirements.txt), and Renode built (./build.sh in its checkout).
import argparse
import os
import queue
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
from PyQt6.QtCore import QEvent, QThread, QTimer, Qt, pyqtSignal
from PyQt6.QtGui import QImage, QKeyEvent, QPixmap

from upscale import MODES, upscale
from PyQt6.QtWidgets import (QApplication, QCheckBox, QComboBox, QFileDialog, QGridLayout, QHBoxLayout,
                             QButtonGroup, QDoubleSpinBox, QFormLayout, QLabel, QSpinBox, QMainWindow, QPushButton, QRadioButton, QVBoxLayout, QWidget)

HERE = os.path.dirname(os.path.abspath(__file__))
# The Renode checkout with the NanoVNA-H4 simulation in nanovna-h4/ (Elwimen/renode, branch
# nanovna-h4): --renode-dir, $RENODE_DIR, ../renode, or GrimoireVNA's submodule next to this repository
def _default_renode_dir():
    for d in (os.environ.get("RENODE_DIR"), os.path.join(HERE, "..", "renode"),
              os.path.join(HERE, "..", "GrimoireVNA", "third_party", "renode")):
        if d and os.path.exists(os.path.join(d, "nanovna-h4", "scripts", "h4.resc")):
            return os.path.normpath(d)
    return os.path.normpath(os.path.join(HERE, "..", "renode"))


ROOT = _default_renode_dir()
SIM = os.path.join(ROOT, "nanovna-h4")
VIEW_ROTATION = 90      # 90: portrait (GrimoireVNA); 0: landscape (NanoVNA-D and most others)
SCREEN_W, SCREEN_H = 320, 480       # the picture as viewed: portrait (ViewRotation 90, ports on top); main() swaps for landscape
SLICE = 0.04                        # virtual seconds per slice
JOG_HOLD, JOG_GAP = 0.06, 0.04      # a lever step: held, then released, in virtual seconds
MIN_HOLD = 0.06                     # a push or touch lasts at least this long

PIN_DOWN, PIN_PUSH, PIN_UP = 1, 2, 3   # GPIOA_LEVER1, GPIOA_PUSH, GPIOA_LEVER2 (firmware/platform/board.h)

# The calibration kit: label -> the model's string (H4_Dut in nanovna-h4/models/H4_I2CDevices.cs). Anything else
# the model takes can be typed into the list (e.g. "z 25 10", "rlc 50 1e-6 100e-12", "gamma 0.5 90").
PORT0 = {"Open": "open", "Short": "short", "Load 50 \u03a9": "load", "Load 75 \u03a9": "z 75 0",
         "Load 100 \u03a9": "z 100 0"}
# Between PORT 1 and PORT 2 (H4_Dut.Between), and the settings each one uses
BETWEEN = ["Nothing", "Coax (thru)", "Attenuator", "Low pass", "High pass", "Band pass"]
BETWEEN_FIELDS = {"Attenuator": ("atten",), "Low pass": ("freq", "order", "loss"),
                  "High pass": ("freq", "order", "loss"), "Band pass": ("freq", "bw", "order", "loss")}
COAX = {"Not used": "off", "On PORT 1": "port0", "On PORT 2": "port1"}
COAX_CM = 15


class Monitor:
    """Renode's monitor over TCP: send one command, read up to the next prompt."""

    def __init__(self, port):
        self.sock = None
        self.port = port
        self.buf = b""
        self.prompt = b"(h4) "

    def connect(self, timeout=60):
        end = time.time() + timeout
        while True:
            try:
                self.sock = socket.create_connection(("127.0.0.1", self.port))
                break
            except OSError:
                if time.time() > end:
                    raise
                time.sleep(0.2)
        self._until_prompt()

    def _until_prompt(self):
        while self.prompt not in self.buf:
            data = self.sock.recv(65536)
            if not data:
                raise ConnectionError("Renode closed the monitor")
            self.buf += data
        reply, _, self.buf = self.buf.partition(self.prompt)
        return reply

    def cmd(self, line):
        self.sock.sendall(line.encode() + b"\n")
        reply = self._until_prompt().decode(errors="replace").replace("\r", "")
        # the first line is the echo of the command
        lines = reply.split("\n", 1)
        return lines[1].strip() if len(lines) > 1 else ""

    def close(self):
        if self.sock:
            try:
                self.sock.sendall(b"q\n")
            except OSError:
                pass
            self.sock.close()


class Sim(QThread):
    frame = pyqtSignal(object)     # bytes: the picture, RGB565 little endian, SCREEN_W x SCREEN_H
    status = pyqtSignal(str)
    failed = pyqtSignal(str)

    def __init__(self, renode, elf):
        super().__init__()
        self.renode, self.elf = renode, elf
        self.inputs = queue.Queue()     # ("cmd", text) | ("run", virtual seconds)
        self.paused = False
        self.turbo = False
        self.stopping = False
        self.proc = None
        self.shutdown_lock = threading.Lock()
        self.shut_down = False

    # ---- input, from the GUI thread ----
    def send(self, *items):
        for it in items:
            self.inputs.put(it)

    # ---- the loop ----
    def run(self):
        try:
            self._run()
        except Exception as e:      # shown in the window; the simulation has stopped
            if not self.stopping:
                self.failed.emit(f"{type(e).__name__}: {e}")
        finally:
            self._shutdown()

    def _free_port(self):
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            return s.getsockname()[1]

    def _run(self):
        out = os.path.join(SIM, "out")
        os.makedirs(out, exist_ok=True)
        subprocess.run([os.path.join(SIM, "make_sd.sh")], check=True, stdout=subprocess.DEVNULL)
        port = self._free_port()
        script = f"$elf=@{self.elf}; $viewRotation={VIEW_ROTATION}; i @{os.path.join(SIM, 'scripts', 'h4.resc')}; logLevel 3"
        self.status.emit("starting Renode ...")
        log = open(os.path.join(out, "bench.log"), "w")
        self.proc = subprocess.Popen([self.renode, "--disable-xwt", "--plain", "-P", str(port), "-e", script],
                                     stdout=log, stderr=subprocess.STDOUT, cwd=ROOT,
                                     start_new_session=True)   # its own group: bash wrapper + dotnet
        self.mon = Monitor(port)
        self.mon.connect()
        tmp = self.tmp = tempfile.mkdtemp(prefix="nanovna-bench-")
        raw = os.path.join(tmp, "screen.raw")
        vtime, frames = 0.0, 0
        t0 = time.time()
        rate_t, rate_v, rate_f = t0, 0.0, 0
        while not self.stopping:
            if self.paused:
                self._apply_inputs()     # still apply DUT changes etc.
                time.sleep(0.05)
                continue
            vtime += self._apply_inputs()
            wall = time.time()
            self.mon.cmd(f'emulation RunFor "{SLICE}"')
            vtime += SLICE
            self.mon.cmd(f"spi1.bus.lcd DumpPicture @{raw}")
            with open(raw, "rb") as f:
                data = f.read()
            if len(data) == SCREEN_W * SCREEN_H * 2:
                self.frame.emit(data)
                frames += 1
            # no faster than real time unless asked
            if not self.turbo:
                ahead = SLICE - (time.time() - wall)
                if ahead > 0:
                    time.sleep(ahead)
            now = time.time()
            if now - rate_t >= 1.0:
                speed = (vtime - rate_v) / (now - rate_t)
                fps = (frames - rate_f) / (now - rate_t)
                self.status.emit(f"virtual {vtime:7.1f} s   speed {speed:4.2f}x   {fps:4.1f} fps")
                rate_t, rate_v, rate_f = now, vtime, frames

    def _apply_inputs(self):
        """Run the queued inputs; returns the virtual time they ran."""
        ran = 0.0
        while True:
            try:
                kind, arg = self.inputs.get_nowait()
            except queue.Empty:
                return ran
            if kind == "cmd":
                reply = self.mon.cmd(arg)
                if reply and ("rror" in reply or "xception" in reply):
                    self.status.emit(f"{arg}: {reply.splitlines()[0]}")
            elif kind == "run" and not self.paused:
                self.mon.cmd(f'emulation RunFor "{arg}"')
                ran += arg
            elif kind == "screenshot":
                self.mon.cmd(f"spi1.bus.lcd SaveScreenshot @{arg}")
                self.status.emit(f"saved {arg}")

    def stop(self):
        self.stopping = True
        self.wait(15000)
        self._shutdown()

    def _shutdown(self):
        """Stop Renode: once, from whichever thread gets here first."""
        with self.shutdown_lock:
            if self.shut_down:
                return
            self.shut_down = True
        if getattr(self, "tmp", None):
            shutil.rmtree(self.tmp, ignore_errors=True)
        if getattr(self, "mon", None):
            try:
                self.mon.close()        # "q": Renode quits
            except OSError:
                pass
        if self.proc:
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                pass
            # the wrapper may be gone with dotnet still running, or neither quit: end the whole group
            for sig in (signal.SIGTERM, signal.SIGKILL):
                try:
                    os.killpg(self.proc.pid, sig)
                except ProcessLookupError:
                    break
                time.sleep(1)


class Screen(QLabel):
    """The LCD picture; left button is the touch panel, middle button the jog's push."""

    def __init__(self, win, scale):
        super().__init__()
        self.win, self.scale = win, scale
        self.mode = MODES[0]
        self.last = None
        self.touching = False
        self.setFixedSize(int(SCREEN_W * scale), int(SCREEN_H * scale))
        self.setStyleSheet("background: black")
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus)  # a click on the screen takes the keys back for the jog
        self.setMouseTracking(False)

    def set_scale(self, scale):
        self.scale = scale
        self.setFixedSize(int(SCREEN_W * scale), int(SCREEN_H * scale))
        self.redraw()

    def set_mode(self, mode):
        self.mode = mode
        self.redraw()

    def show_frame(self, data):
        if data == self.last:
            return                  # the same picture: nothing to scale
        self.last = data
        self.redraw()

    def redraw(self):
        if self.last is None:
            return
        p = np.frombuffer(self.last, dtype="<u2").reshape(SCREEN_H, SCREEN_W)
        w, h = self.width(), self.height()
        rgb = np.ascontiguousarray(upscale(p, w, h, self.mode))
        self.setPixmap(QPixmap.fromImage(QImage(rgb.data, w, h, 3 * w, QImage.Format.Format_RGB888).copy()))

    def _pixel(self, ev):
        p = ev.position()
        x = min(SCREEN_W - 1, max(0, int(p.x() / self.scale)))
        y = min(SCREEN_H - 1, max(0, int(p.y() / self.scale)))
        return x, y

    def mousePressEvent(self, ev):
        if ev.button() == Qt.MouseButton.LeftButton:
            x, y = self._pixel(ev)
            self.touching = True
            self.win.sim.send(("cmd", f"adc2 TouchPixel {x} {y}"), ("run", MIN_HOLD))
        elif ev.button() == Qt.MouseButton.MiddleButton:
            self.win.push(True)

    def mouseMoveEvent(self, ev):
        if self.touching:
            x, y = self._pixel(ev)
            self.win.sim.send(("cmd", f"adc2 TouchPixel {x} {y}"))

    def mouseReleaseEvent(self, ev):
        if ev.button() == Qt.MouseButton.LeftButton and self.touching:
            self.touching = False
            self.win.sim.send(("cmd", "adc2 TouchRelease"))
        elif ev.button() == Qt.MouseButton.MiddleButton:
            self.win.push(False)


class Window(QMainWindow):
    def __init__(self, renode, elf, scale):
        super().__init__()
        self.setWindowTitle("NanoVNA-H4 bench (Renode)")
        self.sim = Sim(renode, elf)
        self.pushed = False
        self.wheel = 0          # wheel travel not yet turned into lever steps (120 = one notch)

        self.screen = Screen(self, scale)
        side = QVBoxLayout()

        jog = QGridLayout()
        up, push, down = QPushButton("\u25b2"), QPushButton("\u25cf"), QPushButton("\u25bc")
        up.clicked.connect(lambda: self.lever(True))
        down.clicked.connect(lambda: self.lever(False))
        push.pressed.connect(lambda: self.push(True))
        push.released.connect(lambda: self.push(False))
        for b in (up, push, down):
            b.setFixedWidth(60)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        jog.addWidget(QLabel("Jog"), 0, 0)
        jog.addWidget(up, 1, 0)
        jog.addWidget(push, 2, 0)
        jog.addWidget(down, 3, 0)
        side.addLayout(jog)

        side.addSpacing(8)
        side.addWidget(QLabel("<b>PORT 1</b> (S11)"))
        self.port0 = QComboBox()
        self.port0.setEditable(True)
        self.port0.addItems(PORT0)
        self.port0.textActivated.connect(self._hookup)
        side.addWidget(self.port0)
        side.addWidget(QLabel("<b>Between PORT 1 and PORT 2</b>"))
        self.between = QComboBox()
        self.between.addItems(BETWEEN)
        self.between.currentTextChanged.connect(self._hookup)
        side.addWidget(self.between)
        form = QFormLayout()
        def spin(lo, hi, value, decimals, suffix):
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi); sb.setDecimals(decimals); sb.setValue(value); sb.setSuffix(suffix)
            sb.setKeyboardTracking(False)       # typed values count on Enter or leaving the field
            sb.valueChanged.connect(self._hookup)
            return sb
        self.fields = {
            "atten": ("Attenuation", spin(0, 80, 10, 1, " dB")),
            "freq": ("Frequency", spin(0.01, 2000, 30, 3, " MHz")),
            "bw": ("Bandwidth", spin(0.001, 1000, 1, 3, " MHz")),
            "order": ("Order", QSpinBox()),
            "loss": ("Loss", spin(0, 20, 0, 1, " dB")),
        }
        order = self.fields["order"][1]
        order.setRange(1, 9); order.setValue(5); order.setKeyboardTracking(False)
        order.valueChanged.connect(self._hookup)
        for label, w in self.fields.values():
            form.addRow(label, w)
        self.form = form
        side.addLayout(form)
        side.addWidget(QLabel(f"<b>Coax {COAX_CM} cm</b>"))
        self.coax = QButtonGroup(self)
        for i, label in enumerate(COAX):
            rb = QRadioButton(label)
            rb.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            self.coax.addButton(rb, i)
            side.addWidget(rb)
        self.coax.button(0).setChecked(True)
        self.coax.idToggled.connect(lambda i, on: on and self._hookup())
        self.hookup = QLabel()
        self.hookup.setStyleSheet("font-family: monospace; color: #c90")
        side.addWidget(self.hookup)

        side.addSpacing(12)
        self.scale = QComboBox()
        self.scale.addItems(["1x", "1.5x", "2x", "2.5x", "3x"])
        if self.scale.findText(f"{scale:g}x") < 0:
            self.scale.addItem(f"{scale:g}x")
        self.scale.setCurrentText(f"{scale:g}x")
        self.scale.currentTextChanged.connect(self._scale)
        side.addWidget(QLabel("Zoom"))
        side.addWidget(self.scale)
        self.scaler = QComboBox()
        self.scaler.addItems(MODES)
        self.scaler.currentTextChanged.connect(self.screen.set_mode)
        side.addWidget(self.scaler)
        self.pause = QCheckBox("Pause")
        self.pause.toggled.connect(lambda on: setattr(self.sim, "paused", on))
        side.addWidget(self.pause)
        self.turbo = QCheckBox("Faster than real time")
        self.turbo.toggled.connect(lambda on: setattr(self.sim, "turbo", on))
        side.addWidget(self.turbo)
        self.reverse = QCheckBox("Reverse wheel")
        side.addWidget(self.reverse)
        shot = QPushButton("Screenshot ...")
        shot.clicked.connect(self._screenshot)
        side.addWidget(shot)
        for w in (self.port0, self.between, *(f[1] for f in self.fields.values()), self.scale, self.scaler, self.pause, self.turbo, self.reverse, shot):
            w.setFocusPolicy(Qt.FocusPolicy.ClickFocus)
        side.addStretch(1)
        help_ = QLabel("Touch: left button\nJog: wheel, Up/Down\nPush: middle button,\nEnter or Space\n(hold for long)")
        help_.setStyleSheet("color: gray")
        side.addWidget(help_)

        row = QHBoxLayout()
        row.addWidget(self.screen)
        row.addLayout(side)
        central = QWidget()
        central.setLayout(row)
        self.setCentralWidget(central)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

        self._hookup()      # the model starts with its own defaults: send ours
        QApplication.instance().installEventFilter(self)    # the wheel is the jog anywhere in the window
        self.sim.frame.connect(self.screen.show_frame)
        self.sim.status.connect(self.statusBar().showMessage)
        self.sim.failed.connect(lambda m: self.statusBar().showMessage("stopped: " + m))
        self.sim.start()

    # ---- jog ----
    def eventFilter(self, obj, ev):
        if ev.type() == QEvent.Type.Wheel and isinstance(obj, QWidget) and obj.window() is self:
            dy = ev.angleDelta().y()
            if self.reverse.isChecked():
                dy = -dy
            self.wheel += dy
            while abs(self.wheel) >= 120:       # one notch, or a touchpad's worth of small moves
                self.lever(self.wheel > 0)
                self.wheel -= 120 if self.wheel > 0 else -120
            return True                         # never to the lists: they would change the parts
        return super().eventFilter(obj, ev)

    def lever(self, up):
        pin = PIN_UP if up else PIN_DOWN
        self.sim.send(("cmd", f"gpioPortA OnGPIO {pin} true"), ("run", JOG_HOLD),
                      ("cmd", f"gpioPortA OnGPIO {pin} false"), ("run", JOG_GAP))

    def push(self, down):
        if down == self.pushed:
            return
        self.pushed = down
        if down:
            self.sim.send(("cmd", f"gpioPortA OnGPIO {PIN_PUSH} true"), ("run", MIN_HOLD))
        else:
            self.sim.send(("cmd", f"gpioPortA OnGPIO {PIN_PUSH} false"))

    def keyPressEvent(self, ev: QKeyEvent):
        k = ev.key()
        if k == Qt.Key.Key_Up:
            self.lever(True)
        elif k == Qt.Key.Key_Down:
            self.lever(False)
        elif k in (Qt.Key.Key_Return, Qt.Key.Key_Enter, Qt.Key.Key_Space) and not ev.isAutoRepeat():
            self.push(True)
        else:
            super().keyPressEvent(ev)

    def keyReleaseEvent(self, ev: QKeyEvent):
        if ev.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter, Qt.Key.Key_Space) and not ev.isAutoRepeat():
            self.push(False)
        else:
            super().keyReleaseEvent(ev)

    # ---- the rest ----
    def _part(self, combo, table):
        text = combo.currentText().strip()
        return text, table.get(text, text)

    def _between(self):
        """What is between the ports: (the model's string, a short description, its pad loss)."""
        kind = self.between.currentText()
        v = {k: w.value() for k, (_, w) in self.fields.items()}
        mhz = lambda x: f"{x:g} MHz"
        nth = f"order {v['order']}"
        loss = v["loss"] if kind in ("Low pass", "High pass", "Band pass") else 0
        extra = f", {loss:g} dB loss" if loss else ""
        if kind == "Coax (thru)":
            return "coax", f"coax {COAX_CM} cm", 0
        if kind == "Attenuator":
            return f"atten {v['atten']}", f"{v['atten']:g} dB attenuator", 0
        if kind == "Low pass":
            return f"lpf {v['freq'] * 1e6:.0f} {v['order']}", f"low pass {mhz(v['freq'])}, {nth}{extra}", loss
        if kind == "High pass":
            return f"hpf {v['freq'] * 1e6:.0f} {v['order']}", f"high pass {mhz(v['freq'])}, {nth}{extra}", loss
        if kind == "Band pass":
            return (f"bpf {v['freq'] * 1e6:.0f} {v['bw'] * 1e6:.0f} {v['order']}",
                    f"band pass {mhz(v['freq'])}\n  width {mhz(v['bw'])}, {nth}{extra}", loss)
        return "none", "", 0

    def _hookup(self, *_):
        """Send what is on the ports to the model, and show it."""
        p0_label, p0 = self._part(self.port0, PORT0)
        coax = COAX[self.coax.checkedButton().text()]
        between, between_text, loss = self._between()
        kind = self.between.currentText()
        for key, (_, w) in self.fields.items():
            show = key in BETWEEN_FIELDS.get(kind, ())
            w.setVisible(show)
            self.form.labelForField(w).setVisible(show)
        for name, value in (("Port0", p0), ("Port1", "none"), ("Coax", coax), ("Between", between)):
            if value and '"' not in value:
                self.sim.send(("cmd", f'i2c1.codec {name} "{value}"'))
        self.sim.send(("cmd", f"i2c1.codec BetweenLoss {loss}"))
        self.sim.send(("cmd", f"i2c1.codec CoaxLength {COAX_CM / 100}"))
        two_port = between != "none"
        self.port0.setEnabled(not two_port)
        cable = f"=={COAX_CM}cm=="
        c1 = cable if coax == "port0" else "--"
        c2 = cable if coax == "port1" else "--"
        if two_port:
            text = f"PORT 1 {c1} {between_text} {c2} PORT 2"
            if "\n" in between_text or len(text) > 34:
                text = f"PORT 1 {c1}\n  {between_text}\n{c2} PORT 2"
        else:
            text = f"PORT 1 {c1} {p0_label}\nPORT 2 {c2} nothing"
        self.hookup.setText(text)

    def _scale(self, text):
        self.screen.set_scale(float(text.rstrip("x")))
        self.adjustSize()

    def _screenshot(self):
        path, _ = QFileDialog.getSaveFileName(self, "Screenshot", os.path.join(SIM, "out", "screen.png"), "PNG (*.png)")
        if path:
            self.sim.send(("screenshot", path))

    def closeEvent(self, ev):
        self.sim.stop()
        super().closeEvent(ev)


def main():
    global ROOT, SIM, VIEW_ROTATION, SCREEN_W, SCREEN_H
    ap = argparse.ArgumentParser(description="The NanoVNA-H4 in Renode, with screen, jog, touch and parts on its ports")
    ap.add_argument("--renode-dir", default=ROOT,
                    help="Renode checkout with nanovna-h4/ (default: $RENODE_DIR, ../renode or ../GrimoireVNA/third_party/renode)")
    ap.add_argument("--elf", help="firmware ELF (default: GrimoireVNA's firmware/build/grimoire.elf, when the "
                                  "Renode checkout is its submodule)")
    ap.add_argument("--landscape", action="store_true", help="landscape firmware (NanoVNA-D and most others)")
    ap.add_argument("--scale", type=float, default=1.5)
    args = ap.parse_args()
    ROOT = os.path.abspath(args.renode_dir)
    SIM = os.path.join(ROOT, "nanovna-h4")
    if args.landscape:
        VIEW_ROTATION = 0
        SCREEN_W, SCREEN_H = SCREEN_H, SCREEN_W
    args.elf = args.elf or os.path.normpath(os.path.join(ROOT, "..", "..", "firmware", "build", "grimoire.elf"))
    renode = os.path.join(ROOT, "renode")
    for path, what in ((os.path.join(SIM, "scripts", "h4.resc"), "NanoVNA-H4 simulation (--renode-dir: Elwimen/renode, branch nanovna-h4)"),
                       (os.path.join(ROOT, "output"), "Renode build (./build.sh in the Renode checkout)"),
                       (args.elf, "firmware (--elf)")):
        if not os.path.exists(path):
            sys.exit(f"missing {what}: {path}")
    app = QApplication(sys.argv)
    win = Window(renode, os.path.abspath(args.elf), args.scale)
    win.show()
    # Ctrl+C or a kill closes the window too, so Renode is stopped with it
    signal.signal(signal.SIGINT, lambda *_: win.close())
    signal.signal(signal.SIGTERM, lambda *_: win.close())
    tick = QTimer()
    tick.timeout.connect(lambda: None)      # lets Python run its signal handlers while Qt waits
    tick.start(200)
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
