"""Run by FreeCAD when it starts for model-crafter's page (freecad_native.py): the page's requests answered in its own Python.

One request a connection on the Unix socket $MC_DIR/python: {"fn", "args"} and a newline -> {"ok", "value"} or {"ok", "error"}.
Its screen has no window manager: the main window fills it, a dialog is put in its middle and kept in front.
"""
import importlib.util
import json
import os
import sys
import traceback

import FreeCAD as App
import FreeCADGui as Gui
from PySide6 import QtCore, QtNetwork, QtWidgets

DIR = os.environ["MC_DIR"]
_spec = importlib.util.spec_from_file_location("mc_view", os.environ["MC_VIEW"])
view = importlib.util.module_from_spec(_spec)
sys.modules["mc_view"] = view
_spec.loader.exec_module(view)
view.DIR = DIR


class Desk(QtCore.QObject):
    def __init__(self, win):
        super().__init__(win)
        self.win = win
        app = QtWidgets.QApplication.instance()
        app.primaryScreen().geometryChanged.connect(self.fill)
        app.installEventFilter(self)
        self.fill()

    def fill(self, *_):
        g = QtWidgets.QApplication.primaryScreen().geometry()
        self.win.showNormal()
        self.win.setGeometry(g)
        self.win.activateWindow()

    def eventFilter(self, o, e):
        t = e.type()
        if t == QtCore.QEvent.Show and isinstance(o, QtWidgets.QDialog) and o.isWindow():
            QtCore.QTimer.singleShot(0, lambda: self.front(o, True))
        elif t == QtCore.QEvent.WindowActivate and o is self.win:
            for d in QtWidgets.QApplication.topLevelWidgets():
                if isinstance(d, QtWidgets.QDialog) and d.isVisible():
                    QtCore.QTimer.singleShot(0, lambda d=d: self.front(d))
        return False

    def front(self, d, middle=False):
        try:
            if not d.isVisible():
                return
            if middle:
                g, r = self.win.geometry(), d.frameGeometry()
                d.move(max(0, g.center().x() - r.width() // 2), max(0, g.center().y() - r.height() // 2))
            d.raise_()
            if d.isModal():
                d.activateWindow()
        except RuntimeError:   # (gone already)
            pass


class Door(QtCore.QObject):
    def __init__(self, parent):
        super().__init__(parent)
        self.had, self.busy, self.line = {}, False, []
        self.srv = QtNetwork.QLocalServer(self)
        self.srv.setSocketOptions(QtNetwork.QLocalServer.UserAccessOption)
        self.srv.newConnection.connect(self.come)
        if not self.srv.listen(os.path.join(DIR, "python")):
            raise RuntimeError(self.srv.errorString())

    def come(self):
        while (s := self.srv.nextPendingConnection()) is not None:
            self.had[s] = b""
            s.readyRead.connect(lambda s=s: self.read(s))
            s.disconnected.connect(lambda s=s: (self.had.pop(s, None), s.deleteLater()))
            self.read(s)

    def read(self, s):
        if s not in self.had:
            return
        self.had[s] += bytes(s.readAll())
        if self.had[s].endswith(b"\n"):
            self.line.append((s, self.had[s]))
            self.had[s] = b""
            if not self.busy:   # (FreeCAD handles events while it works: the next one waits for its turn)
                self.work()

    def work(self):
        self.busy = True
        try:
            while self.line:
                s, m = self.line.pop(0)
                try:
                    d = json.loads(m)
                    fn = getattr(view, d["fn"], None)
                    if d["fn"].startswith("_") or getattr(fn, "__module__", "") != "mc_view":
                        raise RuntimeError("unknown request")
                    r = {"ok": True, "value": fn(**d["args"])}
                except Exception as e:  # noqa: BLE001
                    traceback.print_exc()
                    r = {"ok": False, "error": str(e) or type(e).__name__}
                if s in self.had:
                    s.write(json.dumps(r).encode() + b"\n")
                    s.flush()
        finally:
            self.busy = False


def _begin():
    App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("UseVBO", True)   # (much faster on a graphics card; for views opened from now on)
    w = Gui.getMainWindow()
    w._mc = (Desk(w), Door(w))


QtCore.QTimer.singleShot(0, _begin)
