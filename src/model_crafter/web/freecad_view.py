"""model-crafter's part inside FreeCAD (the page's FreeCAD view): runs in FreeCAD's own Python, as mc_view
(in the browser, or on this machine: freecad_boot.py).

    again(path)           this STEP when it is open already (the page was loaded again) -> as open; or what else is open, with how many changes
    open(path)            the STEP as a document, repeated parts kept as links -> every part: its place in the tree, box and volume
    tick()                what is selected, and a number that goes up with every change
    select, show, fit     the selection and the shown parts, from the page
    edit(key, every)      a part made editable where it is: a Body on its shape (sketch, pocket, fillet... work on it), its original hidden
    changes(write)        what differs from the robot: changed, moved, gone, new; write: a STEP a changed or new part
    settle()              what is there now is what the robot has
    pose_on, pose, pose_off   the links moved as the joints say, and put back exactly

A part is named by its place in the tree, "Root.Group.Part." (as FreeCAD's selection names it); a solid made here by "Name.".
"""
import json
import os
import sys

import FreeCAD as App
import FreeCADGui as Gui
import Part

DIR = "/tmp/mc"
V = {"doc": "", "top": [], "rev": 0, "mute": 0, "base": {}, "keys": [], "prints": {}, "shapes": {}, "pose": None, "hidden": set()}
ONE = App.Placement()


def _doc():
    d = App.listDocuments().get(V["doc"])
    if d is None:
        raise RuntimeError("the robot's document was closed")
    return d


class _Watch:
    def slotChangedObject(self, o, prop=None):
        if not V["mute"] and prop not in ("Visibility", "VisibilityList", "Label") and o.Document.Name == V["doc"]:
            V["rev"] += 1

    def _any(self, o):
        if o.Document is None or o.Document.Name == V["doc"]:
            V["rev"] += 1

    slotCreatedObject = _any
    slotDeletedObject = _any


# ---------------------------------------------------------------- the parts
def _kids(o):
    k = o.getLinkedObject(True)
    if k.isDerivedFrom("App::Part"):
        return k.Group
    return getattr(k, "ElementList", None) or None


def _walk():
    """-> [(key, the objects on the way to it, its shape in the world)] of the robot's parts."""
    d, out = _doc(), []

    def go(root, o, sub, way):
        kids = _kids(o)
        if kids:
            for x in kids:
                go(root, x, f"{sub}{x.Name}.", [*way, x])
        elif o.getLinkedObject(True).isDerivedFrom("Part::Feature"):
            s = Part.getShape(root, sub, needSubElement=False)
            if not s.isNull() and s.Solids:
                out.append((f"{root.Name}.{sub}", way, s))

    for name in V["top"]:
        r = d.getObject(name)
        if r is not None:
            go(r, r, "", [r])
    return out


def _world(o):   # a shape made here, in the world
    s = Part.Shape(o.Shape)
    if s.isNull():
        raise RuntimeError(f"{o.Label} has no shape: a step of it failed (red in the tree)")
    try:
        s.Placement = o.getGlobalPlacement().multiply(o.Placement.inverse()).multiply(s.Placement)
    except AttributeError:
        pass
    return s


def _main(o):   # the shape a Part command works on (its result stands in for it)
    for n in ("Base", "Source"):
        v = getattr(o, n, None)
        v = v[0] if isinstance(v, tuple) and v else v
        if isinstance(v, App.DocumentObject):
            return v
    s = getattr(o, "Shapes", None)
    return s[0] if s else None


def _own(o):   # a shape of its own (a link answers for what it links to, also when asked what it is)
    return not o.TypeId.startswith("App::Link") and o.isDerivedFrom("Part::Feature")


def _bodies():   # the parts being edited
    return [b for b in _doc().Objects if _own(b) and hasattr(b, "mc_of")]


def _stands():   # {key: the link that shows an edited part at another of its places}
    return {o.mc_key: o for o in _doc().Objects if o.TypeId == "App::Link" and hasattr(o, "mc_key")}


def _final(b):
    for _ in range(200):
        nxt = next((o for o in b.InList if _own(o) and _main(o) is b), None)
        if nxt is None:
            return b
        b = nxt
    return b


def _edits():
    """{key: (the edited shape's object, the part's place when the edit began)}"""
    out = {}
    for b in _bodies():
        f = _final(b)
        for k in json.loads(b.mc_of):
            out[k] = (f, b.mc_at)
    return out


def _made(seen):
    """Solids made here that are no part's edit."""
    ours = {o.Name for b in _bodies() for o in (b, _final(b))} | {o.Name for o in _stands().values()}
    for o in _doc().Objects:
        if o.Name in seen or o.Name in ours or (_own(o) and hasattr(o, "mc_no")) or o.isDerivedFrom("Part::Part2DObject"):
            continue
        if not (_own(o) or o.TypeId == "App::Link"):
            continue
        if any(_own(i) or i.TypeId == "App::LinkGroup" for i in o.InList) or not (o.Visibility or f"{o.Name}." in V["base"]):
            continue
        s = _world(o) if _own(o) else Part.getShape(o, "", needSubElement=False)
        if not s.isNull() and s.Solids:
            yield f"{o.Name}.", o, s


def _label(o):
    return o.getLinkedObject(True).Label


def _now():
    """{key: {name, W: its place, s: its shape in the world, l: the shape in its own frame, h: what tells shapes apart}}"""
    E, out, seen = _edits(), {}, set()
    for key, way, s in _walk():
        seen |= {o.Name for o in way} | {o.getLinkedObject(True).Name for o in way}
        W = s.Placement
        if key in E:
            f, at = E[key]
            g = _world(f)
            g.Placement = W.multiply(at.inverse()).multiply(g.Placement)
            s = g
        out[key] = _item(_label(way[-1]), W, s, E[key][0].Name if key in E else way[-1].getLinkedObject(True).Name)
    for key, o, s in _made(seen):
        out[key] = _item(o.Label, s.Placement, s, o.getLinkedObject(True).Name)
    V["keys"] = list(out)
    return out


def _item(name, W, s, of):
    loc = Part.Shape(s)
    loc.Placement = W.inverse().multiply(s.Placement)
    p = loc.Placement
    return {"name": name, "W": W, "s": s, "l": loc, "h": (of, _nth(of, s), *(round(v, 6) + 0.0 for v in (*p.Base, *p.Rotation.toMatrix().A)))}


def _nth(of, s):   # which of the shapes an object has had: the same one, wherever it is placed (its hash changes with the place)
    had = V["shapes"].setdefault(of, [])
    for i, q in enumerate(had):
        if q.isPartner(s):
            return i
    had.append(s)
    return len(had) - 1


def _print(x):   # a shape in a few numbers (kept, with the shape: its number is not given to another one)
    if x["h"] not in V["prints"]:
        s, so = x["l"], x["l"].Solids
        vol = sum(q.Volume for q in so)
        c = sum((q.CenterOfMass * q.Volume for q in so), App.Vector()) * (1 / vol if vol else 1)
        V["prints"][x["h"]] = (s, (vol, s.Area, len(so), *c, sum(sum(q.MatrixOfInertia.A[i] for i in (0, 5, 10)) for q in so)))
    return V["prints"][x["h"]][1]


def _same(a, b):
    if a["h"] == b["h"]:
        return True
    p, q = _print(a), _print(b)
    return p[2] == q[2] and all(abs(p[i] - q[i]) <= 1e-7 * max(1.0, abs(p[i])) for i in (0, 1, 6)) and all(abs(p[i] - q[i]) < 1e-4 for i in (3, 4, 5))


def _moved(A, B):
    return (A.Base - B.Base).Length > 1e-4 or any(abs(x - y) > 1e-7 for x, y in zip(A.Rotation.toMatrix().A, B.Rotation.toMatrix().A))


def _tell(now):
    vol, out = {}, []
    for key, x in now.items():
        if x["h"] not in vol:
            vol[x["h"]] = sum(q.Volume for q in x["s"].Solids)
        b = x["s"].BoundBox
        out.append({"name": x["name"], "path": key.strip(".").split("."), "bbox": [b.XMin, b.YMin, b.ZMin, b.XMax, b.YMax, b.ZMax], "volume_mm3": vol[x["h"]]})
    return out


# ---------------------------------------------------------------- opened
def again(path):
    d = App.listDocuments().get(V["doc"])
    if d is None or not V["base"]:
        return {}
    if V["pose"]:
        pose_off()
    if V.get("path") != path:
        return {"other": os.path.basename(V.get("path") or ""), "changes": len(changes())}
    return {"parts": _tell(V["base"])}


def open(path):
    import time

    import ImportGui
    t = [time.time()]

    try:   # (FreeCAD's page writes every document whole after each edit: seconds for a robot. Here the robot's STEP is what is saved)
        App._fcweb_saver.save = lambda force=False: None
    except AttributeError:
        pass
    _look()
    if V["doc"] in App.listDocuments():
        App.closeDocument(V["doc"])
    d = App.newDocument("Robot")
    V.update(doc=d.Name, path=path, pose=None, prints={}, shapes={}, hidden=set())
    ImportGui.insert(name=path, docName=d.Name, merge=False, useLinkGroup=True)
    if sys.platform == "emscripten" and os.path.dirname(path) == "/tmp/mc":   # (the browser's copy in its memory; on this machine it is the robot's own file)
        os.remove(path)
    t.append(time.time())
    d.clearUndos()
    V["top"] = [r.Name for r in d.RootObjects]
    if not V.get("watch"):
        V["watch"] = _Watch()
        App.addDocumentObserver(V["watch"])
    Gui.activateWorkbench("PartDesignWorkbench")
    v = Gui.getDocument(d.Name).ActiveView
    v.viewIsometric()
    v.fitAll()
    Gui.Selection.clearSelection()
    t.append(time.time())
    now = V["base"] = _now()
    out = _tell(now)
    t.append(time.time())
    V["took"] = [round(b - a, 1) for a, b in zip(t, t[1:])]   # reading, drawing, measuring
    return out


def _settings(path):   # a preference pack's values, group by group (FreeCAD 1.1 refuses to insert the file at the root: "Empty group name")
    import xml.etree.ElementTree as ET

    kinds = {"FCText": ("SetString", str), "FCInt": ("SetInt", int), "FCUInt": ("SetUnsigned", int), "FCFloat": ("SetFloat", float), "FCBool": ("SetBool", lambda x: x == "1")}

    def walk(el, at):
        for q in el:
            tag = q.tag.rsplit("}", 1)[-1]
            if tag == "FCParamGroup":
                walk(q, at + [q.get("Name")])
            elif tag in kinds and at:
                put, kind = kinds[tag]
                getattr(App.ParamGet("User parameter:" + "/".join(at)), put)(q.get("Name"), kind((q.text or "") if tag == "FCText" else q.get("Value")))
    for root in ET.parse(path).getroot():   # (the group "Root")
        walk(root, [])


def _look():   # FreeCAD's own dark theme, the 3D view as model-crafter's
    P = "User parameter:BaseApp/Preferences/"
    m, v = App.ParamGet(P + "MainWindow"), App.ParamGet(P + "View")
    if m.GetString("Theme") != "FreeCAD Dark":
        _settings(App.getResourceDir() + "Gui/PreferencePacks/FreeCAD Dark/FreeCAD Dark.cfg")
        sheet = m.GetString("StyleSheet")
        m.SetString("StyleSheet", "")
        m.SetString("StyleSheet", sheet)
    App.ParamGet("User parameter:BaseApp/Preferences/Document").SetBool("DuplicateLabels", True)   # (or equal parts are renamed: KM3-7, KM3-8...)
    over = App.ParamGet("User parameter:BaseApp/MainWindow/DockWindows/OverlayRight")
    if "Tasks" in over.GetString("Widgets"):   # (the Tasks panel lies over the model: put beside the tree)
        from PySide6 import QtCore, QtWidgets

        w = Gui.getMainWindow()
        dock = {q.objectName(): q for q in w.findChildren(QtWidgets.QDockWidget)}
        if "Tasks" in dock and "Model" in dock:
            dock["Tasks"].setFocus()
            over.SetString("Widgets", "")
            w.addDockWidget(QtCore.Qt.LeftDockWidgetArea, dock["Tasks"])
            w.tabifyDockWidget(dock["Model"], dock["Tasks"])
            dock["Tasks"].show()
            dock["Model"].raise_()
    v.SetBool("Simple", True)
    v.SetBool("Gradient", False)
    v.SetUnsigned("BackgroundColor", 0x2E3440FF)


def check(code):   # (for the tests: Python in FreeCAD, its `res`; only this page can send it, and FreeCAD has a Python console anyway)
    env = {"App": App, "Gui": Gui, "Part": Part, "V": V}
    exec(code, env)  # noqa: S102
    return env.get("res")


def tick():
    d = App.listDocuments().get(V["doc"])
    if d is None:
        return {"closed": True}
    sel = set()
    E = None
    for x in Gui.Selection.getSelectionEx("", 0):
        if x.Object.Document.Name != V["doc"]:
            continue
        for sub in x.SubElementNames or [""]:
            full = f"{x.Object.Name}.{sub}"
            at = full[:full.rfind(".") + 1]
            hit = [k for k in V["keys"] if k.startswith(at)]
            if not hit and x.Object.Name not in V["top"]:   # (an edited part: its Body, or what was made of it)
                if x.Object.TypeId == "App::Link" and hasattr(x.Object, "mc_key"):
                    hit = [x.Object.mc_key]
                else:
                    E = E if E is not None else {f.Name: k for k, (f, _at) in reversed(list(_edits().items()))}
                    hit = [E[x.Object.Name]] if x.Object.Name in E else []
            sel |= set(hit)
    act = App.ActiveDocument
    return {"rev": V["rev"], "sel": sorted(sel), "busy": bool(Gui.Control.activeDialog()), "other": act is not None and act.Name != d.Name}


# ---------------------------------------------------------------- from the page
def select(keys):
    E, ways = _edits(), {k: way for k, way, _s in _walk()}
    want, under = set(keys), {}
    for k, way in ways.items():
        for i in range(len(way)):
            under.setdefault(".".join(o.Name for o in way[:i + 1]) + ".", []).append(k)
    Gui.Selection.clearSelection()
    done = set()
    for k in keys:
        if k in done:
            continue
        at = k
        if k in E:
            f = E[k][0]
            o = f if k == _first(f, E) else _stands().get(k, f)
            at = f"{o.Name}."
        else:   # (all of a group: the group, once)
            for i in range(1, len(ways.get(k, ()))):
                g = ".".join(o.Name for o in ways[k][:i]) + "."
                if all(q in want and q not in E for q in under[g]):
                    at = g
                    done |= set(under[g])
                    break
        root, _, sub = at.partition(".")
        Gui.Selection.addSelection(V["doc"], root, sub)
    return tick()["sel"]


def _seen(way, on):   # a part of the STEP shown or not (a link group keeps its own list of what it shows)
    o = way[-1]
    if o.Visibility != on:
        o.Visibility = on
    g = way[-2].getLinkedObject(True) if len(way) > 1 else None
    if g is not None and g.TypeId == "App::LinkGroup" and g.isElementVisible(o.Name) != int(on):
        g.setElementVisible(o.Name, on)


def _first(f, E):
    return next(k for k, v in E.items() if v[0] is f)


def show(keys):   # None: all
    E = _edits()
    want = None if keys is None else set(keys)
    stand = _stands()
    for key, way, _s in _walk():
        on = want is None or key in want
        if key in E:
            f = E[key][0]
            o = f if key == _first(f, E) else stand.get(key)
            _seen(way, False)
            if o is not None and o.Visibility != on:
                o.Visibility = on
        else:
            _seen(way, on)
    return True


def fit():
    Gui.SendMsgToActiveView("ViewSelection" if Gui.Selection.getSelectionEx("", 0) else "ViewFit")
    return True


def copies(key):   # the placements of the same shape
    now = {k: (way[-1].getLinkedObject(True).Name) for k, way, _s in _walk()}
    return [k for k, n in now.items() if n == now.get(key)]


def edit(key, every=False):
    d, E = _doc(), _edits()
    if Gui.Control.activeDialog():
        raise RuntimeError("a task is open in FreeCAD (left or right panel): finish it first")
    if key in E:
        b = next(b for b in _bodies() if key in json.loads(b.mc_of))
    else:
        at = {k: (way, s) for k, way, s in _walk()}
        if key not in at:
            raise RuntimeError("this solid was made here: edit it as it is")
        way, s = at[key]
        keys = [key] + [k for k in copies(key) if every and k != key and k not in E]
        name = _label(way[-1])
        d.openTransaction(f"Edit {name}")
        try:
            src = d.addObject("Part::Feature", "Start")
            src.Shape = s
            src.Label = f"{name} (as it was)"
            b = d.addObject("PartDesign::Body", "Edit")
            b.Label = f"{name} (edited)"
            b.BaseFeature = src
            b.Placement = s.Placement   # (the Body takes the shape in its own frame)
            for o in (src, b):
                o.addProperty("App::PropertyBool", "mc_no", "model-crafter", "", 0, True, True)
            b.addProperty("App::PropertyString", "mc_of", "model-crafter", "the robot's parts this is the shape of", 0, True, True)
            b.addProperty("App::PropertyPlacement", "mc_at", "model-crafter", "", 0, True, True)
            b.mc_of, b.mc_at = json.dumps(keys), s.Placement
            src.Visibility = False
            _seen(way, False)
            for k in keys[1:]:   # (the other places of the same part show it too)
                w, t = at[k]
                L = d.addObject("App::Link", "Copy")
                L.LinkedObject = b
                L.LinkTransform = False
                L.Placement = t.Placement
                L.addProperty("App::PropertyString", "mc_key", "model-crafter", "", 0, True, True)
                L.mc_key = k
                L.Label = f"{name} (the same)"
                _seen(w, False)
            d.recompute()
            a, c = s.BoundBox, b.Shape.BoundBox
            if b.Shape.isNull() or abs(b.Shape.Volume - s.Volume) > 1e-6 * max(1.0, s.Volume) or (a.Center - c.Center).Length > 0.01 + 1e-3 * a.DiagonalLength:
                raise RuntimeError(f"{name} did not become editable as it is")
        except Exception:
            d.abortTransaction()
            raise
        d.commitTransaction()
    if Gui.activeWorkbench().name() != "PartDesignWorkbench":
        Gui.activateWorkbench("PartDesignWorkbench")
    App.setActiveDocument(d.Name)
    Gui.getDocument(d.Name).ActiveView.setActiveObject("pdbody", b)
    Gui.Selection.clearSelection()
    Gui.Selection.addSelection(d.Name, b.Name)
    Gui.SendMsgToActiveView("ViewSelection")
    return len(json.loads(b.mc_of))


def _back():   # a part whose edit was undone or deleted is seen again
    E = _edits()
    was = V["hidden"]
    V["hidden"] = set(E)
    if was - set(E):
        for key, way, _s in _walk():
            if key in was and key not in E:
                _seen(way, True)


# ---------------------------------------------------------------- what changed
def changes(write=False):
    if write and Gui.Control.activeDialog():
        raise RuntimeError("a task is open in FreeCAD (a sketch, a pocket): finish it first")
    if write:
        _doc().recompute()
    _back()
    base, now, out = V["base"], _now(), []
    for key, b in base.items():
        n = now.get(key)
        if n is None:
            out.append({"what": "gone", "key": key, "name": b["name"]})
        elif not _same(b, n):
            out.append({"what": "changed", "key": key, "name": n["name"]})
        elif _moved(b["W"], n["W"]):
            out.append({"what": "moved", "key": key, "name": n["name"], "matrix": [list(r) for r in _rows(n["W"].multiply(b["W"].inverse()))]})
    out += [{"what": "new", "key": k, "name": n["name"]} for k, n in now.items() if k not in base]
    if write:
        os.makedirs(DIR, exist_ok=True)
        for i, c in enumerate(x for x in out if x["what"] in ("changed", "new")):
            s = now[c["key"]]["s"]
            if not s.isValid():
                raise RuntimeError(f"{c['name']}: FreeCAD finds its shape faulty (Part → Check Geometry tells where)")
            c["file"] = f"{DIR}/part-{i}.step"
            s.exportStep(c["file"])
            if c["what"] == "new":
                c.update(next(t for t in _tell({c["key"]: now[c["key"]]})))
        V["next"] = now
    return out


def _rows(p):
    a = p.toMatrix().A
    return a[0:4], a[4:8], a[8:12]


def settle(path=None):   # the robot has what was written (path: its new version) -> its parts, to be found again in the new version
    V["base"] = V.pop("next", None) or _now()
    V["path"] = path or V.get("path")
    return _tell(V["base"])


# ---------------------------------------------------------------- the joints moved
def pose_on(groups):
    """groups: {link: [keys]}. Each link's objects to move: the biggest groups that hold nothing else."""
    E = _edits()
    of = {k: g for g, ks in groups.items() for k in ks}
    stand = _stands()
    ways = [(k, way, s) for k, way, s in _walk()]
    holds, places = {}, {}
    for k, way, _s in ways:
        p = ""
        for o in way:
            p += o.Name + "."
            holds.setdefault(o.Name, set()).add(of.get(k) if k not in E else None)
            places.setdefault(o.Name, set()).add(p)
    move = {}
    for k, way, s in ways:
        g = of.get(k)
        if g is None:
            continue
        if k in E:
            f = E[k][0]
            o = f if k == _first(f, E) else stand.get(k)
            if o is not None:
                move[o.Name] = (g, o, ONE, App.Placement(o.Placement))
            continue
        for i, o in enumerate(way):
            if holds[o.Name] == {g} and len(places[o.Name]) == 1:
                if o.Name not in move:
                    # what is above it, from the part's place in the world and the places from here down to it
                    down = ONE
                    for q in way[i:]:
                        down = down.multiply(q.Placement)
                    move[o.Name] = (g, o, s.Placement.multiply(down.inverse()), App.Placement(o.Placement))
                break
    V["pose"] = list(move.values())
    return len(V["pose"])


def pose(at):
    """at: {link: 16 numbers, by rows (mm): its move from as built}"""
    T = {g: App.Placement(App.Matrix(*m)) for g, m in at.items()}
    V["mute"] += 1
    try:
        for g, o, up, was in V["pose"] or []:
            if g in T:
                o.Placement = up.inverse().multiply(T[g]).multiply(up).multiply(was)
    finally:
        V["mute"] -= 1
    Gui.updateGui()
    return True


def pose_off():
    V["mute"] += 1
    try:
        for _g, o, _up, was in V["pose"] or []:
            o.Placement = was
    finally:
        V["mute"] -= 1
        V["pose"] = None
    _doc().recompute()
    return True
