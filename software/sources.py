"""
sources.py — pose sources (backends) for the Lighthouse survey.

A "source" hides where the poses come from and exposes three logical roles:
  "A"        : Lighthouse base station A
  "B"        : Lighthouse base station B
  "tracker"  : the reference Vive Tracker mounted at a known testbed pose

Each role resolves to one device, and the source can return that device's
pose as a 4x4 (device -> source-world) matrix. The geometry that turns these
into testbed coordinates lives in core (backend-agnostic).

Backends
--------
  openvr     : SteamVR via pyopenvr/triad_openvr. Proven, but needs Steam running
               and (headset-less) the null-HMD driver.
  libsurvive : pysurvive. No Steam, no driver, headless. Reads the dongle/tracker
               over USB directly. Needs an initial calibration pass.

NOTE: the openvr backend is exercised by the existing tooling; the libsurvive
backend is written to the documented pysurvive Simple API but has NOT yet been
run against hardware here. The two most likely things to adjust on first run are
flagged with [VERIFY] comments: object naming (lighthouse vs tracker) and the
context pump model.
"""
import time

import core as sl

ROLES = ("A", "B", "tracker")


class _BaseSource:
    """Common helpers; subclasses set self._map (role -> backend handle/name)."""

    def label(self, role):
        """Human id of the device bound to a role (serial or libsurvive name)."""
        raise NotImplementedError

    def snapshot(self):
        """Backend-opaque 'read all current poses' token, or None."""
        return None

    def get_T(self, role, snap=None):
        """4x4 device->world pose for a role, or None if missing/invalid."""
        raise NotImplementedError

    def list_objects(self):
        """[(name, info)] of everything the backend sees (for discover.py)."""
        raise NotImplementedError

    def sample_T(self, role, num_samples, rate_hz):
        """Average up to num_samples valid poses for a role (static survey)."""
        interval = 1.0 / rate_hz
        Ts = []
        for _ in range(num_samples):
            t0 = time.time()
            T = self.get_T(role, self.snapshot())
            if T is not None:
                Ts.append(T)
            dt = interval - (time.time() - t0)
            if dt > 0:
                time.sleep(dt)
        return sl.average_T(Ts) if Ts else None


# --------------------------------------------------------------------------- #
# SteamVR / OpenVR
# --------------------------------------------------------------------------- #
class OpenVRSource(_BaseSource):
    def __init__(self, cfg):
        try:
            import triad_openvr
        except ImportError as exc:
            raise ImportError(
                "The openvr backend needs triad_openvr.py, which is not shipped with this "
                "repository. Download it from https://github.com/TriadSemi/triad_openvr "
                "and place it next to sources.py."
            ) from exc
        self.v = triad_openvr.triad_openvr()
        self.dev = sl.Devices(self.v, cfg)   # reuse the resolver in core
        self._map = {"A": self.dev.A, "B": self.dev.B, "tracker": self.dev.T}

    def label(self, role):
        name = self._map.get(role)
        return self.dev.serial(name) if name else None

    def snapshot(self):
        return self.v.get_pose()

    def get_T(self, role, snap=None):
        name = self._map.get(role)
        return self.dev.get_T(name, snap) if name else None

    def list_objects(self):
        out = []
        for name, serial in self.dev.bases:
            mode = ""
            try:
                mode = self.v.devices[name].get_mode()
            except Exception:
                pass
            out.append((name, f"base station  serial={serial}  mode={mode}"))
        for name, serial in self.dev.trackers:
            out.append((name, f"tracker       serial={serial}"))
        return out


# --------------------------------------------------------------------------- #
# libsurvive / pysurvive
# --------------------------------------------------------------------------- #
def _is_lighthouse_name(name):
    # libsurvive names lighthouses "LH0", "LH1", ...; trackers are serials
    # like "LHR-XXXXXXXX" / "T20" (note the dash distinguishes from "LH0").
    n = str(name)
    return n[:2].upper() == "LH" and len(n) > 2 and n[2].isdigit()


def _load_testbed(path="viz_config.yaml"):
    """(origin_xy, size_xy) of the testbed, for reference-tracker auto-selection."""
    try:
        import yaml
        with open(path) as f:
            c = yaml.safe_load(f) or {}
        t = c.get("testbed", {})
        return list(t.get("origin", [0.0, 0.0])), list(t.get("size", [3.0, 3.0]))
    except Exception:
        return [0.0, 0.0], [3.0, 3.0]


class LibsurviveSource(_BaseSource):
    # role -> (which pool, fallback index, human label)
    _ROLE_SPEC = {
        "A": ("lh", 0, "base A"),
        "B": ("lh", 1, "base B"),
        "tracker": ("trk", 0, "tracker"),
    }

    def __init__(self, cfg):
        import pysurvive
        args = ["pysurvive"] + list(cfg.get("libsurvive_args", []))
        self.ctx = pysurvive.SimpleContext(args)
        self._want = {
            "A": cfg.get("base_A_name", ""),
            "B": cfg.get("base_B_name", ""),
            "tracker": cfg.get("tracker_name", ""),
        }
        self._map = {r: None for r in ROLES}
        self.objs = {}
        self._warned = set()
        self._mount = None if sl.mount_is_identity(cfg) else sl.mount_T(cfg)
        self._testbed = _load_testbed()
        # Object discovery in this pysurvive build is split: lighthouses surface
        # via ctx.Objects(), but trackers/controllers ONLY come through
        # NextUpdated(). So we ingest every object NextUpdated() returns AND merge
        # Objects(), or the tracker never registers. Pump up front to catch
        # devices already awake; snapshot() keeps doing this so a tracker that
        # wakes mid-run still binds instead of staying unavailable forever.
        for _ in range(300):
            if not self.ctx.Running():
                break
            self._ingest(self.ctx.NextUpdated())
        self._sync_static()
        self._resolve()

    @staticmethod
    def _name(obj):
        """libsurvive object name as str (Name() returns bytes)."""
        n = obj.Name()
        return n.decode() if isinstance(n, bytes) else n

    def _ingest(self, obj):
        """Cache an object returned by NextUpdated() (how trackers surface)."""
        if obj is not None:
            self.objs[self._name(obj)] = obj

    def _sync_static(self):
        """Merge static objects (lighthouses) that only appear in Objects()."""
        for o in self.ctx.Objects():
            self.objs.setdefault(self._name(o), o)

    def _world_T(self, name):
        """4x4 world pose of a named object, or None if missing/unsolved."""
        o = self.objs.get(name)
        if o is None:
            return None
        pose = o.Pose()
        p = pose[0] if isinstance(pose, (tuple, list)) else pose
        rot = [p.Rot[0], p.Rot[1], p.Rot[2], p.Rot[3]]
        if not any(rot):
            return None
        return sl.quat_pos_to_T(rot, [p.Pos[0], p.Pos[1], p.Pos[2]])

    def _pick_reference(self, trks):
        """Among candidate trackers, the reference is the one whose mount bridge
        lands the lighthouses NEAREST the testbed footprint (and above the floor).
        Resolves the unstable WM0/WM1 naming by geometry; None if undecidable."""
        lhs = [n for n in self.objs if _is_lighthouse_name(n)]
        if self._mount is None or not lhs:
            return None
        (ox, oy), (sx, sy) = self._testbed
        x0, y0, x1, y1 = ox, oy, ox + sx, oy + sy
        best, best_score = None, None
        for tname in trks:
            Tt = self._world_T(tname)
            if Tt is None:
                continue
            T_tb_W = self._mount @ sl.invert_T(Tt)
            score, n = 0.0, 0
            for lh in lhs:
                Tl = self._world_T(lh)
                if Tl is None:
                    continue
                b = T_tb_W @ Tl
                bx, by, bz = float(b[0, 3]), float(b[1, 3]), float(b[2, 3])
                dx = max(x0 - bx, 0.0, bx - x1)
                dy = max(y0 - by, 0.0, by - y1)
                score += (dx * dx + dy * dy) ** 0.5 + max(0.0, -bz) * 5.0
                n += 1
            if n and (best_score is None or score < best_score):
                best_score, best = score, tname
        return best

    def _resolve(self):
        """Bind any not-yet-resolved roles to the objects seen so far."""
        names = list(self.objs.keys())
        pools = {
            "lh": sorted(n for n in names if _is_lighthouse_name(n)),
            "trk": sorted(n for n in names if not _is_lighthouse_name(n)),
        }
        for role, (pool_key, idx, label) in self._ROLE_SPEC.items():
            if self._map[role] in self.objs:
                continue  # already bound to a present device
            pool = pools[pool_key]
            want = self._want[role]
            if want:
                self._map[role] = want if want in pool else None
                if self._map[role] is None and role not in self._warned:
                    print(f"[warn] {label}: {want!r} not present yet "
                          f"(seen: {pool})")
                    self._warned.add(role)
            elif role == "tracker" and len(pool) >= 2 and self._mount is not None:
                ref = self._pick_reference(pool)
                if ref is not None:
                    self._map[role] = ref
                    if role not in self._warned:
                        print(f"[info] tracker: auto-selected {ref!r} as reference "
                              f"(its mount puts the lighthouses above the floor)")
                        self._warned.add(role)
                # else leave unbound; retry next snapshot once lighthouses solve
            elif len(pool) > idx:
                chosen = pool[idx]
                self._map[role] = chosen
                if role not in self._warned:
                    print(f"[warn] {label}: no name set, using {chosen!r}. "
                          f"Set it in the config to be safe.")
                    self._warned.add(role)

    def label(self, role):
        return self._map.get(role)

    def snapshot(self):
        # Pump the context so the latest poses are current, ingesting every
        # updated object (the ONLY way the tracker shows up). NextUpdated() may
        # block if tracking is fully lost; during a survey updates flow fast.
        for _ in range(8):
            if not self.ctx.Running():
                break
            self._ingest(self.ctx.NextUpdated())
        self._sync_static()
        self._resolve()  # bind devices (esp. the tracker) that woke up late
        return None

    def get_T(self, role, snap=None):
        name = self._map.get(role)
        if not name or name not in self.objs:
            return None
        pose = self.objs[name].Pose()
        # [VERIFY] Pose() is documented to return (SurvivePose, timestamp).
        p = pose[0] if isinstance(pose, (tuple, list)) else pose
        pos = [p.Pos[0], p.Pos[1], p.Pos[2]]
        rot = [p.Rot[0], p.Rot[1], p.Rot[2], p.Rot[3]]   # wxyz
        if not any(rot):                # all-zero quaternion => never solved
            return None
        return sl.quat_pos_to_T(rot, pos)

    def list_objects(self):
        # pump so trackers (which only surface via NextUpdated) appear too
        for _ in range(300):
            if not self.ctx.Running():
                break
            self._ingest(self.ctx.NextUpdated())
        self._sync_static()
        out = []
        for name in sorted(self.objs):
            kind = "base station" if _is_lighthouse_name(name) else "tracker/obj"
            out.append((name, kind))
        return out


def make_source(backend, cfg):
    backend = (backend or cfg.get("backend") or "libsurvive").lower()
    if backend == "openvr":
        return OpenVRSource(cfg)
    if backend == "libsurvive":
        return LibsurviveSource(cfg)
    raise SystemExit(f"unknown backend {backend!r} (use 'openvr' or 'libsurvive')")
