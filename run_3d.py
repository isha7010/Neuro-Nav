"""
NeuroNav 3D — Panda3D direct renderer (no Ursina).
Procedural geometry, proper lighting, shadows, glow rings, smooth camera.
Colors render via native setColor() — no shader bugs.
"""
import math, sys, colorsys
from direct.showbase.ShowBase import ShowBase
from direct.task import Task
from direct.gui.OnscreenText import OnscreenText
from panda3d.core import (
    LColor, LPoint3, LVecBase3f, LVecBase4f, LVector3,
    GeomNode, Geom, GeomTriangles, GeomLines,
    GeomVertexData, GeomVertexFormat, GeomVertexWriter,
    AmbientLight, DirectionalLight, PointLight, Spotlight,
    TextNode, WindowProperties, NodePath,
    CardMaker, TransparencyAttrib,
    AntialiasAttrib,
)

from neuronav.core import W, H, Robot, scenario, SCENARIOS, SENSOR_ANGLES, sense
from neuronav.controllers import CONTROLLERS, create_controller, tick_controller

# ---------------------------------------------------------------------------
# Simulation speed — increase DT_SCALE to go faster, decrease to go slower
DT_SCALE  = 0.35          # 1.0 = original speed; 0.35 = ~3x slower
SCALE     = 0.34          # world-unit → Panda3D scale

# Palette
PINK      = LColor(1.00, 0.19, 0.62, 1)
PINK_LITE = LColor(1.00, 0.53, 0.80, 1)
CYAN      = LColor(0.20, 0.84, 1.00, 1)
GREEN     = LColor(0.21, 0.93, 0.54, 1)
FLOOR_C   = LColor(0.07, 0.10, 0.17, 1)
BG_C      = (0.025, 0.035, 0.07, 1)
WALL_C    = LColor(0.35, 0.37, 0.50, 1)
ROCK_C    = LColor(0.42, 0.37, 0.52, 1)
VEH_C     = LColor(0.96, 0.67, 0.26, 1)
GRID_C    = LColor(0.12, 0.17, 0.26, 1)
TRAIL_C   = LColor(1.00, 0.19, 0.62, 1)
RED_C     = LColor(1.00, 0.30, 0.38, 1)
DARK_C    = LColor(0.09, 0.10, 0.15, 1)
WHITE     = LColor(1, 1, 1, 1)


def coords(x, y):
    """NeuroNav world → Panda3D (X=right, Y=into-screen, Z=up)."""
    return ((x - W/2)*SCALE, (y - H/2)*SCALE)


# ---------------------------------------------------------------------------
# Procedural geometry builders

_BOX_GEOM = None

def _build_box_geom():
    global _BOX_GEOM
    vdata = GeomVertexData('box', GeomVertexFormat.getV3n3(), Geom.UHStatic)
    vdata.setNumRows(24)
    vw = GeomVertexWriter(vdata, 'vertex')
    nw = GeomVertexWriter(vdata, 'normal')
    faces = [
        (( 0, 0, 1), [(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]),
        (( 0, 0,-1), [(-1,1,-1),(1,1,-1),(1,-1,-1),(-1,-1,-1)]),
        (( 1, 0, 0), [(1,-1,-1),(1,1,-1),(1,1,1),(1,-1,1)]),
        ((-1, 0, 0), [(-1,1,-1),(-1,-1,-1),(-1,-1,1),(-1,1,1)]),
        (( 0, 1, 0), [(1,1,-1),(-1,1,-1),(-1,1,1),(1,1,1)]),
        (( 0,-1, 0), [(-1,-1,-1),(1,-1,-1),(1,-1,1),(-1,-1,1)]),
    ]
    for normal, verts in faces:
        for v in verts:
            vw.addData3(v[0]*.5, v[1]*.5, v[2]*.5)
            nw.addData3(*normal)
    tris = GeomTriangles(Geom.UHStatic)
    for fi in range(6):
        b = fi * 4
        tris.addVertices(b, b+1, b+2)
        tris.addVertices(b, b+2, b+3)
    geom = Geom(vdata)
    geom.addPrimitive(tris)
    _BOX_GEOM = geom


def _make_sphere_geom(stacks=12, slices=18):
    """UV sphere."""
    vdata = GeomVertexData('sphere', GeomVertexFormat.getV3n3(), Geom.UHStatic)
    vw = GeomVertexWriter(vdata, 'vertex')
    nw = GeomVertexWriter(vdata, 'normal')
    for si in range(stacks + 1):
        phi = math.pi * si / stacks
        for sl in range(slices + 1):
            theta = 2 * math.pi * sl / slices
            x = math.sin(phi) * math.cos(theta)
            y = math.sin(phi) * math.sin(theta)
            z = math.cos(phi)
            vw.addData3(x*.5, y*.5, z*.5)
            nw.addData3(x, y, z)
    tris = GeomTriangles(Geom.UHStatic)
    for si in range(stacks):
        for sl in range(slices):
            a = si*(slices+1)+sl
            b = a+slices+1
            tris.addVertices(a, b, a+1)
            tris.addVertices(a+1, b, b+1)
    geom = Geom(vdata)
    geom.addPrimitive(tris)
    return geom


_SPHERE_GEOM = None

def _ensure_geoms():
    global _BOX_GEOM, _SPHERE_GEOM
    if _BOX_GEOM is None:
        _build_box_geom()
    if _SPHERE_GEOM is None:
        _SPHERE_GEOM = _make_sphere_geom()


def _attach(parent, geom, sx, sy, sz, clr, x=0.0, y=0.0, z=0.0):
    gn = GeomNode('n')
    gn.addGeom(geom)
    np = parent.attachNewNode(gn)
    np.setScale(sx, sz, sy)       # Panda3D: X, Y(depth), Z(up)
    np.setPos(x, z, y)
    np.setColor(clr)
    return np


def box(parent, sx, sy, sz, clr, x=0.0, y=0.0, z=0.0):
    return _attach(parent, _BOX_GEOM, sx, sy, sz, clr, x, y, z)


def sphere(parent, r, clr, x=0.0, y=0.0, z=0.0):
    return _attach(parent, _SPHERE_GEOM, r*2, r*2, r*2, clr, x, y, z)


# ---------------------------------------------------------------------------
# Glow ring (flat circle outline on the XZ plane)

def make_ring(parent, radius, clr, segments=48):
    """Flat ground ring for goal / rover glow."""
    vdata = GeomVertexData('ring', GeomVertexFormat.getV3(), Geom.UHStatic)
    vdata.setNumRows(segments)
    vw = GeomVertexWriter(vdata, 'vertex')
    for i in range(segments):
        a = 2 * math.pi * i / segments
        vw.addData3(math.cos(a)*radius, math.sin(a)*radius, 0)
    lines = GeomLines(Geom.UHStatic)
    for i in range(segments):
        lines.addVertices(i, (i+1) % segments)
    geom = Geom(vdata)
    geom.addPrimitive(lines)
    gn = GeomNode('ring')
    gn.addGeom(geom)
    np = parent.attachNewNode(gn)
    np.setColor(clr)
    np.setRenderModeThickness(2)
    return np


# ---------------------------------------------------------------------------
class NeuroNav3D(ShowBase):

    def __init__(self):
        ShowBase.__init__(self)
        _ensure_geoms()

        # Window
        props = WindowProperties()
        props.setTitle('NeuroNav 3D — Neural Rover')
        props.setSize(1280, 720)
        self.win.requestProperties(props)
        self.setBackgroundColor(*BG_C)

        # Anti-aliasing
        self.render.setAntialias(AntialiasAttrib.MAuto)

        # Lighting
        self._setup_lights()

        # Shadows
      
        self._sun_np.node().setShadowCaster(True, 1024, 1024)
        self.render.setShaderAuto()   # enables shadow mapping

        # Camera
        self.disableMouse()
        self._cam_mode   = 1
        self._cam_target = LPoint3(0, 0, 0)   # for smooth follow
        self._cam_pos    = LPoint3(0, 0, 55)
        self._set_camera_topdown()

        # Sim state
        self._state = {
            'scenario':    'Dynamic Maze',
            'controller':  'sensor_planner',
            'precision':   'INT8',
            'running':     False,
            'steps':       0,
            'blocked':     0,
            'last_action': 'READY',
            'last_info':   {},
            'sc':          None,
            'robot':       None,
            'nav':         None,
        }
        self._obstacle_nodes = []
        self._trail_nodes    = []
        self._trail_ages     = []    # track age for fade-out
        self._rover_light_np = None

        # Build scene
        self._build_arena()
        self._build_rover()
        self._build_ui()

        # Keys
        self.accept('space',  self._toggle_run)
        self.accept('r',      self._rebuild)
        self.accept('c',      self._cycle_camera)
        self.accept('n',      self._next_scenario)
        self.accept('escape', sys.exit)
        for k in '123456':
            self.accept(k, self._set_controller, [int(k) - 1])
        self.accept('i', self._toggle_precision)

        self.taskMgr.add(self._update_task, 'main')
        self._rebuild()

    # ------------------------------------------------------------------
    def _setup_lights(self):
        # Deep blue ambient
        al = AmbientLight('ambient')
        al.setColor(LColor(0.18, 0.20, 0.30, 1))
        self.render.setLight(self.render.attachNewNode(al))

        # Main sun (casts shadows)
        dl = DirectionalLight('sun')
        dl.setColor(LColor(0.90, 0.88, 0.80, 1))
        dl.setShadowCaster(True, 2048, 2048)
        self._sun_np = self.render.attachNewNode(dl)
        self._sun_np.setHpr(35, -55, 0)
        self.render.setLight(self._sun_np)

        # Soft fill from below
        fl = DirectionalLight('fill')
        fl.setColor(LColor(0.10, 0.12, 0.25, 1))
        flnp = self.render.attachNewNode(fl)
        flnp.setHpr(180, 60, 0)
        self.render.setLight(flnp)

        # Pink point light that follows rover
        pl = PointLight('rover_glow')
        pl.setColor(LColor(1.0, 0.19, 0.62, 0.9))
        pl.setAttenuation((1, 0, 0.08))
        self._rover_plight = pl
        self._rover_plight_np = self.render.attachNewNode(pl)
        self.render.setLight(self._rover_plight_np)

    # ------------------------------------------------------------------
    def _build_arena(self):
        # Floor — slightly reflective dark panel
        box(self.render, W*SCALE, 0.10, H*SCALE, FLOOR_C, y=-0.07)
        # Subtle grid
        for xi in range(0, 121, 10):
            x, _ = coords(xi, 0)
            box(self.render, 0.014, 0.012, H*SCALE, GRID_C, x=x, y=-0.04)
        for yi in range(0, 73, 10):
            _, z = coords(0, yi)
            box(self.render, W*SCALE, 0.012, 0.014, GRID_C, y=-0.04, z=z)

        # Border walls — thin dark frame
        fw = W*SCALE; fh = H*SCALE; t = 0.25; ht = 0.6
        box(self.render, fw+t*2, ht, t, LColor(0.18,0.20,0.32,1), y=ht/2, z= fh/2)
        box(self.render, fw+t*2, ht, t, LColor(0.18,0.20,0.32,1), y=ht/2, z=-fh/2)
        box(self.render, t, ht, fh, LColor(0.18,0.20,0.32,1), x= fw/2, y=ht/2)
        box(self.render, t, ht, fh, LColor(0.18,0.20,0.32,1), x=-fw/2, y=ht/2)

    def _build_rover(self):
        self._rover_root = self.render.attachNewNode('rover')

        # Main body
        box(self._rover_root, 1.5*SCALE, 0.5*SCALE, 1.05*SCALE, PINK)
        # Cabin / cockpit
        box(self._rover_root, 0.52*SCALE, 0.60*SCALE, 0.65*SCALE, PINK_LITE,
            x=0.04*SCALE, y=0.65*SCALE)
        # Windscreen (lighter)
        box(self._rover_root, 0.42*SCALE, 0.55*SCALE, 0.44*SCALE,
            LColor(0.7, 0.9, 1.0, 1), x=0.28*SCALE, y=0.70*SCALE)
        # Front bumper
        box(self._rover_root, 0.44*SCALE, 0.12*SCALE, 0.38*SCALE,
            LColor(0.95, 0.95, 0.95, 1), x=0.68*SCALE, y=0.26*SCALE)
        # Antenna
        box(self._rover_root, 0.03*SCALE, 0.55*SCALE, 0.03*SCALE,
            LColor(0.8, 0.8, 0.9, 1), x=-0.2*SCALE, y=1.1*SCALE)
        # Antenna tip glow
        sphere(self._rover_root, 0.07*SCALE, CYAN,
               x=-0.2*SCALE, y=1.38*SCALE)
        # Wheels (4)
        for wx in (-0.56*SCALE, 0.56*SCALE):
            for wz in (-0.52*SCALE, 0.52*SCALE):
                box(self._rover_root, 0.42*SCALE, 0.52*SCALE, 0.30*SCALE,
                    DARK_C, x=wx, y=-0.44*SCALE, z=wz)
                # Wheel hub
                sphere(self._rover_root, 0.12*SCALE, LColor(0.3,0.3,0.4,1),
                       x=wx, y=-0.44*SCALE, z=wz)

        # Glow ring under rover
        self._rover_ring = make_ring(self._rover_root, 1.0*SCALE, PINK)
        self._rover_ring.setPos(0, 0, -0.28*SCALE)

        # Goal marker
        self._goal_np   = box(self.render, 2*SCALE, 0.06, 2*SCALE, GREEN)
        self._goal_ring = make_ring(self.render, 1.5*SCALE, GREEN)
        self._goal_ring.setZ(0.1)

        # Sensor rays
        self._ray_nodes = []
        for _ in SENSOR_ANGLES:
            rn = box(self.render, 0.010, 0.010, 1.0, CYAN)
            self._ray_nodes.append(rn)

    def _build_ui(self):
        self._status = OnscreenText(
            text='', pos=(-1.60, 0.88),
            fg=(1, 1, 1, 1), shadow=(0,0,0,0.6), shadowOffset=(0.05,0.05),
            scale=0.048, align=TextNode.ALeft, mayChange=True)
        OnscreenText(
            text='NEURONAV  3D', pos=(-1.60, 0.97),
            fg=(1, 0.19, 0.62, 1), shadow=(0.4,0,0.2,0.8), shadowOffset=(0.04,0.04),
            scale=0.075, align=TextNode.ALeft, mayChange=False)
        OnscreenText(
            text='SPACE Pause  |  R Reset  |  C Camera  |  1-6 Controller  |  N Scenario  |  ESC Quit',
            pos=(-1.60, -0.93),
            fg=(0.20, 0.84, 1.00, 1), scale=0.040,
            align=TextNode.ALeft, mayChange=False)

    # ------------------------------------------------------------------
    def _rebuild(self):
        st = self._state
        st['running'] = False; st['steps'] = st['blocked'] = 0
        st['last_action'] = 'READY'
        for n in self._obstacle_nodes + self._trail_nodes:
            n.removeNode()
        self._obstacle_nodes.clear()
        self._trail_nodes.clear()
        self._trail_ages.clear()

        sc    = scenario(st['scenario'])
        robot = Robot(*sc.start)
        try:
            nav = create_controller(st['controller'], 'rover', st['precision'])
        except Exception as exc:
            st['last_action'] = f'ERROR: {exc}'
            nav = create_controller('baseline')
        st['sc'] = sc; st['robot'] = robot; st['nav'] = nav

        gx, gz = coords(sc.goal.x, sc.goal.y)
        self._goal_np.setPos(gx, gz, 0.03)
        self._goal_ring.setPos(gx, gz, 0.08)

        for obs in sc.obstacles:
            if obs.kind in ('wall', 'gate'):
                sx = max(0.5, obs.w*SCALE); sz = max(0.5, obs.h*SCALE)
                n = box(self.render, sx, 2.2*SCALE, sz, WALL_C)
                # top edge highlight
                box(n, 1.0, 0.06*SCALE, 1.0, LColor(0.6,0.65,0.85,1),
                    y=1.1*SCALE)
            else:
                d   = max(0.5, 2*obs.r*SCALE)
                clr = VEH_C if obs.kind in ('vehicle', 'drone') else ROCK_C
                n   = sphere(self.render, d/2, clr)
                # small base ring
                rng = make_ring(self.render, d/2 * 1.1, clr)
                rng.setAlphaScale(0.5)
                self._obstacle_nodes.append(rng)
            self._obstacle_nodes.append(n)

        self._place_entities()
        self._update_camera()
        print(f'[NeuroNav] {st["scenario"]} | {st["controller"]} | '
              f'{len(sc.obstacles)} obstacles')

    # ------------------------------------------------------------------
    def _place_entities(self):
        st  = self._state
        sc  = st['sc']; robot = st['robot']
        rx, rz = coords(robot.x, robot.y)

        # Rover
        self._rover_root.setPos(rx, rz, 0.33*SCALE)
        self._rover_root.setH(-math.degrees(robot.angle))

        # Pink point light follows rover
        self._rover_plight_np.setPos(rx, rz, 1.5*SCALE)

        # Obstacles
        obs_idx = 0
        for obs in sc.obstacles:
            if obs.kind in ('wall', 'gate'):
                n = self._obstacle_nodes[obs_idx]
                ox, oz = coords(obs.x, obs.y)
                n.setPos(ox, oz, n.getSz() / 2)
                obs_idx += 1
            else:
                # sphere + ring
                rng = self._obstacle_nodes[obs_idx]
                n   = self._obstacle_nodes[obs_idx + 1]
                ox, oz = coords(obs.x, obs.y)
                n.setPos(ox, oz, n.getSz() / 2)
                rng.setPos(ox, oz, 0.05)
                obs_idx += 2

        # Sensor rays
        distances = sense(robot, sc.obstacles)
        for ray, d, a in zip(self._ray_nodes, distances, SENSOR_ANGLES):
            angle  = robot.angle + float(a)
            length = float(d) * SCALE
            mx = rx + math.cos(angle) * length / 2
            mz = rz + math.sin(angle) * length / 2
            ray.setPos(mx, mz, 0.18*SCALE)
            ray.setScale(0.010, max(0.001, length), 0.010)
            ray.setH(90 - math.degrees(angle))
            ray.setColor(RED_C if d < 8 else CYAN)

    # ------------------------------------------------------------------
    def _set_camera_topdown(self):
        self.camera.setPos(0, 0, 55)
        self.camera.setHpr(0, -90, 0)

    def _update_camera(self):
        st    = self._state
        robot = st.get('robot')
        if self._cam_mode == 1:
            self._set_camera_topdown()
        elif robot:
            rx, rz = coords(robot.x, robot.y)
            if self._cam_mode == 0:
                self.camera.setPos(rx - 6, rz - 12, 18)
                self.camera.lookAt(LPoint3(rx, rz, 0))
            else:
                cx = rx - 9*math.cos(robot.angle)
                cz = rz - 9*math.sin(robot.angle)
                self.camera.setPos(cx, cz, 5)
                self.camera.lookAt(LPoint3(rx, rz, 0.6))

    def _cycle_camera(self):
        self._cam_mode = (self._cam_mode + 1) % 3
        self._update_camera()

    # ------------------------------------------------------------------
    def _toggle_run(self):
        self._state['running'] = not self._state['running']

    def _next_scenario(self):
        idx = SCENARIOS.index(self._state['scenario'])
        self._state['scenario'] = SCENARIOS[(idx + 1) % len(SCENARIOS)]
        self._rebuild()

    def _set_controller(self, idx):
        self._state['controller'] = CONTROLLERS[idx]
        self._rebuild()

    def _toggle_precision(self):
        p = self._state['precision']
        self._state['precision'] = 'FP32' if p == 'INT8' else 'INT8'
        self._rebuild()

    # ------------------------------------------------------------------
    def _update_task(self, task):
        st  = self._state
        dt_ = globalClock.getDt()     # real elapsed seconds this frame

        # Pulsing goal ring animation (always runs)
        t = globalClock.getFrameTime()
        pulse = 0.9 + 0.1 * math.sin(t * 3.0)
        self._goal_ring.setScale(pulse, pulse, 1)
        self._goal_np.setH(t * 20)   # slow spin

        # Fade old trail nodes
        for i, age in enumerate(self._trail_ages):
            self._trail_ages[i] += dt_
            a = max(0.0, 1.0 - self._trail_ages[i] / 6.0)   # fade over 6 s
            self._trail_nodes[i].setAlphaScale(a)

        if st['running'] and st['steps'] < 1200:
            action, info, dist, blocked, reached = tick_controller(
                st['nav'], st['robot'], st['sc'],
                dt=0.16 * DT_SCALE)              # ← slowed dt
            st['steps']   += 1
            st['blocked'] += int(blocked)
            st['last_action'] = action
            st['last_info']   = info
            self._place_entities()

            if st['steps'] % 6 == 0:
                x, z = coords(st['robot'].x, st['robot'].y)
                tn = box(self.render, 0.055, 0.016, 0.055, TRAIL_C,
                         x=x, z=z, y=0.01)
                tn.setTransparency(TransparencyAttrib.MAlpha)
                self._trail_nodes.append(tn)
                self._trail_ages.append(0.0)

            if reached or st['steps'] >= 1200:
                st['running']     = False
                st['last_action'] = 'GOAL REACHED 🎯' if reached else 'STEP LIMIT'

        if self._cam_mode != 1:
            self._update_camera()

        # Status HUD
        robot = st.get('robot'); sc = st.get('sc')
        gd    = math.hypot(robot.x - sc.goal.x, robot.y - sc.goal.y) if robot and sc else 0
        spk   = st['last_info'].get('counts', [])
        bar   = '█' * min(20, int((1 - gd/100)*20)) if gd < 100 else ''
        self._status.setText(
            f"{'▶ RUNNING' if st['running'] else '⏸ PAUSED'}\n"
            f"\n"
            f"SCENARIO   {st['scenario']}\n"
            f"CONTROLLER {st['controller']}\n"
            f"PRECISION  {st['precision']}\n"
            f"\n"
            f"ACTION     {st['last_action']}\n"
            f"STEPS      {st['steps']}   BLOCKED {st['blocked']}\n"
            f"GOAL DIST  {gd:.1f}  {bar}\n"
            f"SNN SPIKES {list(spk) if len(spk) else '—'}"
        )
        return Task.cont


# ---------------------------------------------------------------------------
if __name__ == '__main__':
    app = NeuroNav3D()
    app.run()
