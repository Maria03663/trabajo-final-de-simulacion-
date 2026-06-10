"""
traffic_supervisor.py
=====================
Supervisor Webots — Simulación de Flujo de Tránsito y Cuellos de Botella
(Doble sentido en todas las vías + cruce semaforizado)

Escenarios:
  1 → Normal      (10 veh/min, ciclo estándar 30s verde)
  2 → Hora Pico   (22 veh/min, ciclo estándar → congestión)
  3 → Optimizado  (22 veh/min, ciclo inteligente → descongestión)

Teoría de colas (Little's Law):  L = lambda x W

Ejes:
  Carretera principal → eje Z  (doble sentido: norte <-> sur)
  Cruce              → eje X  (doble sentido: este <-> oeste)
  Semáforo A → controla eje Z
  Semáforo B → controla eje X (opuesto a A)
"""

from controller import Supervisor
import math
import random

# Constantes de geometría
ROAD_Y       = 0.02
HIDDEN_Y     = -20.0
STOP_Z_N     = 5.2        # Línea de parada para NS (vienen del norte)
STOP_Z_S     = -5.2       # Línea de parada para SN (vienen del sur)
STOP_X_W     = -5.2       # Línea de parada para WE (vienen del oeste)
STOP_X_E     = 5.2        # Línea de parada para EW (vienen del este)
SPAWN_Z_N    = 95.0       # Aparición NS (norte)
DESPAWN_Z_S = -95.0       # Desaparición NS (sur)
SPAWN_Z_S   = -95.0       # Aparición SN (sur)
DESPAWN_Z_N = 95.0        # Desaparición SN (norte)
SPAWN_X_W   = -95.0       # Aparición WE (oeste)
DESPAWN_X_E = 95.0        # Desaparición WE (este)
SPAWN_X_E   = 95.0        # Aparición EW (este)
DESPAWN_X_W = -95.0       # Desaparición EW (oeste)
SAFE_DIST   = 4.8
MAX_SPEED   = 40.0
LANE_MAIN_A = -1.8        # Carril NS (norte -> sur), x negativa
LANE_MAIN_B =  1.8        # Carril SN (sur -> norte), x positiva
LANE_CROSS_A = 1.8        # Carril WE (oeste -> este), z positiva
LANE_CROSS_B = -1.8       # Carril EW (este -> oeste), z negativa
DEV_DIST         = 7.0     # Distancia desde el cruce para intentar desvío
TURN_LOCK_TIME   = 2.5     # Tiempo que el cruce queda bloqueado tras un giro (s)
SPAWN_SAFE_DIST  = 7.0     # Distancia mínima para spawn sin colisión
PEDESTRIAN_TIME  = 8.0     # Duración de la fase peatonal (s)
PED_WALK_SPEED   = 1.2     # Velocidad del peatón (m/s)

# Escenarios
SCENARIOS = {
    1: {
        "name":        "NORMAL",
        "color":       "\033[92m",
        "arrival_main":  10 / 60,
        "arrival_cross":  5 / 60,
        "green_main":  30.0,
        "green_cross": 25.0,
        "yellow_time":  3.0,
        "description": "Tráfico fluido. Pocos vehículos, ciclos estándar.",
    },
    2: {
        "name":        "HORA PICO",
        "color":       "\033[91m",
        "arrival_main":  22 / 60,
        "arrival_cross": 15 / 60,
        "green_main":  30.0,
        "green_cross": 25.0,
        "yellow_time":  3.0,
        "description": "Alta demanda. Se forman colas. Embotellamiento.",
    },
    3: {
        "name":        "OPTIMIZADO",
        "color":       "\033[94m",
        "arrival_main":  22 / 60,
        "arrival_cross": 15 / 60,
        "green_main":  50.0,
        "green_cross": 15.0,
        "yellow_time":  3.0,
        "description": "Ciclo inteligente. Verde extendido en vía principal.",
    },
}

SCENARIO_DURATION = 90.0


class Vehicle:
    def __init__(self, vid, node):
        self.vid        = vid
        self.node       = node
        self.active     = False
        self.direction  = 'ns'
        self.route      = 'straight'
        self.x          = 0.0
        self.y          = HIDDEN_Y
        self.z          = 0.0
        self.rotation   = 0.0
        self.speed      = MAX_SPEED
        self.waiting    = False
        self.wait_start = 0.0
        self.total_wait = 0.0
        self.spawn_time = 0.0

    def hide(self):
        self.active = False
        self.y = HIDDEN_Y
        self._apply()

    def place(self, x, y, z, direction, rotation, t, route='straight'):
        self.active     = True
        self.x, self.y, self.z = x, y, z
        self.direction  = direction
        self.rotation   = rotation
        self.route      = route
        self.waiting    = False
        self.total_wait = 0.0
        self.spawn_time = t
        self._apply()

    def _apply(self):
        self.node.getField("translation").setSFVec3f([self.x, self.y, self.z])
        self.node.getField("rotation").setSFRotation([0, 1, 0, self.rotation - (math.pi / 2)])


class Pedestrian:
    def __init__(self, pid, node, x1, z1, x2, z2):
        self.pid = pid
        self.node = node
        self.x1, self.z1 = x1, z1
        self.x2, self.z2 = x2, z2
        self.state = 'IDLE'
        self.x = x1
        self.z = z1
        self.y = 0.04
        self.progress = 0.0
        self._apply()

    def _apply(self):
        self.node.getField("translation").setSFVec3f([self.x, self.y, self.z])

    def reset(self):
        self.state = 'IDLE'
        self.x = self.x1
        self.z = self.z1
        self.progress = 0.0
        self._apply()

    def press_button(self):
        if self.state == 'IDLE':
            self.state = 'WAITING'

    def start_crossing(self):
        if self.state == 'WAITING':
            self.state = 'CROSSING'

    def update(self, dt):
        if self.state != 'CROSSING':
            return
        dx = self.x2 - self.x1
        dz = self.z2 - self.z1
        dist = (dx*dx + dz*dz) ** 0.5
        self.progress += PED_WALK_SPEED * dt / dist
        if self.progress >= 1.0:
            self.progress = 0.0
            self.x1, self.x2 = self.x2, self.x1
            self.z1, self.z2 = self.z2, self.z1
            self.state = 'IDLE'
            self.x = self.x1
            self.z = self.z1
        else:
            self.x = self.x1 + dx * self.progress
            self.z = self.z1 + dz * self.progress
        self._apply()


class TrafficLight:
    EMISSIVE = {
        'red':    {'red': [1.0, 0.0, 0.0], 'yellow': [0.0, 0.0, 0.0], 'green': [0.0, 0.0, 0.0]},
        'yellow': {'red': [0.0, 0.0, 0.0], 'yellow': [1.0, 0.7, 0.0], 'green': [0.0, 0.0, 0.0]},
        'green':  {'red': [0.0, 0.0, 0.0], 'yellow': [0.0, 0.0, 0.0], 'green': [0.0, 1.0, 0.0]},
        'off':    {'red': [0.0, 0.0, 0.0], 'yellow': [0.0, 0.0, 0.0], 'green': [0.0, 0.0, 0.0]},
    }

    def __init__(self, supervisor, prefix):
        self.state = 'red'
        self.mats  = {}
        self.flash_timer = 0.0
        self.flash_on = True
        for color in ('RED', 'YELLOW', 'GREEN'):
            def_name = f"{prefix}_{color}"
            node = supervisor.getFromDef(def_name)
            if node:
                try:
                    shape = node.getField("children").getMFNode(0)
                    app = shape.getField("appearance").getSFNode()
                    mat = app.getField("material").getSFNode()
                    self.mats[color.lower()] = mat
                except Exception as e:
                    print(f"[WARN] No se pudo acceder a material de {def_name}: {e}")

    def set_state(self, new_state):
        if new_state == self.state:
            return
        self.state = new_state
        self.flash_timer = 0.0
        self.flash_on = True
        if new_state in self.EMISSIVE:
            emissive = self.EMISSIVE[new_state]
            for key, mat in self.mats.items():
                try:
                    mat.getField("emissiveColor").setSFColor(emissive[key])
                except Exception:
                    pass

    def update_flash(self, dt):
        if self.state == 'flashing_yellow':
            self.flash_timer += dt
            if self.flash_timer >= 0.4:
                self.flash_timer = 0
                self.flash_on = not self.flash_on
                color = [1.0, 0.7, 0.0] if self.flash_on else [0.0, 0.0, 0.0]
                try:
                    self.mats['yellow'].getField("emissiveColor").setSFColor(color)
                except Exception:
                    pass
        elif self.state == 'flashing_red':
            self.flash_timer += dt
            if self.flash_timer >= 0.4:
                self.flash_timer = 0
                self.flash_on = not self.flash_on
                color = [1.0, 0.0, 0.0] if self.flash_on else [0.0, 0.0, 0.0]
                try:
                    self.mats['red'].getField("emissiveColor").setSFColor(color)
                except Exception:
                    pass

    def allows_passage(self):
        return self.state in ('green', 'yellow')


class TrafficLightGroup:
    def __init__(self, supervisor, prefixes):
        self.lights = [TrafficLight(supervisor, p) for p in prefixes]

    def set_state(self, new_state):
        for light in self.lights:
            light.set_state(new_state)

    def update_flash(self, dt):
        for light in self.lights:
            light.update_flash(dt)

    def allows_passage(self):
        return self.lights[0].allows_passage()


class TrafficSimulation:
    def __init__(self):
        self.sv          = Supervisor()
        self.ts          = int(self.sv.getBasicTimeStep())
        self.scenario    = 1
        self.scene_start = 0.0
        self.vehicles    = []
        self.tl_a        = None
        self.tl_b        = None
        self.tl_phase    = 'A_GREEN'
        self.tl_timer    = 0.0
        self.keyboard    = None

        self.last_spawn_ns = 0.0
        self.last_spawn_sn = 0.0
        self.last_spawn_we = 0.0
        self.last_spawn_ew = 0.0
        self.last_t = 0.0

        self.pedestrians = []
        self.pedestrian_waiting = False
        self.ped_btn_timer = random.uniform(15, 30)
        self.last_ped_btn = 0.0
        self.motorcycles = []
        self.last_spawn_moto = 0.0
        self.fast_vehicles = []
        self.last_spawn_fast = 0.0

        self.stats = {
            "total_vehicles":   0,
            "completed":        0,
            "total_wait_time":  0.0,
            "queue_ns":         0,
            "queue_sn":         0,
            "queue_we":         0,
            "queue_ew":         0,
            "max_queue_ns":     0,
            "max_queue_sn":     0,
            "max_queue_we":     0,
            "max_queue_ew":     0,
        }
        self.last_print = 0.0
        self.p_turn_right = True
        self.intersection_busy_until = 0.0

    def setup(self):
        print("\n" + "=" * 60)
        print("  SIMULACION DE TRANSITO - WEBOTS")
        print("  Doble sentido + Cruce | 3 Escenarios | Supervisor Python")
        print("=" * 60)

        self.tl_a = TrafficLightGroup(self.sv, ["TL_A_1", "TL_A_2"])
        self.tl_b = TrafficLightGroup(self.sv, ["TL_B_1", "TL_B_2"])
        self.tl_a.set_state('green')
        self.tl_b.set_state('red')

        for i in range(40):
            node = self.sv.getFromDef(f"CAR_{i}")
            if node:
                v = Vehicle(i, node)
                v.hide()
                self.vehicles.append(v)
            else:
                print(f"[WARN] CAR_{i} no encontrado")

        ped_configs = [
            (0, -4.8, 5.5, 4.8, 5.5),
            (1, 5.5, 4.8, 5.5, -4.8),
            (2, 4.8, -5.5, -4.8, -5.5),
            (3, -5.5, -4.8, -5.5, 4.8),
        ]
        for pid, x1, z1, x2, z2 in ped_configs:
            node = self.sv.getFromDef(f"PED_{pid}")
            if node:
                self.pedestrians.append(Pedestrian(pid, node, x1, z1, x2, z2))
            else:
                print(f"[WARN] PED_{pid} no encontrado")

        self.btn_node = self.sv.getFromDef("BTN_A")
        self.btn_mat = None
        if self.btn_node:
            try:
                shape = self.btn_node.getField("children").getMFNode(0)
                app = shape.getField("appearance").getSFNode()
                self.btn_mat = app.getField("material").getSFNode()
            except Exception:
                pass
            print("  Boton peatonal encontrado")

        print(f"  {len(self.vehicles)} vehiculos cargados")
        print(f"  {len(self.pedestrians)} peatones cargados")

        for i in range(5):
            node = self.sv.getFromDef(f"MOTO_{i}")
            if node:
                v = Vehicle(i + 100, node)
                v.hide()
                self.motorcycles.append(v)
            else:
                print(f"[WARN] MOTO_{i} no encontrado")
        print(f"  {len(self.motorcycles)} motos cargadas")

        for pair in [("TRUCK_0", 200), ("TRUCK_1", 201), ("BUS_0", 202), ("BUS_1", 203)]:
            node = self.sv.getFromDef(pair[0])
            if node:
                v = Vehicle(pair[1], node)
                v.hide()
                self.fast_vehicles.append(v)
            else:
                print(f"[WARN] {pair[0]} no encontrado")
        print(f"  {len(self.fast_vehicles)} camiones/buses cargados")

        self.keyboard = self.sv.getKeyboard()
        self.keyboard.enable(self.ts)
        print("  Tecla P: girar vehiculo manual | Q: salir")
        self._print_scenario()

    def _free_vehicle(self):
        for v in self.vehicles:
            if not v.active:
                return v
        return None

    def _spawn_clear(self, x, z, margen):
        for c in self.vehicles:
            if c.active and abs(c.x - x) < margen and abs(c.z - z) < margen:
                return False
            if c.active and c.direction == 'ns' and abs(c.x - x) < 2.0 and c.z > z - margen:
                return False
            if c.active and c.direction == 'sn' and abs(c.x - x) < 2.0 and c.z < z + margen:
                return False
            if c.active and c.direction == 'we' and abs(c.z - z) < 2.0 and c.x > x - margen:
                return False
            if c.active and c.direction == 'ew' and abs(c.z - z) < 2.0 and c.x < x + margen:
                return False
        return True

    def _spawn_vehicles(self, t, sc):
        interval_ns = 0.3 / sc["arrival_main"] if sc["arrival_main"] > 0 else 1e9
        if t - self.last_spawn_ns >= interval_ns:
            v = self._free_vehicle()
            if v and self._spawn_clear(LANE_MAIN_A, SPAWN_Z_N, SPAWN_SAFE_DIST):
                offset = random.uniform(-0.4, 0.4)
                route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                v.place(LANE_MAIN_A + offset, ROAD_Y, SPAWN_Z_N, 'ns', math.pi, t, route)
                v.speed = MAX_SPEED * random.uniform(0.85, 1.0)
                self.stats["total_vehicles"] += 1
            self.last_spawn_ns = t

        interval_sn = 0.3 / sc["arrival_main"] if sc["arrival_main"] > 0 else 1e9
        if t - self.last_spawn_sn >= interval_sn:
            v = self._free_vehicle()
            if v and self._spawn_clear(LANE_MAIN_B, SPAWN_Z_S, SPAWN_SAFE_DIST):
                offset = random.uniform(-0.4, 0.4)
                route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                v.place(LANE_MAIN_B + offset, ROAD_Y, SPAWN_Z_S, 'sn', 0.0, t, route)
                v.speed = MAX_SPEED * random.uniform(0.85, 1.0)
                self.stats["total_vehicles"] += 1
            self.last_spawn_sn = t

        interval_we = 0.3 / sc["arrival_cross"] if sc["arrival_cross"] > 0 else 1e9
        if t - self.last_spawn_we >= interval_we:
            v = self._free_vehicle()
            if v and self._spawn_clear(SPAWN_X_W, LANE_CROSS_A, SPAWN_SAFE_DIST):
                offset = random.uniform(-0.4, 0.4)
                route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                v.place(SPAWN_X_W, ROAD_Y, LANE_CROSS_A + offset, 'we', math.pi / 2, t, route)
                v.speed = MAX_SPEED * random.uniform(0.80, 1.0)
                self.stats["total_vehicles"] += 1
            self.last_spawn_we = t

        interval_ew = 0.3 / sc["arrival_cross"] if sc["arrival_cross"] > 0 else 1e9
        if t - self.last_spawn_ew >= interval_ew:
            v = self._free_vehicle()
            if v and self._spawn_clear(SPAWN_X_E, LANE_CROSS_B, SPAWN_SAFE_DIST):
                offset = random.uniform(-0.4, 0.4)
                route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                v.place(SPAWN_X_E, ROAD_Y, LANE_CROSS_B + offset, 'ew', -math.pi / 2, t, route)
                v.speed = MAX_SPEED * random.uniform(0.80, 1.0)
                self.stats["total_vehicles"] += 1
            self.last_spawn_ew = t

    def _spawn_motorcycles(self, t, sc):
        interval = 4.0
        if t - self.last_spawn_moto >= interval:
            for v in self.motorcycles:
                if not v.active:
                    lane = random.choice(['ns', 'sn', 'we', 'ew'])
                    route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                    if lane == 'ns':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(LANE_MAIN_A + offset, ROAD_Y, SPAWN_Z_N, 'ns', math.pi, t, route)
                    elif lane == 'sn':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(LANE_MAIN_B + offset, ROAD_Y, SPAWN_Z_S, 'sn', 0.0, t, route)
                    elif lane == 'we':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(SPAWN_X_W, ROAD_Y, LANE_CROSS_A + offset, 'we', math.pi / 2, t, route)
                    else:
                        offset = random.uniform(-0.6, 0.6)
                        v.place(SPAWN_X_E, ROAD_Y, LANE_CROSS_B + offset, 'ew', -math.pi / 2, t, route)
                    v.speed = MAX_SPEED * random.uniform(1.2, 1.5)
                    break
            self.last_spawn_moto = t

    def _move_motorcycles(self, t, dt):
        for v in self.motorcycles:
            if not v.active:
                continue
            if v.direction == 'ns':
                v.z -= v.speed * dt
                if v.z <= DESPAWN_Z_S:
                    v.hide()
            elif v.direction == 'sn':
                v.z += v.speed * dt
                if v.z >= DESPAWN_Z_N:
                    v.hide()
            elif v.direction == 'we':
                v.x += v.speed * dt
                if v.x >= DESPAWN_X_E:
                    v.hide()
            elif v.direction == 'ew':
                v.x -= v.speed * dt
                if v.x <= DESPAWN_X_W:
                    v.hide()
            v._apply()

    def _spawn_fast_vehicles(self, t, sc):
        interval = 6.0
        if t - self.last_spawn_fast >= interval:
            for v in self.fast_vehicles:
                if not v.active:
                    lane = random.choice(['ns', 'sn', 'we', 'ew'])
                    route = random.choices(['straight', 'right', 'left'], weights=[0.6, 0.2, 0.2])[0]
                    if lane == 'ns':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(LANE_MAIN_A + offset, ROAD_Y, SPAWN_Z_N, 'ns', math.pi, t, route)
                    elif lane == 'sn':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(LANE_MAIN_B + offset, ROAD_Y, SPAWN_Z_S, 'sn', 0.0, t, route)
                    elif lane == 'we':
                        offset = random.uniform(-0.6, 0.6)
                        v.place(SPAWN_X_W, ROAD_Y, LANE_CROSS_A + offset, 'we', math.pi / 2, t, route)
                    else:
                        offset = random.uniform(-0.6, 0.6)
                        v.place(SPAWN_X_E, ROAD_Y, LANE_CROSS_B + offset, 'ew', -math.pi / 2, t, route)
                    v.speed = MAX_SPEED * random.uniform(1.5, 1.8)
                    break
            self.last_spawn_fast = t

    def _move_fast_vehicles(self, t, dt):
        for v in self.fast_vehicles:
            if not v.active:
                continue
            if v.direction == 'ns':
                v.z -= v.speed * dt
                if v.z <= DESPAWN_Z_S:
                    v.hide()
            elif v.direction == 'sn':
                v.z += v.speed * dt
                if v.z >= DESPAWN_Z_N:
                    v.hide()
            elif v.direction == 'we':
                v.x += v.speed * dt
                if v.x >= DESPAWN_X_E:
                    v.hide()
            elif v.direction == 'ew':
                v.x -= v.speed * dt
                if v.x <= DESPAWN_X_W:
                    v.hide()
            v._apply()

    def _start_pedestrian_phase(self):
        self.tl_phase = 'PEDESTRIAN'
        self.tl_timer = 0
        self.tl_a.set_state('red')
        self.tl_b.set_state('red')
        for p in self.pedestrians:
            if p.state == 'WAITING':
                p.start_crossing()

    def _update_pedestrians(self, t, dt):
        for p in self.pedestrians:
            p.update(dt)
        if not self.pedestrian_waiting:
            self.ped_btn_timer -= dt
            if self.ped_btn_timer <= 0:
                waiting = [p for p in self.pedestrians if p.state == 'IDLE']
                if waiting:
                    p = random.choice(waiting)
                    p.press_button()
                    self.pedestrian_waiting = True
                    self.last_ped_btn = t
                    print(f"  [PEATON] P{p.pid} presiono el boton en t={t:.1f}s")
                self.ped_btn_timer = random.uniform(8, 15)
        if self.btn_mat:
            glow = [1.0, 1.0, 0.0] if self.pedestrian_waiting else [0.3, 0.0, 0.0]
            try:
                self.btn_mat.getField("emissiveColor").setSFColor(glow)
            except Exception:
                pass

    def _update_traffic_light(self, t, dt, sc):
        self.tl_timer += dt
        g_main  = sc["green_main"]
        g_cross = sc["green_cross"]
        yellow  = sc["yellow_time"]

        hawk_warn  = 2.0
        hawk_yel   = 1.5
        hawk_flash = 5.0

        if self.tl_phase == 'A_GREEN':
            if self.tl_timer >= g_main:
                self.tl_phase = 'A_YELLOW'
                self.tl_timer = 0
                self.tl_a.set_state('yellow')
        elif self.tl_phase == 'A_YELLOW':
            if self.tl_timer >= yellow:
                if self.pedestrian_waiting:
                    self.tl_phase = 'HAWK_YELLOW'
                    self.tl_timer = 0
                    self.tl_a.set_state('yellow')
                else:
                    self.tl_phase = 'B_GREEN'
                    self.tl_timer = 0
                    self.tl_a.set_state('red')
                    self.tl_b.set_state('green')
        elif self.tl_phase == 'B_GREEN':
            if self.tl_timer >= g_cross:
                self.tl_phase = 'B_YELLOW'
                self.tl_timer = 0
                self.tl_b.set_state('yellow')
        elif self.tl_phase == 'B_YELLOW':
            if self.tl_timer >= yellow:
                if self.pedestrian_waiting:
                    self.tl_phase = 'HAWK_YELLOW'
                    self.tl_timer = 0
                    self.tl_a.set_state('yellow')
                    self.tl_b.set_state('red')
                else:
                    self.tl_phase = 'A_GREEN'
                    self.tl_timer = 0
                    self.tl_b.set_state('red')
                    self.tl_a.set_state('green')
        elif self.tl_phase == 'HAWK_YELLOW':
            if self.tl_timer >= yellow:
                self.tl_phase = 'HAWK_WARN'
                self.tl_timer = 0
                self.tl_a.set_state('flashing_yellow')
        elif self.tl_phase == 'HAWK_WARN':
            if self.tl_timer >= hawk_warn:
                self.tl_phase = 'HAWK_SOLID'
                self.tl_timer = 0
                self.tl_a.set_state('yellow')
        elif self.tl_phase == 'HAWK_SOLID':
            if self.tl_timer >= hawk_yel:
                self.tl_phase = 'HAWK_RED'
                self.tl_timer = 0
                self.tl_a.set_state('red')
                self.tl_b.set_state('red')
                for p in self.pedestrians:
                    if p.state == 'WAITING':
                        p.start_crossing()
        elif self.tl_phase == 'HAWK_RED':
            if self.tl_timer >= PEDESTRIAN_TIME:
                self.tl_phase = 'HAWK_FLASH_RED'
                self.tl_timer = 0
                self.tl_a.set_state('flashing_red')
        elif self.tl_phase == 'HAWK_FLASH_RED':
            if self.tl_timer >= hawk_flash:
                self.pedestrian_waiting = False
                self.tl_phase = 'A_GREEN'
                self.tl_timer = 0
                self.tl_a.set_state('green')
                self.tl_b.set_state('red')
        elif self.tl_phase == 'PEDESTRIAN':
            if self.tl_timer >= PEDESTRIAN_TIME:
                self.pedestrian_waiting = False
                self.tl_phase = 'A_GREEN'
                self.tl_timer = 0
                self.tl_a.set_state('green')
                self.tl_b.set_state('red')

    def _handle_keys(self, t):
        key = self.keyboard.getKey()
        if key == ord('T') or key == ord('P'):
            if t < self.intersection_busy_until:
                print("  [MANUAL] Cruce ocupado, espera...")
                return
            best = None
            best_dist = 15.0
            for v in self.vehicles:
                if not v.active or v.waiting:
                    continue
                if v.direction in ('ns', 'sn') and 3.0 < abs(v.z) < best_dist:
                    best = v; best_dist = abs(v.z)
                elif v.direction in ('we', 'ew') and 3.0 < abs(v.x) < best_dist:
                    best = v; best_dist = abs(v.x)
            if best:
                print(f"  [MANUAL] Carro {best.vid} girando ({best.direction})")
                if self._try_deviation(best, t, True, True, force=True):
                    self.intersection_busy_until = t + TURN_LOCK_TIME
        elif key == ord('Q'):
            self.sv.simulationQuit(0)

    def _try_deviation(self, v, t, tl_a_go, tl_b_go, proactive=False, force=False):
        if v.direction in ('ns', 'sn') and abs(v.z) < DEV_DIST:
            we_clear = all(
                not (c.active and c.direction == 'we' and c.x < 8.0
                     and abs(c.z - LANE_CROSS_A) < 2.0)
                for c in self.vehicles)
            ew_clear = all(
                not (c.active and c.direction == 'ew' and c.x > -8.0
                     and abs(c.z - LANE_CROSS_B) < 2.0)
                for c in self.vehicles)

            if force:
                girar_dcha = self.p_turn_right
                self.p_turn_right = not self.p_turn_right
            elif v.route == 'straight':
                return False
            elif v.route == 'right':
                if not we_clear:
                    return False
                girar_dcha = True
            else:
                if not ew_clear:
                    return False
                girar_dcha = False

            if v.direction == 'ns':
                if girar_dcha:
                    v.direction = 'we'; v.x = 1.5; v.z = LANE_CROSS_A
                    v.rotation = math.pi / 2
                else:
                    v.direction = 'ew'; v.x = -1.5; v.z = LANE_CROSS_B
                    v.rotation = -math.pi / 2
            else:
                if girar_dcha:
                    v.direction = 'ew'; v.x = -1.5; v.z = LANE_CROSS_B
                    v.rotation = -math.pi / 2
                else:
                    v.direction = 'we'; v.x = 1.5; v.z = LANE_CROSS_A
                    v.rotation = math.pi / 2
            if v.waiting:
                v.waiting = False; waited = t - v.wait_start
                v.total_wait += waited; self.stats["total_wait_time"] += waited
            v._apply(); return True

        elif v.direction in ('we', 'ew') and abs(v.x) < DEV_DIST:
            sn_clear = all(
                not (c.active and c.direction == 'sn' and c.z < 8.0
                     and abs(c.x - LANE_MAIN_B) < 2.0)
                for c in self.vehicles)
            ns_clear = all(
                not (c.active and c.direction == 'ns' and c.z > -8.0
                     and abs(c.x - LANE_MAIN_A) < 2.0)
                for c in self.vehicles)

            if force:
                girar_dcha = self.p_turn_right
                self.p_turn_right = not self.p_turn_right
            elif v.route == 'straight':
                return False
            elif v.route == 'right':
                if not sn_clear:
                    return False
                girar_dcha = True
            else:
                if not ns_clear:
                    return False
                girar_dcha = False

            if v.direction == 'we':
                if girar_dcha:
                    v.direction = 'sn'; v.x = LANE_MAIN_B; v.z = 1.5
                    v.rotation = 0.0
                else:
                    v.direction = 'ns'; v.x = LANE_MAIN_A; v.z = -1.5
                    v.rotation = math.pi
            else:
                if girar_dcha:
                    v.direction = 'ns'; v.x = LANE_MAIN_A; v.z = -1.5
                    v.rotation = math.pi
                else:
                    v.direction = 'sn'; v.x = LANE_MAIN_B; v.z = 1.5
                    v.rotation = 0.0
            if v.waiting:
                v.waiting = False; waited = t - v.wait_start
                v.total_wait += waited; self.stats["total_wait_time"] += waited
            v._apply(); return True

        return False

    def _move_vehicles(self, t, dt):
        actives = [v for v in self.vehicles if v.active]

        ns_list = sorted([v for v in actives if v.direction == 'ns'], key=lambda v: v.z)
        sn_list = sorted([v for v in actives if v.direction == 'sn'], key=lambda v: v.z, reverse=True)
        we_list = sorted([v for v in actives if v.direction == 'we'], key=lambda v: v.x, reverse=True)
        ew_list = sorted([v for v in actives if v.direction == 'ew'], key=lambda v: v.x)

        self.stats["queue_ns"] = sum(1 for v in ns_list if v.waiting)
        self.stats["queue_sn"] = sum(1 for v in sn_list if v.waiting)
        self.stats["queue_we"] = sum(1 for v in we_list if v.waiting)
        self.stats["queue_ew"] = sum(1 for v in ew_list if v.waiting)

        for key in ('ns', 'sn', 'we', 'ew'):
            if self.stats[f"queue_{key}"] > self.stats[f"max_queue_{key}"]:
                self.stats[f"max_queue_{key}"] = self.stats[f"queue_{key}"]

        tl_a_go = self.tl_a.allows_passage()
        tl_b_go = self.tl_b.allows_passage()
        intersection_locked = t < self.intersection_busy_until

        # NS: Norte -> Sur (z decreciente)
        for idx, v in enumerate(ns_list):
            car_ahead_z = ns_list[idx - 1].z if idx > 0 else None
            stop_blocked = (not tl_a_go) and (v.z > STOP_Z_N + 0.5)
            car_blocked = car_ahead_z is not None and abs(v.z - car_ahead_z) < SAFE_DIST

            if stop_blocked or car_blocked:
                if not v.waiting:
                    v.waiting = True
                    v.wait_start = t
                if self._try_deviation(v, t, tl_a_go, tl_b_go):
                    continue
            else:
                if v.waiting:
                    v.waiting = False
                    waited = t - v.wait_start
                    v.total_wait += waited
                    self.stats["total_wait_time"] += waited
                if intersection_locked and v.z > STOP_Z_N + 0.5:
                    v.waiting = True; v.wait_start = t; continue
                if abs(v.z) < DEV_DIST and not intersection_locked:
                    if self._try_deviation(v, t, tl_a_go, tl_b_go):
                        self.intersection_busy_until = t + TURN_LOCK_TIME
                        continue
                v.z -= v.speed * dt
                v._apply()

            if v.z <= DESPAWN_Z_S:
                self.stats["completed"] += 1
                v.hide()

        # SN: Sur -> Norte (z creciente)
        for idx, v in enumerate(sn_list):
            car_ahead_z = sn_list[idx - 1].z if idx > 0 else None
            stop_blocked = (not tl_a_go) and (v.z < STOP_Z_S - 0.5)
            car_blocked = car_ahead_z is not None and abs(v.z - car_ahead_z) < SAFE_DIST

            if stop_blocked or car_blocked:
                if not v.waiting:
                    v.waiting = True
                    v.wait_start = t
                if self._try_deviation(v, t, tl_a_go, tl_b_go):
                    continue
            else:
                if v.waiting:
                    v.waiting = False
                    waited = t - v.wait_start
                    v.total_wait += waited
                    self.stats["total_wait_time"] += waited
                if intersection_locked and v.z < STOP_Z_S - 0.5:
                    v.waiting = True; v.wait_start = t; continue
                if abs(v.z) < DEV_DIST and not intersection_locked:
                    if self._try_deviation(v, t, tl_a_go, tl_b_go):
                        self.intersection_busy_until = t + TURN_LOCK_TIME
                        continue
                v.z += v.speed * dt
                v._apply()

            if v.z >= DESPAWN_Z_N:
                self.stats["completed"] += 1
                v.hide()

        # WE: Oeste -> Este (x creciente)
        for idx, v in enumerate(we_list):
            car_ahead_x = we_list[idx - 1].x if idx > 0 else None
            stop_blocked = (not tl_b_go) and (v.x < STOP_X_W - 0.5)
            car_blocked = car_ahead_x is not None and abs(v.x - car_ahead_x) < SAFE_DIST

            if stop_blocked or car_blocked:
                if not v.waiting:
                    v.waiting = True
                    v.wait_start = t
                if self._try_deviation(v, t, tl_a_go, tl_b_go):
                    continue
            else:
                if v.waiting:
                    v.waiting = False
                    waited = t - v.wait_start
                    v.total_wait += waited
                    self.stats["total_wait_time"] += waited
                if intersection_locked and v.x < STOP_X_W - 0.5:
                    v.waiting = True; v.wait_start = t; continue
                if abs(v.x) < DEV_DIST and not intersection_locked:
                    if self._try_deviation(v, t, tl_a_go, tl_b_go):
                        self.intersection_busy_until = t + TURN_LOCK_TIME
                        continue
                v.x += v.speed * dt
                v._apply()

            if v.x >= DESPAWN_X_E:
                self.stats["completed"] += 1
                v.hide()

        # EW: Este -> Oeste (x decreciente)
        for idx, v in enumerate(ew_list):
            car_ahead_x = ew_list[idx - 1].x if idx > 0 else None
            stop_blocked = (not tl_b_go) and (v.x > STOP_X_E + 0.5)
            car_blocked = car_ahead_x is not None and abs(v.x - car_ahead_x) < SAFE_DIST

            if stop_blocked or car_blocked:
                if not v.waiting:
                    v.waiting = True
                    v.wait_start = t
                if self._try_deviation(v, t, tl_a_go, tl_b_go):
                    continue
            else:
                if v.waiting:
                    v.waiting = False
                    waited = t - v.wait_start
                    v.total_wait += waited
                    self.stats["total_wait_time"] += waited
                if intersection_locked and v.x > STOP_X_E + 0.5:
                    v.waiting = True; v.wait_start = t; continue
                if abs(v.x) < DEV_DIST and not intersection_locked:
                    if self._try_deviation(v, t, tl_a_go, tl_b_go):
                        self.intersection_busy_until = t + TURN_LOCK_TIME
                        continue
                v.x -= v.speed * dt
                v._apply()

            if v.x <= DESPAWN_X_W:
                self.stats["completed"] += 1
                v.hide()

    def _check_scenario_switch(self, t):
        if t - self.scene_start >= SCENARIO_DURATION:
            self.scenario = (self.scenario % 3) + 1
            self.scene_start = t
            self.tl_timer = 0.0
            self.tl_phase = 'A_GREEN'
            self.tl_a.set_state('green')
            self.tl_b.set_state('red')
            self.stats = {k: 0 for k in self.stats}
            self.stats["total_wait_time"] = 0.0
            for p in self.pedestrians:
                p.reset()
            self.pedestrian_waiting = False
            self.ped_btn_timer = random.uniform(15, 30)
            self.last_ped_btn = t
            self._print_scenario()

    def _print_scenario(self):
        sc = SCENARIOS[self.scenario]
        print(f"\n{sc['color']}{'-' * 60}")
        print(f"  >>  ESCENARIO {self.scenario}: {sc['name']}")
        print(f"  {sc['description']}")
        print(f"  Llegada principal : {sc['arrival_main'] * 60:.0f} veh/min (ambos sentidos)")
        print(f"  Llegada cruce     : {sc['arrival_cross'] * 60:.0f} veh/min (ambos sentidos)")
        print(f"  Verde principal   : {sc['green_main']:.0f}s")
        print(f"  Verde cruce       : {sc['green_cross']:.0f}s")
        print(f"{'-' * 60}\033[0m")

    def _print_stats(self, t):
        if t - self.last_print < 10.0:
            return
        self.last_print = t
        sc = SCENARIOS[self.scenario]

        completed = max(1, self.stats["completed"])
        avg_wait = self.stats["total_wait_time"] / completed
        lam_main = sc["arrival_main"]
        L_theory = lam_main * avg_wait

        active = sum(1 for v in self.vehicles if v.active)
        q_ns = self.stats["queue_ns"]
        q_sn = self.stats["queue_sn"]
        q_we = self.stats["queue_we"]
        q_ew = self.stats["queue_ew"]

        print(f"\n{'-' * 60}")
        print(f"  T={t:.0f}s  |  Escenario: {sc['name']}  |  Fase: {self.tl_phase}")
        print(f"  Vehiculos totales : {self.stats['total_vehicles']}")
        print(f"  Completados       : {self.stats['completed']}")
        print(f"  Activos ahora     : {active}")
        print(f"  Cola NS (N->S)    : {q_ns}  (max: {self.stats['max_queue_ns']})")
        print(f"  Cola SN (S->N)    : {q_sn}  (max: {self.stats['max_queue_sn']})")
        print(f"  Cola WE (O->E)    : {q_we}  (max: {self.stats['max_queue_we']})")
        print(f"  Cola EW (E->O)    : {q_ew}  (max: {self.stats['max_queue_ew']})")
        print(f"  Espera promedio   : {avg_wait:.1f}s")
        print(f"  L (Little's Law)  : {L_theory:.2f} veh promedio en sistema")

    def run(self):
        self.setup()
        self.last_t = 0.0

        while self.sv.step(self.ts) != -1:
            t = self.sv.getTime()
            dt = (t - self.last_t) if self.last_t > 0 else self.ts / 1000.0
            dt = min(dt, 0.1)
            self.last_t = t

            sc = SCENARIOS[self.scenario]
            self._handle_keys(t)
            self._check_scenario_switch(t)
            self._update_traffic_light(t, dt, sc)
            self.tl_a.update_flash(dt)
            self.tl_b.update_flash(dt)
            self._update_pedestrians(t, dt)
            self._spawn_vehicles(t, sc)
            self._spawn_motorcycles(t, sc)
            self._spawn_fast_vehicles(t, sc)
            self._move_vehicles(t, dt)
            self._move_motorcycles(t, dt)
            self._move_fast_vehicles(t, dt)
            self._print_stats(t)


if __name__ == "__main__":
    sim = TrafficSimulation()
    sim.run()
