# Simulacion de Flujo de Transito - Webots

Simulacion de trafico urbano con 4 semaforos sincronizados, sistema HAWK peatonal, giros basados en ruta, bloqueo de interseccion, 3 escenarios comparativos y entorno nocturno con cielo estrellado.

---

## Estructura del proyecto

```
traffic_sim/
├── worlds/
│   └── traffic_simulation.wbt       ← Abrir en Webots
├── controllers/
│   └── traffic_supervisor/
│       └── traffic_supervisor.py    ← Supervisor principal
├── Dockerfile                       ← Para webots.cloud
├── webots.yaml                      ← Configuracion webots.cloud
└── README.md
```

---

## Como abrir en Webots

1. Abre **Webots** (R2025a o superior)
2. `File > Open World` > selecciona `traffic_simulation.wbt`
3. Presiona **Play**
4. Tecla **P**: fuerza giro del vehiculo mas cercano
5. Tecla **Q**: salir

---

## Escenarios automaticos (90s cada uno)

| # | Nombre     | Veh/min principal | Verde ppal | Resultado      |
|---|------------|-------------------|------------|----------------|
| 1 | Normal     | 10                | 30s        | Trafico fluido |
| 2 | Hora Pico  | 22                | 30s        | Congestion     |
| 3 | Optimizado | 22                | 50s        | Descongestion  |

Rotan automaticamente cada 90 segundos. Arranca en escenario 1.

---

## Controles

| Tecla | Accion                             |
|-------|------------------------------------|
| P     | Fuerza giro del vehiculo mas proximo |
| Q     | Cierra la simulacion               |

---

## Flota de vehiculos

| Tipo          | Cantidad | Velocidad (x MAX_SPEED) | Spawn |
|---------------|----------|------------------------|-------|
| Autos         | 40       | 0.85-1.0               | cada ~1.8s (ppal), ~3.6s (cruce) |
| Motos         | 5        | 1.2-1.5                | cada 4s |
| Camiones      | 2        | 1.5-1.8                | cada 6s |
| Buses         | 2        | 1.5-1.8                | cada 6s |
| Peatones      | 4        | -                      | llamada por boton |

MAX_SPEED = 40 (~144 km/h efectivos). Los vehiculos eligen ruta al aparecer: 60% recto, 20% derecha, 20% izquierda.

---

## Estadisticas en consola (cada 10s)

```
──────────────────────────────────────────────────────────
  T=50s  |  Escenario: HORA PICO  |  Fase: A_GREEN
  Vehiculos totales : 38
  Completados       : 21
  Activos ahora     : 17
  Cola principal    : 8  (max: 12)
  Cola cruce        : 3  (max: 5)
  Espera promedio   : 18.4s
  L (Little's Law)  : 6.72 veh promedio en sistema
──────────────────────────────────────────────────────────
```

---

## Layout del mundo

```
          Norte (z=+95, spawn)
               ↑
   [edificios] | [edificios]
  ─────────────┼────────────  ← cruce (eje X, 4 semaforos)
   [edificios] | [edificios]
               ↓
          Sur (z=-95, despawn)

  Oeste →  eje X  → Este
  (x=-95 spawn)   (x=+95 despawn)
```

**Pareja A** (TL_A_1 Noroeste + TL_A_2 Sureste): controla eje Z (Norte-Sur)  
**Pareja B** (TL_B_1 Suroeste + TL_B_2 Noreste): controla eje X (Este-Oeste)

Secuencia HAWK: Verde → Amarillo → Amarillo HAWK → Advertencia → Rojo fijo → Rojo intermitente → Verde.

---

## Escenario

- **200m** de calle en cada direccion (spawn/despawn en ±95)
- **44 edificios**, **94 arboles**, **40 farolas**, **120 marcas viales**
- **100 estrellas** + **1 luna** (entorno nocturno)
- **4 cruces peatonales** con boton pulsador
- Giro bloquea interseccion 2.5s (`TURN_LOCK_TIME`)
- Autos esperan en linea de parada (±5.2) si el semaforo esta en rojo o la interseccion ocupada

---

## Personalizacion

En `traffic_supervisor.py`:

```python
MAX_SPEED = 40.0          # Velocidad base (m/s)
SCENARIOS = {
    2: {
        "arrival_main":  22 / 60,   # vehiculos/segundo via principal
        "green_main":    30.0,      # segundos en verde
        ...
    }
}
SCENARIO_DURATION = 90.0  # segundos por escenario
```

---

## Despliegue en webots.cloud

1. Sube el proyecto a GitHub
2. Agrega `Dockerfile` y `webots.yaml` (ya incluidos)
3. Ve a https://webots.cloud > Add a new simulation
4. Pega la URL de `traffic_simulation.wbt` en GitHub

---

## Requisitos

- Webots R2025a o superior
- Python 3.x (incluido en Webots)
- No se requieren librerias externas
- Conexion a internet para cargar protos (BmwX5Simple, MotorbikeSimple, TruckSimple, BusSimple, Pedestrian, SimpleBuilding)
