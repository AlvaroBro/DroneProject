# Marco Project - Sistema de Drones Autónomos

Proyecto para simulación y control de drones autónomos enfocado en mapeo de áreas y navegación con evitación de obstáculos.

## 🏗️ Arquitectura

```
marco_project/
├── config/                 # Configuraciones (autocontenido)
│   ├── scene_px4_sitl.jsonc
│   └── robot_quadrotor_px4.jsonc
│
├── core/                   # Librería reutilizable
│   ├── drone.py           # 🎮 DroneController (AirSim + PX4 unificado)
│   ├── navigation.py      # 🧭 NavigationController + SimpleAvoidance
│   ├── mission.py         # 📋 MissionExecutor (orquestación)
│   ├── lidar.py           # 📡 LidarProcessor (radar 4 sectores)
│   ├── coverage.py        # Cálculos de cobertura, GSD, footprints
│   ├── flight_planner.py  # Generación de rutas (lawn-mower, etc.)
│   ├── camera.py          # Gestión de captura de imágenes
│   ├── gimbal.py          # Control de gimbal (software/2 ejes)
│   ├── visualization.py   # Generación de mapas HTML
│   ├── telemetry.py       # Funciones de telemetría
│   ├── detection.py       # Detección de objetos con YOLO
│   └── streaming.py       # Streaming de video a QGroundControl
│
├── missions/              # Misiones de vuelo
│   ├── area_coverage.py   # Cobertura simple (sin evitación)
│   └── area_coverage_with_avoidance.py  # ⭐ Cobertura CON evitación
│
├── experiments/           # Scripts de prueba
│   ├── test_mission_v2.py     # ⭐ Misión modular con evitación
│   ├── test_flight_plan.py    # Plan de vuelo simple (sin evitación)
│   └── ... (otros experimentos: gimbal, telemetry, yolo, etc.)
│
├── tools/                 # Herramientas auxiliares
│   └── map_viewer.py      # 🗺️ Visualizador de mapas HTML
│
└── output/                # Salida de misiones (se crea automáticamente)
```

## 🖥️ Entorno de Simulación

Arquitectura del sistema de simulación SITL (Software-in-the-Loop) para desarrollo y pruebas.

### Componentes del sistema

| Componente | Entorno | Descripción |
|------------|---------|-------------|
| **Project AirSim** | Windows | Simulador 3D sobre Unreal Engine 5.2 |
| **PX4 SITL** | WSL2/Ubuntu | Autopiloto ejecutándose en modo simulación |
| **Scripts Python** | Windows | Control autónomo via MAVSDK |
| **QGroundControl** | Windows | Monitorización y configuración |

### Arquitectura de conexiones

El sistema funciona mediante tres flujos de datos independientes:

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                              WINDOWS                                         │
│                                                                              │
│  ┌──────────────────┐     ┌──────────────────┐     ┌──────────────────┐    │
│  │  Project AirSim  │     │  Scripts Python  │     │  QGroundControl  │    │
│  │  (Unreal Engine) │     │  (MAVSDK)        │     │  (monitorización)│    │
│  └────────┬─────────┘     └────────┬─────────┘     └────────┬─────────┘    │
│           │                        │                        │               │
│           │ TCP 4560               │ UDP 14580              │ UDP 14550     │
│           │ (física)               │ (control)              │ (telemetría)  │
└───────────┼────────────────────────┼────────────────────────┼───────────────┘
            │                        │                        │
════════════╪════════════════════════╪════════════════════════╪═══════════════
            │              vEthernet (WSL)                    │
            │                        │                        │
┌───────────┼────────────────────────┼────────────────────────┼───────────────┐
│           ▼                        ▼                        │               │
│  ┌─────────────────────────────────────────────────────────────────────┐   │
│  │                           PX4 SITL                                   │   │
│  │                                                                      │   │
│  │   ┌─────────────────┐  ┌─────────────────┐  ┌─────────────────┐    │   │
│  │   │ Simulator API   │  │ Onboard API     │  │ GCS API         │    │   │
│  │   │ (recibe física) │  │ (recibe cmds)   │  │ (envía telem)   │    │   │
│  │   │ Puerto 4560     │  │ Puerto 14580    │  │ Puerto 18570    │    │   │
│  │   └─────────────────┘  └─────────────────┘  └─────────────────┘    │   │
│  └─────────────────────────────────────────────────────────────────────┘   │
│                                                                              │
│                              WSL2 (Ubuntu)                                   │
└──────────────────────────────────────────────────────────────────────────────┘
```

#### Flujo 1: Simulación de física (TCP 4560)

- **Comunicación**: PX4 (cliente) ↔ AirSim (servidor)
- **Función**: AirSim simula la física del dron. PX4 envía comandos de motor, AirSim responde con datos de sensores (IMU, GPS, barómetro, etc.)
- **Configuración**: `robot_quadrotor_px4.jsonc` → `"tcp-port": 4560`

#### Flujo 2: Control autónomo (UDP 14580)

- **Comunicación**: Scripts Python (cliente) → PX4 (servidor)
- **Función**: Envío de comandos de misión (arm, takeoff, goto, offboard setpoints)
- **Configuración**: PX4 abre este puerto automáticamente con modo `onboard`
- **Conexión MAVSDK**: `udp://<IP_WSL>:14580`

#### Flujo 3: Telemetría GCS (UDP 14550/18570)

- **Comunicación**: PX4 (emisor) → QGroundControl (receptor)
- **Función**: Flujo de telemetría para visualización (posición, actitud, estado)
- **Nota**: Puede requerir configuración adicional para atravesar WSL2

### Configuración crítica: AirSim como "esclavo de física"

Para evitar conflictos, AirSim debe configurarse para **no** intentar controlar el dron via MAVLink. Solo debe simular la física.

**Configuración correcta en `robot_quadrotor_px4.jsonc`:**

```jsonc
"controller": {
  "id": "PX4_Controller",
  "type": "px4-api",
  "px4-settings": {
    "lock-step": true,
    "use-serial": false,
    "use-tcp": true,
    "tcp-port": 4560,
    "local-host-ip": "172.20.xxx.xxx"  // IP del adaptador vEthernet (WSL)
  }
}
```

**Claves que NO deben estar** (causarían conflictos):
- `control-ip-address` / `control-port`
- `qgc-host-ip` / `qgc-port`

### Obtener la IP de Windows para WSL

La IP del adaptador `vEthernet (WSL)` es necesaria para que PX4 (en WSL) se conecte a AirSim (en Windows):

```powershell
# En PowerShell (Windows)
ipconfig | findstr "vEthernet"
# Buscar la IPv4 del adaptador "vEthernet (WSL)"
```

Esta IP debe configurarse en:
1. `robot_quadrotor_px4.jsonc` → `"local-host-ip"`
2. Scripts Python → `wsl_ip` en `ConnectionConfig`

### Secuencia de arranque

El orden de inicio es crítico para evitar condiciones de carrera:

| Paso | Acción | Verificación |
|------|--------|--------------|
| 1️⃣ | **Iniciar Unreal Engine** (Play) | El mundo virtual debe existir primero |
| 2️⃣ | **Iniciar PX4 SITL** en WSL | Esperar: `Simulator connected` y `Ready for takeoff!` |
| 3️⃣ | **Iniciar QGroundControl** | Debe mostrar el dron en el mapa |
| 4️⃣ | **Ejecutar script Python** | Después de que PX4 esté listo |

**Comandos de arranque PX4:**

```bash
# En WSL
cd ~/PX4-Autopilot
make px4_sitl_default none_iris
```

### Parámetros PX4 relevantes

| Parámetro | Valor | Descripción |
|-----------|-------|-------------|
| `MPC_XY_CRUISE` | 5.0 | Velocidad de crucero horizontal (m/s) |
| `MPC_Z_VEL_MAX_UP` | 3.0 | Velocidad máxima de ascenso (m/s) |
| `MPC_Z_VEL_MAX_DN` | 1.5 | Velocidad máxima de descenso (m/s) |
| `NAV_RCL_ACT` | 0 | Acción en pérdida de RC (0=disabled) |
| `NAV_DLL_ACT` | 0 | Acción en pérdida de datalink (0=disabled) |

### Problemas conocidos y soluciones

#### No se puede armar después de un vuelo

**Problema**: PX4 queda en estado "post-vuelo" que impide nuevo armado.

**Solución**: Reiniciar PX4 SITL completamente entre pruebas.

#### Fallo de armado aleatorio ("GPS fix too low")

**Problema**: El script intenta armar antes de que el GPS esté listo.

**Solución**: Añadir pausa después de confirmar GPS:
```python
await drone.wait_for_gps()
await asyncio.sleep(2)  # Esperar estabilización
await drone.arm()
```

#### QGroundControl no conecta

**Problema**: Aislamiento de red WSL2 impide que la telemetría llegue a Windows. PX4 envía broadcast pero no atraviesa la barrera de red virtual.

**Solución**: Modificar `px4-rc.mavlink` para forzar el destino de telemetría a la IP de Windows.

**Archivo**: `~/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink`

**Cambio requerido** (línea 14):

```bash
# ANTES (original):
mavlink start -x -u $udp_gcs_port_local -r 4000000 -f

# DESPUÉS (con destino forzado a Windows):
mavlink start -x -u $udp_gcs_port_local -r 4000000 -f -t 172.20.240.1
```

Donde `172.20.240.1` es la IP del adaptador `vEthernet (WSL)` de Windows (ajustar según tu sistema).

**⚠️ Importante**: Después de modificar este archivo, es necesario recompilar PX4:

```bash
cd ~/PX4-Autopilot
make px4_sitl_default
```

**Alternativas** si no se quiere modificar PX4:
1. Configurar QGC para conectar activamente: `Comm Links > Add > UDP > Server` apuntando a la IP de WSL
2. Usar `mavlink-router` para reenviar tráfico entre interfaces

#### AirSim y scripts compiten por control

**Problema**: Comportamiento errático porque AirSim intenta enviar comandos MAVLink.

**Solución**: Eliminar configuración de control MAVLink en `.jsonc` (ver sección anterior).

### Puertos de referencia

| Puerto | Protocolo | Dirección | Uso |
|--------|-----------|-----------|-----|
| 4560 | TCP | AirSim ← PX4 | Simulación de física |
| 14540 | UDP | Scripts → PX4 | MAVSDK (algunos configs) |
| 14550 | UDP | QGC ← PX4 | Telemetría GCS |
| 14580 | UDP | Scripts → PX4 | Control Onboard/Offboard |
| 18570 | UDP | GCS link local | Telemetría (configurable) |

## 🔧 Compilación de Project AirSim desde Código Fuente

Esta sección documenta el proceso de compilación y los problemas comunes. Para instrucciones oficiales, consultar la documentación de Project AirSim.

### Requisitos de compilación

| Componente | Versión requerida | Notas |
|------------|-------------------|-------|
| **Sistema Operativo** | Windows 10/11 | |
| **Visual Studio** | 2022 | Con carga de trabajo "Desarrollo de juegos con C++" |
| **Toolchain MSVC** | v14.34 (VS 17.4) | Instalar como componente individual |
| **Unreal Engine** | 5.2.x | ⚠️ Versiones 5.4+ no son compatibles |

### Problemas conocidos y soluciones

#### Error: `UE_ROOT environment variable is not set`

**Causa**: El sistema de compilación (Unreal Build Tool) necesita saber dónde está instalado Unreal Engine.

**Solución**:
1. Crear variable de entorno **del sistema** (no de usuario):
   - Nombre: `UE_ROOT`
   - Valor: `C:\Program Files\Epic Games\UE_5.2` (ajustar según instalación)
2. **Reiniciar la terminal** (obligatorio para que cargue la nueva variable)

#### Errores de compilación con UE 5.4+ (`bStrictConformanceMode`, etc.)

**Causa**: Project AirSim está escrito para C++17. UE 5.4+ usa C++20 por defecto y tiene cambios de API incompatibles.

**Solución**: Usar Unreal Engine 5.2.x. Desinstalar versiones más recientes si es necesario y actualizar `UE_ROOT`.

#### Error: `__has_feature is not defined` (con UE 5.2)

**Causa**: Aunque el motor es compatible, el toolchain de MSVC instalado por defecto en VS 2022 es demasiado moderno para UE 5.2.

**Solución en 2 pasos**:

**Paso 1**: Instalar toolchain compatible
1. Abrir **Visual Studio Installer**
2. Click en **Modificar** en VS 2022
3. Ir a **Componentes individuales**
4. Buscar e instalar: `MSVC v143 - VS 2022 C++ x64/x86 build tools (v14.34-17.4)`

**Paso 2**: Forzar a UBT a usar ese toolchain

Crear el archivo `%appdata%\Unreal Engine\UnrealBuildTool\BuildConfiguration.xml`:

```xml
<?xml version="1.0" encoding="utf-8" ?>
<Configuration xmlns="https://www.unrealengine.com/BuildConfiguration">
    <WindowsPlatform>
        <CompilerVersion>14.34.31933</CompilerVersion>
    </WindowsPlatform>
</Configuration>
```

Este archivo fuerza a Unreal Build Tool a ignorar compiladores más nuevos.

#### Errores con `vcvars64.bat`

**Causa**: Ejecutar scripts de configuración del compilador en terminal estándar es problemático.

**Solución**: Usar siempre el **"Símbolo del sistema para desarrolladores de VS 2022"** (Developer Command Prompt). Este terminal ya tiene todas las variables de entorno configuradas correctamente.

### Proceso de compilación

Una vez resueltos los prerrequisitos:

```bash
# 1. Abrir "Símbolo del sistema para desarrolladores de VS 2022"
#    (NO PowerShell ni CMD normal)

# 2. Navegar al repositorio
cd C:\ruta\a\ProjectAirSim

# 3. Compilar todo (limpieza + libs + tests + plugin + empaquetado)
build.cmd all
```

El proceso tarda bastante tiempo. El resultado final es un ejecutable en `packages/`.

### Lista de verificación rápida

Para compilar en una máquina nueva:

1. Visual Studio 2022 con "Desarrollo de juegos con C++"
2. Componente individual: MSVC v14.34 instalado
3. Unreal Engine 5.2.x instalado
4. Variable de entorno `UE_ROOT` apuntando a UE 5.2
5. `BuildConfiguration.xml` creado con versión 14.34
6. Usar "Developer Command Prompt for VS 2022"
7. Ejecutar `build.cmd all`

## 🚀 Modos de Vuelo

### Modo 1: `goto_location()` (Simple)
```python
# PX4 decide la trayectoria
await drone.fly_to_ned(north=100, east=50, altitude=10)
```
- ✅ Simple de usar
- ❌ **SIN evitación de obstáculos**
- Usado en: `area_coverage.py`, `test_flight_plan.py`

### Modo 2: Offboard + Velocity Setpoints (Avanzado)
```python
# Nosotros controlamos la velocidad
await drone.start_offboard()
await drone.set_velocity_ned(vel_n=2.0, vel_e=0.0, vel_d=0.0, yaw=0.0)
```
- ✅ Control total de velocidad
- ✅ **Evitación de obstáculos funciona**
- ✅ Movimiento fluido
- Usado en: `test_mission_v2.py`

### ⚠️ Nota sobre PX4 Collision Prevention

PX4 tiene un sistema nativo de Collision Prevention (parámetros `CP_DIST`, `CP_GO_NO_DATA`, etc.), pero:

- **Solo funciona en modo Position Control manual** (con joystick/RC)
- **NO funciona con Offboard ni goto_location**

**¿Por qué?** El módulo `CollisionPrevention` de PX4 está integrado únicamente en `FlightTaskManualPosition` 
(ver `PX4-Autopilot/src/modules/flight_mode_manager/tasks/ManualPosition/FlightTaskManualPosition.hpp` línea ~71).

Cuando usamos Offboard mode, PX4 ejecuta los setpoints que le enviamos **directamente**, sin pasarlos por CollisionPrevention.

Por eso implementamos nuestra propia evitación en `SimpleAvoidance` usando datos LiDAR de AirSim.

## 🛡️ Sistema de Evitación de Obstáculos

### Configuración

```python
from marco_project.core.navigation import AvoidanceConfig, StuckAction

config = AvoidanceConfig(
    # Distancias de detección
    emergency_distance=1.5,    # PARAR
    danger_distance=4.0,       # Esquivar
    warning_distance=10.0,     # Reducir velocidad
    safe_distance=15.0,        # Velocidad completa
    
    # Preferencias de esquiva
    prefer_lateral=True,              # Priorizar lateral sobre subir
    lateral_max_deviation=20.0,       # Máximo desplazamiento lateral (m)
    max_altitude_deviation=10.0,      # Máximo que puede subir (m)
    
    # Recuperación
    return_to_target_altitude=True,   # Volver a altitud objetivo
    
    # Comportamiento si se queda stuck
    on_stuck_action=StuckAction.HOVER  # HOVER, LAND, RTL
)
```

### Comportamiento

| Zona | Distancia | Acción |
|------|-----------|--------|
| SAFE | > 15m | Velocidad completa |
| WARNING | 10-15m | Reducir velocidad proporcionalmente |
| DANGER | 4-10m | Esquivar (lateral o subir) |
| EMERGENCY | < 1.5m | PARAR completamente |

### Características avanzadas

- **Prioridad configurable**: lateral vs altitud
- **Límites de desviación**: no se aleja infinitamente
- **Recuperación automática**: vuelve a altitud objetivo
- **Anti-orbiting**: mantiene maniobra 2s mínimo para "pasar" obstáculos
- **Detección de STUCK**: timeout configurable

## 📦 Componentes Principales

Todos los módulos reutilizables del proyecto están en `core/`. Aquí se documenta cada clase disponible.

---

### 🎮 `drone.py` - Control unificado del dron

| Clase | Descripción |
|-------|-------------|
| `ConnectionConfig` | Dataclass con parámetros de conexión (scene_file, wsl_ip, px4_port) |
| `DroneController` | **Clase principal**. Unifica AirSim + PX4 en una sola interfaz |

**DroneController** - Métodos principales:
```python
from marco_project.core.drone import DroneController, ConnectionConfig

drone = DroneController(config)
await drone.connect()           # Conecta a AirSim y PX4
await drone.arm()               # Arma motores
await drone.takeoff(10.0)       # Despega a altura especificada
await drone.fly_to_ned(n, e, d) # Vuela a posición (modo goto_location)
await drone.start_offboard()    # Activa modo Offboard
await drone.set_velocity_ned(vn, ve, vd, yaw)  # Envía setpoint de velocidad
await drone.hover()             # Mantiene posición actual
await drone.stop_offboard()     # Desactiva Offboard
await drone.return_to_launch()  # RTL
await drone.land()              # Aterriza
await drone.disarm()            # Desarma
await drone.get_position()      # Obtiene posición actual (dict)
await drone.get_heading()       # Obtiene heading en grados
```

---

### 🧭 `navigation.py` - Navegación y evitación

| Clase | Descripción |
|-------|-------------|
| `Waypoint` | Dataclass para waypoints (north, east, name) |
| `Position` | Dataclass para posición (north, east, alt, lat, lon) |
| `VelocityCommand` | Resultado de navegación (vel_north/east/down, yaw, state, is_stuck) |
| `AvoidanceConfig` | Configuración de evitación (distancias, preferencias, límites) |
| `StuckAction` | Enum: HOVER, LAND, RTL |
| `PathReturnMode` | Enum: DIRECT, SAFE |
| `NavigationState` | Enum: CRUISING, TURNING, AVOIDING, EMERGENCY, STUCK, ARRIVED |
| `AvoidanceStrategy` | Clase abstracta base para estrategias de evitación |
| `SimpleAvoidance` | **Implementación principal** de evitación por zonas |
| `NavigationConfig` | Configuración del controlador (speeds, tolerances) |
| `NavigationController` | **Orquestador** que calcula velocidades hacia waypoints |

**Uso típico:**
```python
from marco_project.core.navigation import (
    NavigationController, SimpleAvoidance, AvoidanceConfig, Waypoint
)

config = AvoidanceConfig(danger_distance=4.0, prefer_lateral=True)
avoidance = SimpleAvoidance(config)
navigator = NavigationController(avoidance=avoidance)
navigator.set_mission_altitude(10.0)

# En el loop:
cmd = navigator.compute(waypoint, position, heading, radar_data)
# cmd.state indica CRUISING, AVOIDING, EMERGENCY, etc.
```

---

### 📋 `mission.py` - Orquestación de misiones

| Clase | Descripción |
|-------|-------------|
| `VehicleProtocol` | Protocol (duck typing) que define la interfaz del vehículo |
| `MissionState` | Enum: IDLE, PREFLIGHT, ARMED, TAKEOFF, NAVIGATING, RTL, LANDING, COMPLETE, ERROR |
| `MissionConfig` | Configuración de misión (altitud, rate, callbacks) |
| `MissionStats` | Estadísticas de misión (duración, waypoints, maniobras) |
| `MissionPlan` | Plan de misión (lista de waypoints) |
| `MissionExecutor` | **Ejecutor principal** que gestiona el ciclo de vida completo |

**MissionExecutor** maneja automáticamente:
- Preflight checks
- Armado y despegue
- Navegación waypoint a waypoint con evitación
- Callbacks en cada waypoint (para captura de imágenes, etc.)
- RTL y aterrizaje
- Manejo de estados STUCK

```python
from marco_project.core.mission import MissionExecutor, MissionConfig, MissionPlan

config = MissionConfig(
    takeoff_altitude=10.0,
    navigation_rate_hz=10.0,
    on_waypoint_reached=my_callback  # async callback
)
executor = MissionExecutor(drone, navigator, config)
stats = await executor.execute(mission_plan)
```

---

### 📡 `lidar.py` - Procesamiento LiDAR

| Clase | Descripción |
|-------|-------------|
| `AlertLevel` | Enum: SAFE, WARNING, DANGER, EMERGENCY |
| `LidarConfig` | Configuración (max_range, num_sectors, alert_thresholds) |
| `SectorData` | Datos de un sector (distance, alert_level, point_count) |
| `RadarData` | Datos de los 4 sectores (front, left, right, back) |
| `LidarProcessor` | **Procesador principal** de nube de puntos → radar 4 sectores |
| `RadarDisplay` | Visualización ASCII del radar en consola |

```python
from marco_project.core.lidar import LidarProcessor

lidar = LidarProcessor()
drone.airsim_client.subscribe(
    drone.airsim_drone.sensors["lidar1"]["lidar"],
    lidar.on_lidar_data
)

radar = lidar.get_radar_data()  # RadarData con front, left, right, back
print(f"Frente: {radar.front.distance}m ({radar.front.alert_level.name})")
```

---

### 📷 `camera.py` - Captura de imágenes

| Clase | Descripción |
|-------|-------------|
| `ImageMetadata` | Dataclass con metadatos de imagen (waypoint, coords, heading, GSD) |
| `CameraManager` | Gestiona captura de frames con metadatos |
| `MissionRecorder` | Graba metadatos de misión completa a JSON |

```python
from marco_project.core.camera import CameraManager, MissionRecorder

camera = CameraManager()
drone.airsim_client.subscribe(cam_topic, camera.on_frame_received)

# Capturar imagen con metadatos
metadata = camera.save_image(output_dir, waypoint_num, position, heading)

# Grabar misión completa
recorder = MissionRecorder(output_dir)
recorder.start()
recorder.add_image(metadata)
recorder.save()  # Genera mission_metadata.json
```

---

### 📐 `coverage.py` - Cálculos fotogramétricos

| Clase | Descripción |
|-------|-------------|
| `CameraParams` | Parámetros de cámara (FOV, resolución) |
| `CoverageParams` | Parámetros de overlap |
| `CoverageCalculator` | Calculadora de cobertura, GSD, footprints |

**Funciones standalone** también disponibles: `calculate_ground_coverage()`, `calculate_gsd()`, `calculate_footprint_corners()`, etc.

```python
from marco_project.core.coverage import CameraParams, CoverageCalculator

camera = CameraParams.from_horizontal_fov(90, 1280, 720)
calc = CoverageCalculator(camera)

coverage_w, coverage_h = calc.ground_coverage(altitude=50)  # metros
gsd = calc.gsd_cm(altitude=50)  # cm/pixel
altitude = calc.altitude_for_gsd(target_gsd_cm=5)  # metros necesarios
corners = calc.footprint_corners(lat, lon, alt, heading)  # 4 esquinas geo
```

---

### 🗺️ `flight_planner.py` - Planificación de rutas

| Clase | Descripción |
|-------|-------------|
| `Area` | Define área rectangular (origin, size en metros NED) |
| `FlightParams` | Parámetros de vuelo (altitude, overlaps) |
| `FlightPlanner` | Genera rutas de cobertura (lawn-mower pattern) |

```python
from marco_project.core.flight_planner import FlightPlanner, Area, FlightParams

area = Area(origin_n=0, origin_e=0, size_n=100, size_e=100)
params = FlightParams(altitude=50, overlap_frontal=0.3, overlap_lateral=0.3)

planner = FlightPlanner(camera_params)
waypoints = planner.generate_lawnmower(area, params)  # Lista de (north, east)
info = planner.estimate_mission(area, params)  # Dict con estadísticas
planner.print_mission_analysis(area, params)  # Imprime análisis detallado
```

---

### 🎥 `gimbal.py` - Control de gimbal

| Clase | Descripción |
|-------|-------------|
| `GimbalState` | Estado actual del gimbal (pitch, roll, yaw) |
| `GimbalController` | **Clase abstracta** base para controladores |
| `SoftwareGimbal` | **Gimbal por software** usando quaterniones (evita gimbal lock) |
| `MAVLinkGimbal` | Gimbal físico via MAVLink (futuro) |

**Funciones de quaterniones** incluidas: `quat_multiply()`, `quat_from_euler()`, `quat_to_euler()`, etc.

```python
from marco_project.core.gimbal import SoftwareGimbal

gimbal = SoftwareGimbal(drone, "DownCamera")
gimbal.enable_stabilization(roll=True, pitch=True, yaw=False)

# En el loop:
gimbal.update()  # Compensa movimiento del dron

# O control manual:
gimbal.set_orientation(pitch=-45, yaw=30)
```

---

### 🔍 `detection.py` - Detección de objetos

| Clase | Descripción |
|-------|-------------|
| `Detection` | Dataclass de detección (class_id, class_name, confidence, bbox) |
| `YoloDetector` | Detector usando modelos YOLO (Ultralytics) |
| `FrameBuffer` | Buffer thread-safe para frames de múltiples cámaras |
| `FPSCounter` | Contador de FPS |

```python
from marco_project.core.detection import YoloDetector

detector = YoloDetector(model_name="yolo11n.pt", confidence_threshold=0.5)
detections, annotated_frame = detector.process_frame(frame)

for det in detections:
    print(f"{det.class_name}: {det.confidence:.2f} @ {det.bbox}")
```

---

### 📺 `streaming.py` - Video streaming

| Clase | Descripción |
|-------|-------------|
| `StreamConfig` | Configuración (IP, puerto, FPS, resolución, codec) |
| `VideoStreamer` | Transmite video a QGroundControl via FFmpeg/RTP |

```python
from marco_project.core.streaming import VideoStreamer, StreamConfig

streamer = VideoStreamer(StreamConfig(udp_port=5600))
if streamer.start():
    drone.airsim_client.subscribe(cam_topic, streamer.on_frame)
    # ... QGC recibe video en UDP 5600 ...
    streamer.stop()
```

---

### 📊 `telemetry.py` - Telemetría

| Clase | Descripción |
|-------|-------------|
| `TelemetryData` | Dataclass con todos los datos de telemetría |
| `TelemetryCollector` | Recolector thread-safe de múltiples sensores |
| `TelemetryDisplay` | Visualización de telemetría en consola |

**Funciones útiles**: `quaternion_to_yaw_degrees()`, `quaternion_to_euler_degrees()`

```python
from marco_project.core.telemetry import TelemetryCollector

collector = TelemetryCollector()
drone.airsim_client.subscribe(gps_topic, collector.on_gps)
drone.airsim_client.subscribe(imu_topic, collector.on_imu)

data = collector.get_data()  # TelemetryData con lat, lon, heading, etc.
```

---

### 🗺️ `visualization.py` - Mapas HTML

| Clase | Descripción |
|-------|-------------|
| `MissionMapGenerator` | Genera mapas Folium interactivos desde metadatos de misión |

```python
from marco_project.core.visualization import MissionMapGenerator

generator = MissionMapGenerator()
html_path = generator.generate_from_metadata("output/mission_20241224/")
generator.open_in_browser(html_path)
```

---

### Resumen de clases por archivo

| Archivo | Clases principales | Clases auxiliares |
|---------|-------------------|-------------------|
| `drone.py` | `DroneController` | `ConnectionConfig` |
| `navigation.py` | `NavigationController`, `SimpleAvoidance` | `Waypoint`, `Position`, `VelocityCommand`, `AvoidanceConfig` |
| `mission.py` | `MissionExecutor` | `MissionConfig`, `MissionPlan`, `MissionStats`, `MissionState` |
| `lidar.py` | `LidarProcessor` | `RadarData`, `SectorData`, `LidarConfig`, `RadarDisplay` |
| `camera.py` | `CameraManager`, `MissionRecorder` | `ImageMetadata` |
| `coverage.py` | `CoverageCalculator` | `CameraParams`, `CoverageParams` |
| `flight_planner.py` | `FlightPlanner` | `Area`, `FlightParams` |
| `gimbal.py` | `SoftwareGimbal` | `GimbalState`, `GimbalController`, `MAVLinkGimbal` |
| `detection.py` | `YoloDetector` | `Detection`, `FrameBuffer`, `FPSCounter` |
| `streaming.py` | `VideoStreamer` | `StreamConfig` |
| `telemetry.py` | `TelemetryCollector` | `TelemetryData`, `TelemetryDisplay` |
| `visualization.py` | `MissionMapGenerator` | - |

## 🎯 Misiones

### Cobertura de Área (sin evitación)
```bash
python marco_project/missions/area_coverage.py
```
- Usa `goto_location()` (PX4 controla trayectoria)
- Para espacios abiertos sin obstáculos
- Ejemplo didáctico del modo simple

### Cobertura de Área con Evitación ⭐
```bash
python marco_project/missions/area_coverage_with_avoidance.py
```
- Usa `MissionExecutor` + Offboard mode
- Evitación de obstáculos activa (LiDAR)
- Captura de imágenes en cada waypoint
- Recomendado para entornos con obstáculos

## 🧪 Experimentos

| Script | Descripción | Modo |
|--------|-------------|------|
| `test_mission_v2.py` | ⭐ Misión modular con evitación | Offboard |
| `test_flight_plan.py` | Plan de vuelo simple (sin evitación) | goto_location |
| `test_gimbal_software.py` | Gimbal 2 ejes estabilizado | - |
| `test_lidar_radar.py` | Visualización radar LiDAR | - |
| `test_yolo_detection.py` | Detección de objetos YOLO | - |

## 🛠️ Herramientas

### Map Viewer
Genera y visualiza mapas HTML interactivos de misiones completadas:
```bash
python -m marco_project.tools.map_viewer output/mission_20241224_191855
```
- Muestra trayectoria de vuelo
- Footprints de imágenes capturadas
- Basado en Folium/Leaflet

## ⚙️ Configuración

### IP de WSL
Edita en dos lugares:
1. `config/robot_quadrotor_px4.jsonc` → `"local-host-ip"`
2. Scripts de misión → `wsl_ip="..."`

### Parámetros de área
```python
AREA = Area(
    origin_n=0, origin_e=0,  # Origen (metros desde home)
    size_n=100, size_e=100   # Tamaño (metros)
)

FLIGHT = FlightParams(
    altitude=10.0,           # Altura AGL
    overlap_frontal=0.20,    # 20% overlap
    overlap_lateral=0.20
)
```

## 📋 Requisitos

```bash
pip install mavsdk opencv-python numpy folium ultralytics
```

## 🔮 Futuribles (Roadmap MVP)

### 1. Object Lock + Tracking
Sistema de "lock" visual inspirado en el Shrike FPV ucraniano:
- Cruz en el centro de la imagen de cámara
- Mantener objeto bajo la cruz → sistema lo detecta y "lockea"
- Usar OpenCV trackers (CSRT, KCF) o SAM (Segment Anything Model)
- Mantener bounding box del objeto trackeado

### 2. Follow Mode
Una vez lockeado un objeto, el dron lo sigue automáticamente:
- Calcular posición relativa del objeto en la imagen
- Generar comandos de velocidad para mantenerlo centrado
- Integrar con `NavigationController` para evitar obstáculos mientras sigue

### 3. Gimbal Tracking
Usar `SoftwareGimbal` para seguimiento visual:
- Gimbal mantiene objeto centrado sin mover el dron (movimientos pequeños)
- Combinar con Follow Mode: gimbal para ajustes finos, dron para movimientos grandes

### 4. Geofencing
Límites virtuales de seguridad:
- Definir zona permitida (polígono o cilindro)
- Impedir que el dron salga de la zona
- Integrar en `NavigationController`

### 5. Interfaz Visual de Misión
Overlay en el video stream mostrando estado en tiempo real:
- Estado de misión (waypoint actual, progreso)
- Visualización del radar LiDAR
- Objetos detectados con bounding boxes
- Telemetría básica

### 6. Return-to-Home con Evitación
RTH inteligente que evita obstáculos:
- Usar `NavigationController` en lugar de `return_to_launch()` nativo de PX4
- Evitación activa en el camino de vuelta a home

### 7. Modo Búsqueda (Search Pattern)
Patrones de búsqueda para encontrar objetivos:
- Espiral expandente o expanding square
- Combinar con YOLO para detectar objetivo específico
- Transición automática a Follow Mode al encontrar objetivo

### 8. Logging Estructurado
Telemetría persistente para análisis post-vuelo:
- Guardar posiciones, detecciones, comandos en formato estructurado (JSON/CSV)
- Replay de misiones para debugging
- Métricas de rendimiento del sistema de evitación

### 9. Reinforcement Learning para Control de Drones 🧠

Entrenar una red neuronal para navegación/evitación usando RL.

#### Recursos disponibles en el proyecto

| Recurso | Ubicación | Descripción |
|---------|-----------|-------------|
| Entornos Gym existentes | `projectairsim/gym_envs/` | Entornos de aterrizaje listos |
| Modo headless | `-RenderOffScreen` / `-nullrhi` | Simulación rápida sin gráficos |
| Referencia PX4+Gym | `aerial-autonomy-stack/aas-gym/` | Cómo integrar Gym con PX4 SITL |
| Referencia RL puro | `gym-pybullet-drones/` | Ejemplos de RL con stable-baselines3 |

#### Modos de simulación headless

```bash
# Con GPU (renderiza cámaras pero sin ventana) - ~10x velocidad
Blocks.exe -RenderOffScreen

# Sin GPU (máxima velocidad, sin cámaras) - ~100x+ velocidad  
Blocks.exe -nullrhi
```

#### Arquitectura propuesta

```
┌─────────────────┐     ┌──────────────────┐     ┌─────────────┐     ┌─────────────┐
│  RL Agent       │     │  Gym Env         │     │  PX4 SITL   │     │  AirSim     │
│  (PPO/SAC)      │ --> │  (Wrapper)       │ --> │  Offboard   │ --> │  (Unreal)   │
│  stable-baselines3    │  DroneController │     │             │     │             │
└─────────────────┘     └──────────────────┘     └─────────────┘     └─────────────┘
        │                                                                   │
        │              Observaciones: posición + LiDAR (4 sectores)         │
        └───────────────────────────────────────────────────────────────────┘
```

#### Espacios de acción y observación

```python
# Acción: velocidades NED (como nuestro set_velocity_ned)
action_space = Box(-2.0, 2.0, shape=(3,))  # [vel_n, vel_e, vel_d]

# Observación: posición relativa + radar LiDAR
observation_space = Box(shape=(7,))  
# [pos_n, pos_e, pos_alt, dist_front, dist_left, dist_right, dist_back]
```

#### Niveles de integración

| Nivel | Controlador | Transferible a dron real? | Complejidad |
|-------|-------------|---------------------------|-------------|
| Sin PX4 | API AirSim directa | ❌ No | Baja |
| Con PX4 | DroneController + MAVSDK | ✅ Sí | Media |

#### Tareas de entrenamiento (de simple a complejo)

1. **Hover estable**: Mantener posición fija
2. **Navegación simple**: Ir de A a B sin obstáculos
3. **Evitación de obstáculos**: Ir de A a B esquivando (reemplazar/mejorar `SimpleAvoidance`)
4. **Persecución (2 drones)**: Un dron persigue, otro evade (multi-agent RL)

#### Pasos de implementación

1. **Crear `core/rl_env.py`**: Wrapper Gym usando `DroneController` + `LidarProcessor`
2. **Definir reward function**: -distancia + penalización por colisión + bonus por llegar
3. **Entrenar con stable-baselines3**: PPO o SAC
4. **Evaluar**: Comparar NN entrenada vs `SimpleAvoidance` actual
5. **Opcional**: Usar NN como estrategia de evitación en `NavigationController`

#### Referencias útiles

- Entornos existentes: `projectairsim/gym_envs/projectairsim_dronelanding_env.py`
- Integración PX4+Gym: `aerial-autonomy-stack/aas-gym/src/aas_gym/aas_env.py`
- Ejemplos RL: `gym-pybullet-drones/examples/learn.py`

### 10. Visualización de Imágenes en Tiempo Real sobre Mapa
Mostrar capturas georeferenciadas sobre un mapa mientras se ejecuta la misión:
- WebSocket enviando imágenes + telemetría al navegador
- Calcular footprint con posición + FOV + actitud del dron
- Proyectar como overlay en Leaflet/Cesium
- Actualización en tiempo real del mapa de cobertura

### 11. Video Georeferenciado (Full Motion Video) 🔥
Stream de video "drapeado" sobre el terreno en tiempo real:
- Combinar video stream (FFmpeg) con telemetría sincronizada
- Transformación homográfica para proyectar frame sobre mapa (OpenCV)
- Tecnologías: **Cesium.js** (globo 3D con video sobre terreno)
- Estándar: STANAG 4609 (metadatos KLV en video de drones)
- Permite ver exactamente qué zona del mapa está viendo la cámara
- Útil para: vigilancia, búsqueda y rescate, inspección de infraestructuras

### 12. Posicionamiento sin GPS (Visual Odometry) 🧭

Navegación en interiores o entornos sin cobertura GPS usando técnicas de visión por computador.

#### Técnicas principales

| Técnica | Descripción | Precisión | CPU |
|---------|-------------|-----------|-----|
| **Optical Flow** | Flujo de píxeles entre frames consecutivos | Media | Baja |
| **Visual Odometry (VO)** | Tracking de features (ORB, SIFT) entre frames | Alta | Media |
| **VIO** (Visual-Inertial Odometry) | VO + IMU fusionados | Muy alta | Media |
| **V-SLAM** | VO + construcción de mapa simultánea | Muy alta | Alta |

#### Optical Flow
El sensor detecta el "flujo" de píxeles entre frames:
- **Denso**: Calcula movimiento de todos los píxeles (Lucas-Kanade, Farneback)
- **Sparse**: Solo features detectados (más rápido)
- Típico en drones: sensor PX4Flow (cámara + procesador dedicado)
- Requiere textura en el suelo y altura estable

#### Visual-Inertial Odometry (VIO)
Fusión de cámara + IMU para estimación robusta de pose:
- **VINS-Mono/Fusion**: Muy usado en drones, open source
- **ROVIO**: Robusto, bajo consumo
- **ORB-SLAM3**: Incluye modo VIO, mapeo denso
- PX4 soporta VIO externo via MAVLink (`ODOMETRY` message)

#### Implementación propuesta

```
┌─────────────┐     ┌─────────────┐     ┌─────────────┐
│  Cámara     │ --> │  VIO Node   │ --> │  PX4        │
│  (AirSim)   │     │  (Python)   │     │  EKF2       │
└─────────────┘     └─────────────┘     └─────────────┘
                           │
                    ┌──────┴──────┐
                    │  IMU Data   │
                    │  (AirSim)   │
                    └─────────────┘
```

#### Referencias
- PX4 VIO: https://docs.px4.io/main/en/computer_vision/visual_inertial_odometry.html
- VINS-Fusion: https://github.com/HKUST-Aerial-Robotics/VINS-Fusion
- OpenCV Optical Flow: `cv2.calcOpticalFlowFarneback()`

### 13. Plataforma Física de Pruebas 🔧

Construcción de un dron real para validar el software desarrollado en simulación.

#### Arquitectura del sistema

```
┌─────────────────────────────────────────────────────────────────────┐
│                        ESTACIÓN DE TIERRA                           │
│  ┌─────────────────┐  ┌─────────────────┐  ┌─────────────────────┐ │
│  │ QGroundControl  │  │ PC con scripts  │  │ Receptor telemetría │ │
│  │ (monitorización)│  │ (misiones)      │  │ + video             │ │
│  └────────┬────────┘  └────────┬────────┘  └──────────┬──────────┘ │
└───────────┼────────────────────┼─────────────────────┼─────────────┘
            │                    │                     │
            │    WiFi/4G         │   MAVLink           │  Video stream
            │    o telemetría    │   (UDP)             │  (RTSP)
            └────────────────────┼─────────────────────┘
                                 ▼
┌─────────────────────────────────────────────────────────────────────┐
│                           DRON                                       │
│                                                                      │
│  ┌─────────────────────────────────────────────────────────────┐   │
│  │                    COMPANION COMPUTER                        │   │
│  │  (Raspberry Pi 5 / Jetson Orin Nano)                        │   │
│  │  ┌──────────────┐  ┌──────────────┐  ┌──────────────────┐   │   │
│  │  │ DroneController│  │ YOLO/Vision │  │ Comunicación WiFi │   │   │
│  │  │ (nuestro código)│  │ (detección) │  │ (con GCS)        │   │   │
│  │  └───────┬──────┘  └───────┬──────┘  └──────────────────┘   │   │
│  └──────────┼─────────────────┼─────────────────────────────────┘   │
│             │ UART/USB        │                                      │
│             ▼                 │                                      │
│  ┌──────────────────────────┐ │  ┌─────────────┐  ┌─────────────┐   │
│  │    FLIGHT CONTROLLER     │ │  │   LiDAR     │  │   Cámaras   │   │
│  │    (Pixhawk 6X/6C)       │◄┘  │  (TF-Luna,  │  │ (RPi Camera │   │
│  │    con PX4               │    │   LD19)     │  │  o USB)     │   │
│  └──────────┬───────────────┘    └─────────────┘  └─────────────┘   │
│             │ PWM                                                    │
│  ┌──────────┴───────────────────────────────────────────────────┐   │
│  │                         HARDWARE                              │   │
│  │  ┌────────┐  ┌────────┐  ┌────────┐  ┌────────┐  ┌────────┐ │   │
│  │  │ ESC 1  │  │ ESC 2  │  │ ESC 3  │  │ ESC 4  │  │ Batería│ │   │
│  │  │ +Motor │  │ +Motor │  │ +Motor │  │ +Motor │  │ LiPo   │ │   │
│  │  └────────┘  └────────┘  └────────┘  └────────┘  └────────┘ │   │
│  └──────────────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────────────┘
```

#### Lista de componentes

##### Frame y propulsión
| Componente | Ejemplo | Precio aprox. | Notas |
|------------|---------|---------------|-------|
| Frame | Holybro S500 V2 / QAV250 | 50-100€ | 450-500mm para cargar companion computer |
| Motores | 2216 920KV (x4) | 60€ | Para batería 4S |
| ESCs | BLHeli_32 30A (x4) o 4-in-1 | 40-80€ | Protocolo DShot |
| Hélices | 10x4.5 o 9x4.7 (x4+repuestos) | 15€ | Siempre tener repuestos |
| Batería | LiPo 4S 5000mAh | 50€ | ~15-20 min vuelo |
| Cargador | ISDT Q6 o similar | 40€ | Balance charger |

##### Controlador de vuelo
| Componente | Ejemplo | Precio aprox. | Notas |
|------------|---------|---------------|-------|
| Flight Controller | Pixhawk 6C / 6X | 150-300€ | Con PX4 preinstalado |
| GPS + Compass | Holybro M9N | 50€ | u-blox M9N, precisión ~2m |
| Telemetría | SiK Radio 915MHz (x2) | 40€ | O usar WiFi del companion |
| RC Receiver | FrSky X8R / RadioMaster RP1 | 30€ | Failsafe obligatorio |
| RC Transmitter | RadioMaster TX16S | 150€ | OpenTX/EdgeTX |

##### Companion computer + sensores
| Componente | Ejemplo | Precio aprox. | Notas |
|------------|---------|---------------|-------|
| Companion | **Raspberry Pi 5 4GB** | 60€ | Suficiente para MAVSDK + básico |
| Companion (AI) | **Jetson Orin Nano** | 500€ | Para YOLO en tiempo real |
| Cámara | RPi Camera v3 / OAK-D Lite | 30-150€ | OAK-D incluye depth |
| LiDAR | TF-Luna / LD19 | 20-100€ | LD19 es 360°, mejor para evitación |
| Sensor flujo | PX4Flow / PMW3901 | 30€ | Para vuelo indoor sin GPS |

##### Comunicación y alimentación
| Componente | Ejemplo | Precio aprox. | Notas |
|------------|---------|---------------|-------|
| WiFi | Integrado en companion | - | 2.4GHz puede interferir con RC |
| 4G/LTE | Módulo USB LTE | 50€ | Para largo alcance |
| BEC/UBEC | 5V 3A | 10€ | Alimentar companion desde batería |
| Power Module | Holybro PM02 | 30€ | Medir voltaje/corriente batería |

#### Presupuesto estimado

| Configuración | Total aprox. | Descripción |
|---------------|--------------|-------------|
| **Básica** | ~600€ | RPi 5 + LiDAR básico + cámara USB |
| **Intermedia** | ~900€ | RPi 5 + LD19 360° + cámara estéreo |
| **Avanzada** | ~1500€ | Jetson Orin Nano + LD19 + OAK-D |

#### Estación de Tierra (Ground Control Station)

La GCS es el centro de operaciones desde donde se monitoriza, controla y programa el dron.

##### Componentes de la GCS

| Componente | Opciones | Notas |
|------------|----------|-------|
| **Software GCS** | QGroundControl (recomendado) | Open source, multiplataforma, soporta PX4 nativo |
| | Mission Planner | Más orientado a ArduPilot |
| | MAVSDK + scripts propios | Para automatización avanzada |
| **Hardware GCS** | Portátil estándar | Linux/Windows/Mac |
| | Tablet Android | QGC disponible en Play Store |
| | Raspberry Pi + pantalla | GCS portátil de bajo coste |

##### Comunicación GCS ↔ Dron

| Método | Alcance | Latencia | Coste | Uso típico |
|--------|---------|----------|-------|------------|
| **Telemetría radio (SiK)** | 1-2 km | ~100ms | 40€ | Desarrollo, zonas rurales |
| **WiFi 2.4/5GHz** | 100-500m | ~50ms | 0€ (integrado) | Pruebas cercanas |
| **WiFi largo alcance** | 1-5 km | ~100ms | 100€ | Antenas direccionales |
| **4G/LTE** | Ilimitado* | 100-300ms | 50€ + datos | Operaciones remotas |
| **LoRa** | 5-15 km | ~500ms | 30€ | Solo telemetría (bajo ancho banda) |

*Donde haya cobertura móvil

##### Arquitectura de comunicación típica

```
┌─────────────────────────────────────────────────────────────────┐
│                    ESTACIÓN DE TIERRA                           │
│                                                                 │
│  ┌─────────────────┐         ┌─────────────────────────────┐   │
│  │  QGroundControl │◄───────►│  PC ejecutando misiones     │   │
│  │  - Monitorización│  UDP   │  - DroneController          │   │
│  │  - Telemetría    │ 14550  │  - Scripts Python           │   │
│  │  - Parámetros    │        │  - Procesamiento de datos   │   │
│  │  - Video (RTSP)  │        │                             │   │
│  └────────┬────────┘         └──────────────┬──────────────┘   │
│           │                                  │                  │
│           │ MAVLink (UDP)                    │ MAVLink (UDP)    │
│           │                                  │                  │
│  ┌────────┴──────────────────────────────────┴──────────────┐   │
│  │              Módulo de comunicación                       │   │
│  │  (SiK Radio / WiFi Router / Módem 4G)                    │   │
│  └────────────────────────────┬─────────────────────────────┘   │
└───────────────────────────────┼─────────────────────────────────┘
                                │
                    ════════════════════════  (RF / WiFi / 4G)
                                │
┌───────────────────────────────┼─────────────────────────────────┐
│  DRON                         │                                  │
│  ┌────────────────────────────┴─────────────────────────────┐   │
│  │              Módulo de comunicación                       │   │
│  │  (SiK Radio / WiFi del Companion / Módem 4G)             │   │
│  └────────────────────────────┬─────────────────────────────┘   │
│                               │ MAVLink                          │
│                               ▼                                  │
│  ┌──────────────────┐    ┌──────────────────┐                   │
│  │ Pixhawk (FC)     │◄──►│ Companion (RPi)  │                   │
│  │ - Control vuelo  │UART│ - Nuestro código │                   │
│  │ - Sensores       │    │ - Video stream   │                   │
│  └──────────────────┘    └──────────────────┘                   │
└─────────────────────────────────────────────────────────────────┘
```

##### Configuración para el MVP

**Opción 1: WiFi simple (desarrollo/pruebas cercanas)**
- Dron: Companion (RPi) conectado a WiFi del portátil (hotspot)
- GCS: QGC + scripts en el portátil
- Alcance: ~100m, suficiente para primeras pruebas

**Opción 2: Telemetría dedicada (operaciones reales)**
- Dron: SiK radio 915MHz conectado a Pixhawk
- GCS: SiK radio USB + QGC
- Companion: WiFi separado para video y scripts
- Alcance: ~1-2km

##### Puertos MAVLink típicos

| Puerto | Uso |
|--------|-----|
| UDP 14540 | MAVSDK (nuestros scripts) |
| UDP 14550 | QGroundControl |
| UDP 14560 | Segundo GCS / logging |
| Serial | Companion ↔ Pixhawk directo |

##### Video streaming

Para recibir video en la GCS:
```bash
# En el Companion (RPi) - enviar video via GStreamer
gst-launch-1.0 v4l2src device=/dev/video0 ! \
  video/x-raw,width=1280,height=720,framerate=30/1 ! \
  videoconvert ! x264enc tune=zerolatency ! \
  rtph264pay ! udpsink host=<IP_GCS> port=5600

# En QGC: Configurar video source como UDP h.264 en puerto 5600
```

#### Pasos de integración

1. **Montar frame + propulsión**: Verificar balance, calibrar ESCs
2. **Instalar Pixhawk + PX4**: Calibrar sensores (compass, accel, gyro)
3. **Configurar RC + failsafe**: OBLIGATORIO antes de cualquier vuelo
4. **Primer vuelo manual**: Verificar estabilidad en modo Stabilized/Position
5. **Añadir companion computer**: 
   - Conectar via UART (`/dev/ttyAMA0` en RPi)
   - Configurar `MAV_1_CONFIG` en PX4 para companion link
6. **Instalar MAVSDK + nuestro código**: Adaptar `ConnectionConfig` para UART
7. **Primer vuelo autónomo**: Misión simple, siempre con RC listo para override
8. **Añadir sensores**: LiDAR, cámaras según necesidad

#### Seguridad crítica

⚠️ **NUNCA volar sin:**
- RC funcionando con failsafe configurado (RTL o Land)
- Kill switch asignado en el RC
- Batería con voltaje verificado
- Área despejada de personas
- Conocer la normativa local de drones

#### Adaptaciones al código

```python
# Conexión UART en lugar de UDP (cambio en ConnectionConfig)
config = ConnectionConfig(
    # En lugar de wsl_ip + px4_port:
    px4_connection="serial:///dev/ttyAMA0:921600",  # UART a 921600 baud
    # El resto igual...
)
```

### 14. Autonomía en Hardware (Fabricación Local) 🏭

Reducir dependencia de componentes importados (principalmente chinos) mediante hardware open source, impresión 3D y proveedores locales.

#### Análisis del problema

Actualmente, la cadena de suministro típica de un dron hobby/prosumer es:
- **100% dependiente de AliExpress/Banggood** para componentes críticos
- **Lead times de 2-6 semanas** para envíos
- **Sin soporte técnico** real
- **Calidad variable** entre lotes
- **Riesgo de obsolescencia** (productos descatalogados sin aviso)

Para un proyecto serio o con vocación de producto, esto es un riesgo estratégico.

#### Qué se puede fabricar/obtener localmente

##### ✅ VIABLE: Frame (estructura)

| Opción | Descripción | Recursos |
|--------|-------------|----------|
| **Impresión 3D** | Frames completos o piezas de repuesto | Thingiverse, Printables |
| **Corte láser** | Fibra de carbono, aluminio | Servicios locales |
| **CNC** | Piezas de aluminio mecanizadas | Talleres locales |

**Diseños Open Source recomendados:**
- **F450/S500 clones**: Diseños parametrizables en OpenSCAD
- **OpenRC Quadcopter**: 100% imprimible en 3D
- **Hovership MHQ2**: Racing frame open source
- **Thingiverse**: Buscar "quadcopter frame" (miles de diseños)

**Servicios de impresión 3D en España:**
- Prusa Research (República Checa, pero EU)
- 3DHubs / Craftcloud (marketplace de impresores locales)
- Makerspaces locales

##### ✅ VIABLE: Flight Controller (Pixhawk es Open Hardware!)

**¡Buena noticia!** Pixhawk es un proyecto **Open Hardware** con especificaciones públicas:

| Recurso | URL | Contenido |
|---------|-----|-----------|
| Esquemáticos | pixhawk.org | PCB completo, BOM |
| FMU Standard | github.com/pixhawk/Pixhawk-Standards | Estándar de conectores |
| Diseños de referencia | github.com/PX4/Hardware | Diseños Altium/KiCad |

**Fabricantes europeos de Pixhawk:**
- **Holybro** (Hong Kong pero con stock EU en GetFPV Europe)
- **Drotek** (Francia) - Fabrican Pixhawks
- **Auterion** (Suiza) - Empresa detrás de PX4, vende Skynode

**Fabricar tu propio Pixhawk:**
1. Descargar diseño de referencia (KiCad/Altium)
2. Enviar a fabricante de PCBs europeo:
   - **Eurocircuits** (Bélgica) - Alta calidad
   - **Aisler** (Alemania) - Buen precio
   - **JLCPCB** (China pero con almacén EU) - Muy barato
3. Ensamblar componentes (SMD, requiere equipamiento)
4. Flashear bootloader PX4

**Complejidad**: Alta. Requiere conocimientos de electrónica y soldadura SMD.

##### ⚠️ PARCIALMENTE VIABLE: ESCs

Los ESCs modernos (BLHeli_32) son difíciles de replicar, pero:

- **BLHeli_32**: Firmware cerrado, pero hay alternativas
- **AM32**: Firmware **open source** compatible con hardware BLHeli
- **VESC Project**: Open source, más orientado a vehículos terrestres pero adaptable
- **Diseños open source**: SimonK ESC (antiguo pero documentado)

**Estrategia pragmática**: Comprar ESCs pero tener el conocimiento para reparar/modificar.

##### ⚠️ PARCIALMENTE VIABLE: Motores

Los motores brushless son commodity, difíciles de fabricar localmente, pero:

- **Especificaciones estándar**: Un motor 2216 920KV de cualquier fabricante es intercambiable
- **Fabricantes europeos**: 
  - **T-Motor** tiene distribuidor EU
  - **SunnySky** (stock en tiendas EU)
- **Rebobinado**: Talleres de motores pueden rebobinar/reparar

##### ✅ VIABLE: Carcasas y piezas mecánicas

Todo lo que sea plástico o metal simple:
- **Soportes de cámara/gimbal**: Impresión 3D
- **Tren de aterrizaje**: Impresión 3D o aluminio
- **Carcasas protectoras**: Impresión 3D
- **Adaptadores de hélice**: Torneado simple

##### ✅ VIABLE: Sensores simples

| Sensor | Open Hardware | Fabricación local |
|--------|---------------|-------------------|
| IMU (MPU6050, ICM20948) | Breakout boards OSH | Posible |
| Barómetro (BMP280) | Breakout boards OSH | Posible |
| Magnetómetro (HMC5883L) | Breakout boards OSH | Posible |
| GPS (u-blox) | Módulos con esquemáticos | Requiere RF expertise |

**Servicios de fabricación de PCBs en España:**
- **Eurocircuits** (pedidos desde España)
- **PCBWay** (China pero servicio rápido EU)
- **Fabricantes locales**: Buscar "fabricación PCB España"

##### ❌ DIFÍCIL: Componentes críticos de semiconductores

Algunos componentes no tienen alternativa local viable a corto plazo:
- **STM32** (microcontroladores): ST es francés pero fabricación en Asia
- **u-blox** (GPS): Suizo pero chips de Asia
- **Sensores MEMS**: Fabricación muy especializada

**Estrategia**: Stockear componentes críticos, diversificar proveedores.

#### Proveedores europeos recomendados

| Categoría | Proveedor | País | Notas |
|-----------|-----------|------|-------|
| **Componentes electrónicos** | Mouser/DigiKey EU | EU warehouse | Stock garantizado |
| | Farnell/RS | UK/EU | Profesional |
| | TME | Polonia | Buen precio EU |
| **PCBs** | Eurocircuits | Bélgica | Alta calidad |
| | Aisler | Alemania | Económico |
| **Drones/FPV** | GetFPV Europe | Países Bajos | Stock Holybro EU |
| | Drone-FPV-Racer | Francia | Buena selección |
| | RCTech | España | Local |
| **Impresión 3D** | Prusa | R. Checa | Impresoras + servicio |
| **Fibra carbono** | EasyComposites | UK | Placas, tubos |

#### Roadmap de autonomía progresiva

| Fase | Componentes locales | Dependencia externa |
|------|---------------------|---------------------|
| **Fase 0** (actual) | 0% | 100% AliExpress |
| **Fase 1** | Frame 3D + carcasas | Electrónica importada |
| **Fase 2** | + PCBs custom (adaptadores, breakouts) | Chips importados |
| **Fase 3** | + Flight controller (Pixhawk OSH) | Motores, ESCs importados |
| **Fase 4** | + Sensores básicos (IMU breakout) | Semiconductores clave |

#### Coste vs autonomía

| Configuración | Coste extra | Autonomía ganada |
|---------------|-------------|------------------|
| Frame impreso 3D | +20% vs comprado | Alta |
| PCBs EU vs China | +50-100% | Media |
| Pixhawk fabricado local | +200% vs comprado | Muy alta |
| Todo EU/local | +100-150% total | Máxima |

#### Conclusión

**Para el MVP**: Pragmatismo. Comprar componentes donde sea más fácil, pero:
1. **Documentar proveedores** alternativos EU
2. **Stockear** componentes críticos
3. **Diseñar en CAD** piezas mecánicas para poder reimprimir
4. **Usar estándares abiertos** (Pixhawk, no propietarios)

**Para producción/largo plazo**: Invertir progresivamente en:
1. Capacidad de impresión 3D propia
2. Relaciones con fabricantes EU
3. Conocimiento para fabricar/reparar PCBs simples
4. Diseños propios basados en open hardware

### 15. Probar PX4 Collision Prevention en Modo Manual 🎮

Validar el sistema nativo de evitación de PX4 para el escenario de "takeover manual en emergencia".

#### Contexto

PX4 tiene un módulo de **Collision Prevention** integrado, pero:
- ✅ **Solo funciona en modo Position Control manual** (pilotando con RC/joystick)
- ❌ **NO funciona** en Offboard mode (nuestros scripts)
- ❌ **NO funciona** con goto_location()

**¿Por qué?** El módulo está hardcodeado en `FlightTaskManualPosition`:
```
PX4-Autopilot/src/modules/flight_mode_manager/tasks/ManualPosition/FlightTaskManualPosition.hpp
```

#### Por qué es interesante para el MVP

En operaciones reales, el operador puede necesitar tomar control manual:
- Fallo de software / comportamiento inesperado
- Situación no contemplada por la autonomía
- Requisito regulatorio (operador con override)

Si el operador toma control en **Position Mode** (no Acro/Stabilize), tendría protección automática de colisión sin depender de nuestro código.

#### Qué probar

1. **Configurar parámetros PX4**:
   ```
   CP_DIST = 4.0        # Distancia de activación (metros)
   CP_DELAY = 0.0       # Delay de respuesta
   CP_GUIDE_ANG = 30.0  # Ángulo de guía para rodear obstáculos
   CP_GO_NO_DATA = 0    # 0 = parar si no hay datos de sensor
   ```

2. **Configurar sensor de distancia** en PX4:
   - El LiDAR de AirSim debe publicar como `DISTANCE_SENSOR` en MAVLink
   - O usar el sensor de distancia simulado de AirSim

3. **Conectar joystick/RC**:
   - Joystick USB reconocido por QGroundControl
   - O RC físico conectado al Pixhawk virtual

4. **Test manual**:
   - Volar en Position Mode hacia un obstáculo
   - Verificar que PX4 frena/desvía automáticamente
   - Comparar comportamiento con nuestro `SimpleAvoidance`

#### Preguntas a responder

- ¿Qué tan bien funciona comparado con nuestro sistema?
- ¿Se puede combinar? (Offboard para autonomía, Position para override)
- ¿Cómo configurar el failsafe para que cambie a Position Mode automáticamente?
- ¿Funciona con el LiDAR 360° o solo con sensores frontales?

#### Recursos

- [PX4 Collision Prevention Docs](https://docs.px4.io/main/en/computer_vision/collision_prevention.html)
- Parámetros: `CP_*` en QGroundControl
- Código fuente: `PX4-Autopilot/src/lib/collision_prevention/`

## 📚 Recursos de Referencia

Repositorios disponibles en el workspace con código/arquitecturas de referencia para futuras implementaciones.

### 🚁 Aerial Autonomy Stack (`aerial-autonomy-stack/`)

Stack completo para autonomía multi-drone con PX4/ArduPilot + ROS2 + Gazebo.

#### Arquitectura de referencia

| Componente | Ubicación | Relevancia |
|------------|-----------|------------|
| `autopilot_interface` | `aircraft_ws/src/autopilot_interface/` | ROS2 Actions para Takeoff, Land, Orbit, Offboard |
| `mission` | `aircraft_ws/src/mission/` | Orquestador de misiones (similar a nuestro `MissionExecutor`) |
| `offboard_control` | `aircraft_ws/src/offboard_control/` | Control de bajo nivel (attitude, rates, trajectory) |
| `state_sharing` | `aircraft_ws/src/state_sharing/` | Compartir estado entre drones via Zenoh |
| `yolo_py` | `aircraft_ws/src/yolo_py/` | YOLO integrado con GStreamer |
| `aas_env.py` | `aas-gym/src/aas_gym/` | **Entorno Gymnasium con PX4 SITL** |

#### 📌 Puntos clave

**Entorno Gym con ZMQ**: Su arquitectura usa ZeroMQ (REQ/REP) para comunicación síncrona entre el agente RL y el simulador dockerizado. Permite desacoplar el entrenamiento del simulador.

**Modos Offboard PX4**: Distingue entre `OFFBOARD_ATTITUDE`, `OFFBOARD_RATES` y `OFFBOARD_TRAJECTORY`. Para control ágil/acrobático, usar RATES directamente.

**Simulación rápida**: Soporta RTF=15x (15 veces más rápido que tiempo real) y multi-instance (INSTANCE=0,1,2...).

---

### 🤖 Navigation2 (`navigation2/`)

El stack de navegación estándar de ROS2 para robots móviles. Aunque diseñado para robots terrestres, contiene algoritmos y arquitecturas muy relevantes.

#### Componentes destacados

| Módulo | Descripción | Aplicación para drones |
|--------|-------------|------------------------|
| **MPPI Controller** | Model Predictive Path Integral | ⭐⭐⭐ Evitación predictiva avanzada |
| **Collision Monitor** | Monitor de emergencia debajo del planner | ⭐⭐ Zonas de seguridad dinámicas |
| **SMAC Planner** | A* optimizado (2D, Hybrid, Lattice) | ⭐⭐ Planificación con restricciones |
| **Behavior Trees** | BehaviorTree.CPP para misiones | ⭐⭐ Misiones complejas visuales |
| **Simple Commander** | API Python de alto nivel | ⭐ Interfaz limpia para navegación |

#### 📌 MPPI Controller (`nav2_mppi_controller/`)

Controlador predictivo que podría mejorar significativamente nuestra evitación:

```
Características:
- 50+ Hz en CPU modesto
- 1000-2000 trayectorias candidatas por iteración
- ~3 segundos de horizonte de predicción
- Critics configurables (plugins) para puntuar trayectorias
```

**Cómo funciona**:
1. Genera N trayectorias aleatorias con perturbaciones gaussianas
2. Simula hacia adelante cada trayectoria
3. Evalúa con "critics" (ObstacleCritic, GoalCritic, PathAlignCritic...)
4. Soft-max para seleccionar la mejor

**vs SimpleAvoidance**: En lugar de zonas discretas (SAFE/WARNING/DANGER), MPPI usa muestreo estocástico para encontrar trayectorias óptimas de forma continua.

#### 📌 Collision Monitor (`nav2_collision_monitor/`)

Monitor de colisiones de **emergencia** que opera debajo del planner:

```
cmd_vel (del controller) → [Collision Monitor] → cmd_vel (filtrado)
```

**Modelos de comportamiento**:
- **Stop**: Si > N puntos en zona → STOP
- **Slowdown**: Si > N puntos → reducir velocidad X%
- **Approach**: Mantener siempre T segundos de distancia a colisión

**VelocityPolygon**: Zonas de seguridad que cambian según velocidad actual. Ej: zona más grande a mayor velocidad.

#### 📌 SMAC Planner (`nav2_smac_planner/`)

Tres variantes de A*:

| Variante | Uso | Tiempo típico |
|----------|-----|---------------|
| `SmacPlanner2D` | Robots circulares | 2-20ms |
| `SmacPlannerHybrid` | Ackermann/Car-like (Dubin, Reeds-Shepp) | 30-200ms |
| `SmacPlannerLattice` | Cualquier forma, State Lattice | 30-200ms |

**Costmap Downsampling**: Puede reducir N² el tiempo de planificación. Útil para áreas grandes.

#### 📌 Behavior Trees (`nav2_behavior_tree/`)

Arquitectura basada en BehaviorTree.CPP para orquestar misiones complejas:

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="MainTree">
    <Sequence name="root">
      <ComputePathToPose goal="${goal}"/>
      <FollowPath path="${path}"/>
    </Sequence>
  </BehaviorTree>
</root>
```

Alternativa visual y modular a nuestro código procedural en `MissionExecutor`.

---

### 🎯 Priorización de Recursos

| Prioridad | Tecnología | Ubicación | Para qué |
|-----------|------------|-----------|----------|
| 🔥 Alta | MPPI Controller | `nav2_mppi_controller/` | Evitación predictiva avanzada |
| 🔥 Alta | AAS Gym + ZMQ | `aas-gym/` | Arquitectura para RL con PX4 |
| ⭐ Media | VelocityPolygon | `nav2_collision_monitor/` | Zonas dinámicas según velocidad |
| ⭐ Media | Behavior Trees | `nav2_behavior_tree/` | Misiones complejas visuales |
| ⭐ Media | State Lattice | `nav2_smac_planner/` | Planificación con restricciones |
| 📌 Baja | Costmap Downsampling | `nav2_smac_planner/` | Optimización para áreas grandes |
