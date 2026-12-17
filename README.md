# Robot guía de supermercado — Guiado y Navegación de Robots 2026/27

El cliente elige en una ventana el producto que busca. El robot (Pioneer 3-AT) planifica la ruta con A*, lo lleva hasta la estantería esquivando con el LiDAR los carritos y las personas que no están en el mapa, se queda mirando el producto un momento y vuelve a la base, junto a la caja registradora. Se localiza en todo momento con un filtro de Kalman extendido (EKF) que usa la odometría y las balizas del láser.

Simulación en **Apolo**, controlada desde **MATLAB**.

**Entrega:** 12 de enero de 2027, 15:30, en Moodle (un único ZIP o RAR con el código, los xml, la memoria en PDF y el vídeo).

---

## Estructura del repositorio

```
├── README.md
├── iniciar.m                      Añade Apolo y las carpetas del proyecto al path
├── mundos/
│   ├── supermercado.xml           Supermercado sin obstáculos imprevistos
│   └── supermercado_obstaculo.xml Supermercado con carritos y personas
├── localizacion/
│   ├── kalman_supermercado.m      EKF sobre una trayectoria circular
│   ├── ekf_update.m               Corrección del EKF con las balizas
│   ├── calibraciondeq.m    Calibración de la odometría (Q)
│   └── calibracionder.m        Calibración del láser (R)
└── demostrador/
    ├── supermercado_guia.m        DEMOSTRADOR FINAL: ventana de productos
    └── supermercado_simple.m      Recorre todas las estanterías una tras otra
```

| Archivo | Qué hace |
|---|---|
| `iniciar.m` | Pone en el path la carpeta `Matlab` de Apolo y las carpetas `localizacion` y `demostrador`. **Cada uno debe escribir en él su propia ruta de Apolo.** |
| `mundos/supermercado.xml` | Planta de 16 × 17 m con la entrada en la pared sur (x = 7–9 m), 8 estanterías de 0,74 × 3,35 × 2 m, 2 cajas registradoras, el robot con el láser LMS100 (10 cm por delante, a 0,4 m de altura) y 59 balizas: B001–B040 en las esquinas de estanterías y cajas, y B041–B059 en las paredes. Es el que usan la localización y las calibraciones. |
| `mundos/supermercado_obstaculo.xml` | El mismo supermercado con dos carritos y cuatro personas, quietos, que no están en el mapa del planificador: el control reactivo los esquiva con el LiDAR. Es el que usa el demostrador. |
| `localizacion/kalman_supermercado.m` | EKF conectado a Apolo: el robot da dos vueltas a un círculo, predice con la odometría y corrige con las balizas. Dibuja la trayectoria real, la del EKF y la de solo odometría, el error con bandas ±3σ, las balizas usadas y la evolución de P. Imprime el RMSE. |
| `localizacion/ekf_update.m` | Corrección del EKF. Modelo de observación distancia + ángulo a cada baliza vista, con el láser desplazado 10 cm, descarte de medidas incompatibles (test NIS) y forma de Joseph para P. |
| `localizacion/calibraciondeq.m` | Compara los incrementos de la odometría con los de la pose real en 100 pasos: media y varianza del error. |
| `localizacion/calibracionder.m` | Robot quieto, 100 lecturas de una baliza: media y varianza del error en distancia y ángulo. |
| `demostrador/supermercado_guia.m` | **Demostrador final.** Ventana con 16 productos (uno en cada lateral de cada estantería). Por cada pedido: A* desde la posición actual, seguimiento de la ruta con control reactivo por LiDAR y EKF, giro para quedar de cara al producto, espera de 1,5 s y vuelta a la base. Botón *Detener*. También se puede ejecutar sin ventana para pruebas: `supermercado_guia('sinVentana', [3 14])`. |
| `demostrador/supermercado_simple.m` | Misma navegación, pero visitando las 8 estanterías una detrás de otra. Sirve para probar el planificador y el control. |

---

## Cómo ejecutar

1. Abrir en `iniciar.m` y poner la ruta de la carpeta `Matlab` de Apolo de tu ordenador. Ejecutarlo una vez cada vez que se abre MATLAB.
2. Abrir en Apolo el mundo que toque:
   - localización y calibraciones → `mundos/supermercado.xml`
   - demostrador → `mundos/supermercado_obstaculo.xml`
3. Ejecutar el script:
   - `supermercado_guia` para el demostrador,
   - `kalman_supermercado` para la localización.

Funciones de Apolo usadas (ver `ApoloPort.pdf`): `apoloPlaceMRobot`, `apoloResetOdometry`, `apoloMoveMRobot`, `apoloUpdate`, `apoloGetOdometry`, `apoloGetLaserData`, `apoloGetLaserLandMarks`, `apoloGetLocationMRobot`.

---

## Productos

| Estantería | Lateral izquierdo (x menor) | Lateral derecho (x mayor) |
|---|---|---|
| E1 | Manzanas | Naranjas |
| E2 | Leche | Yogures |
| E3 | Pan | Magdalenas |
| E4 | Agua | Zumos |
| E5 | Arroz | Pasta |
| E6 | Galletas | Cereales |
| E7 | Detergente | Suavizante |
| E8 | Pasta de dientes | Gel de ducha |

E1–E4 son la fila delantera (y = 6,2–9,55 m), de izquierda a derecha, y E5–E8 la del fondo. Se cambian en la tabla `catalogo` de `supermercado_guia.m`.

---

## Convenios

- **Coordenadas:** x de izquierda a derecha, y desde la entrada hacia el fondo, en metros. θ en radianes, en [−π, π]; 0 es mirar hacia +x.
- **Base del robot:** (6,15; 2,82), mirando hacia el interior (θ = π/2), al lado de la caja registradora izquierda, por el lado del pasillo central.
- **Pose del robot:** `X = [x; y; theta]`, con su covarianza `P` (3×3).
- **Balizas:** la baliza con `mark_id` *i* del xml es la fila *i* de la matriz `B`. Si se mueve una baliza en el xml, hay que cambiarla también en `kalman_supermercado.m`. Los scripts del demostrador leen las balizas directamente del xml.
- **Pose real de Apolo** (`apoloGetLocationMRobot`): solo para calibrar y dibujar gráficas. El filtro, el control y el planificador trabajan siempre con la pose del EKF.

---

## Reparto de roles

| Tarea | Responsable |
|---|---|
| Mapa del supermercado y sensores | J |
| Localización (EKF) y calibración | E |
| Control reactivo | A |
| Planificación e integración con el control | J |
| Demostrador, memoria y vídeo | Todos |

---

## Estado

- [x] Mapa con balizas y modelo de observación propio (distancia + ángulo).
- [x] EKF conectado a Apolo y calibración del láser (R_dist = 1,6·10⁻⁴ m², R_ang = 3,0·10⁻⁴ rad²).
- [x] Planificador A* sobre rejilla de ocupación.
- [x] Control reactivo con el LiDAR integrado con el planificador.
- [x] Productos asignados a las estanterías y demostrador con ventana.
- [ ] Revisar las unidades de Q: `calibraciondeq.m` calcula la varianza de la *velocidad* en pasos de 0,1 s, y Q debe ser la varianza del *incremento* en cada ciclo del filtro.
- [ ] Experimentos del EKF para la memoria, cambiando un parámetro cada vez: P(0|0), Q ×10 y ÷10, R ×10 y ÷10, quitar balizas.
- [ ] Experimentos de ajuste del control reactivo.
- [ ] Memoria en PDF (máximo 20 páginas, con el reparto de roles).
- [ ] Vídeo del demostrador.
- [ ] Subirlo todo a Moodle.