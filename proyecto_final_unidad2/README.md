# Robots de almacén sin choques

**Proyecto final, Unidad II: Análisis y Diseño de Algoritmos (SIS214), 2026-II**
Tema del sílabo: *Optimización de un Sistema de Logística y Distribución*

En un almacén automatizado, varios robots recogen pedidos de las estanterías y los llevan a las estaciones de entrega **al mismo tiempo**. Si cada robot toma su camino más corto sin mirar a los demás, chocan en los pasillos angostos. Este proyecto:

1. **Asigna** qué robot atiende cada pedido con el menor costo total (flujo de costo mínimo con Bellman-Ford).
2. **Planea rutas sin choques** para todos los robots (A* espacio-tiempo con tabla de reservas).
3. **Garantiza** un plan válido aunque falle un orden de prioridades (reintentos Las Vegas).
4. **Estima** cuántos robots hacen falta para cumplir el turno (simulación Monte Carlo).
5. **Mide** el rendimiento real de cada algoritmo (benchmark).

---

## Cómo ejecutarlo

Desde esta carpeta:

```powershell
g++ -O2 -std=c++17 -static src/main.cpp -o almacen
```

```powershell
.\almacen.exe
```

Tarda unos 10 segundos: hace la demo, el Monte Carlo (200 días por cada cantidad de robots) y los benchmarks. Para correr solo la demo: `.\almacen.exe demo`.

Opciones: `--robots 8 --pedidos 40 --semilla 7 --metodo voraz|flujo|backtracking --dias 200 --limite 700`

Luego abre **`visor/index.html`** en el navegador (doble clic). El visor anima el turno en tres vistas: **Sin coordinación** (con los choques en rojo), **Con coordinación** y **Lado a lado**. Teclas: `Espacio` reproduce o pausa, `←` y `→` avanzan tick por tick.

> `-static` hace que el `.exe` funcione en otra PC con Windows sin las DLL de MinGW.

## Estructura

```
proyecto_final_unidad2/
├── src/
│   ├── almacen.hpp       mapa como grafo, BFS, generador de almacenes
│   ├── planificador.hpp  A* espacio-tiempo, reservas, Las Vegas, detector de choques
│   ├── asignacion.hpp    voraz, flujo de costo mínimo (Bellman-Ford), backtracking
│   ├── simulacion.hpp    día de trabajo por olas, Monte Carlo
│   └── main.cpp          demo, benchmarks, exporta CSV y datos.js
├── mapas/almacen.txt     el almacén (se puede editar a mano)
├── visor/                index.html + visor.js + datos.js (generado)
└── resultados/           CSV de Monte Carlo y benchmarks, salida de consola
```

Mapa: `#` pared, `S` estantería, `.` pasillo, `E` estación de entrega, `P` estacionamiento de un robot. Las celdas `.` pegadas a una estantería son puntos de recogida.

---

## Algoritmos y complejidad

| Parte del problema | Algoritmo | Complejidad | Semana |
|---|---|---|---|
| Distancias en el almacén | **BFS** sobre el grafo de celdas | O(V + E) por origen, memorizado | 11 |
| Rutas sin choques | **A\* espacio-tiempo**, estado = (celda, t, etapa) | O(b log b), b = estados expandidos | 11-12 |
| Evitar choques | **Tabla de reservas** (hash de (celda, t) y de movimientos) | O(1) por consulta | 4 (hash) |
| ¿Qué robot atiende qué pedido? | **Flujo de costo mínimo**; caminos de aumento con **Bellman-Ford** | O(k · V · E) | 12 |
| Verificar que el flujo es óptimo | **Backtracking + poda** (ramificación y acotación) | O(n!) en el peor caso | 13 |
| Línea base | **Voraz**: pedido al robot libre más cercano | O(k · n) | 7 |
| Plan siempre válido | **Las Vegas**: barajar prioridades y reintentar | resultado siempre correcto, tiempo aleatorio | 15 |
| ¿Cuántos robots compro? | **Monte Carlo** con números aleatorios comunes | días × olas × planificación | 15 |

### Ideas clave

**Grafo espacio-tiempo.** Un robot no solo decide *por dónde* ir sino *cuándo*. Desde el estado (celda, t) puede pasar a (vecino, t+1) o **esperar** en (celda, t+1). Esa espera es lo que le permite ceder el paso.

**Dos tipos de choque.** De vértice: dos robots en la misma celda al mismo tiempo. De arista: dos robots que se cruzan de frente intercambiando celdas. La tabla de reservas guarda ambos.

**Planificación priorizada.** Los robots se planean uno por uno; cada uno reserva su ruta y los siguientes la esquivan. Primero se planean los de ruta más larga.

**Por qué Bellman-Ford y no Dijkstra.** En la red residual del flujo aparecen aristas de costo **negativo** (las de "deshacer" una asignación). Dijkstra no funciona con costos negativos; Bellman-Ford sí.

**Heurística admisible.** La heurística de A\* es la distancia BFS real ignorando a los otros robots. Nunca sobreestima, así que A\* encuentra la ruta más rápida que respeta las reservas.

---

## Resultados (semilla 7, almacén de 14×35, 208 celdas transitables)

**Demo: 8 robots, 40 pedidos, 5 olas**

| | Sin coordinación | Con coordinación |
|---|---|---|
| Choques | **20** | **0** |
| Tiempo del turno | 336 ticks | 336 ticks |
| Cálculo de rutas | n/a | 4.6 ms |

Evitar los 20 choques **no costó ni un tick**: los robots esperan o se desvían en momentos en que no afecta al último en terminar.

**Asignación (mismo día)**

| Método | Costo | Operaciones |
|---|---|---|
| Voraz | 1 704 (+1.3 %) | 320 |
| Flujo de costo mínimo | **1 682 (óptimo)** | 15 540 |
| Backtracking | **1 682 (óptimo)** | 473 777 |

**Monte Carlo: 200 días × 60 pedidos, límite del turno 700 ticks**

| Robots | Tiempo medio | P(terminar a tiempo) |
|---|---|---|
| 4 | 1 015 | 0 % |
| 6 | 671 | 77.5 % |
| **8** | **504** | **100 %** |
| 12 | 253 | 100 % |

**Conclusión: de las cantidades probadas (2, 4, 6, ..., 16), 8 robots es la menor que cumplió el turno los 200 días.** Con 6 se falla casi 1 de cada 4 días.

**Benchmark de asignación.** El backtracking crece de forma exponencial (n = 10: ~840 µs y 51 000 nodos), mientras que el flujo crece de forma polinomial (~43 µs). El flujo dio el óptimo en el **100 %** de las pruebas. Con costos al azar, el voraz queda en promedio entre 8 % (n = 2) y 54 % (n = 10) por encima del óptimo.

**Benchmark del planificador.** De 2 a 16 robots el tiempo por ola sube de 0.2 ms a 2.1 ms, un crecimiento casi lineal.

### Mejora de diseño durante el desarrollo

La primera versión planeaba cada tramo por separado (casa→recogida, recogida→estación, estación→casa). Un tramo podía terminar con el robot "atrapado" en un pasillo angosto, y hacían falta muchos reintentos Las Vegas (**69 intentos** en la demo). Al meter la **etapa dentro del estado** de A\* (celda, t, etapa), el planificador mira la ruta completa: los intentos bajaron a **1 por ola**, los estados expandidos de 33 000 a 8 500 y el tiempo de 23 ms a 4.6 ms. Las Vegas queda como red de seguridad.
