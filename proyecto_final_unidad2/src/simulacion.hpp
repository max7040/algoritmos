// simulacion.hpp
// Un "día" de trabajo: llegan pedidos y se atienden por OLAS.
// En cada ola: se toman los siguientes pedidos (uno por robot como máximo),
// se asignan a robots y se planean las rutas sin choques. Cuando todos los
// robots vuelven a su estacionamiento empieza la siguiente ola.
//
// Monte Carlo: se simulan muchos días con pedidos aleatorios para estimar,
// para cada cantidad de robots, el tiempo esperado del turno y la
// probabilidad de terminar antes de un límite.
#pragma once
#include <chrono>
#include <cmath>
#include "asignacion.hpp"
#include "planificador.hpp"

struct Pedido { int id; int recogida; };

struct Tarea {
    int robot, pedido, recogida, estacion;
    int tInicio, tRecogida, tEntrega, tFin;  // instantes globales
};

enum Metodo { VORAZ, FLUJO, BACKTRACKING };
inline const char* nombreMetodo(Metodo m) {
    return m == VORAZ ? "voraz" : m == FLUJO ? "flujo_costo_minimo" : "backtracking";
}

struct ResultadoModo {
    int tiempoTotal = 0;
    vector<vector<int>> rutas;        // línea de tiempo global por robot
    vector<Tarea> tareas;
    vector<pair<int, int>> choques;   // (t, celda)
    vector<int> inicioOla;            // instante global en que arranca cada ola
};

struct ResultadoDia {
    int olas = 0;
    long long costoAsignacion = 0;
    long long operacionesAsignacion = 0;
    int intentosLasVegas = 0;
    long long expandidosAstar = 0;
    double msPlanificacion = 0;
    ResultadoModo coord, libre;       // con coordinación / sin coordinación
};

inline int estacionMasConveniente(const Almacen& A, int recogida, int casa) {
    int mejor = -1, mejorCosto = INF;
    for (int e : A.estaciones) {
        int c = A.dist(e)[recogida] + A.dist(casa)[e];
        if (c < mejorCosto) { mejorCosto = c; mejor = e; }
    }
    return mejor;
}

inline Asignacion asignar(Metodo m, const vector<vector<int>>& costo) {
    if (m == VORAZ) return asignarVoraz(costo);
    if (m == BACKTRACKING) return asignarBacktracking(costo);
    return asignarFlujoCostoMinimo(costo);
}

// Agrega una ola a la línea de tiempo global y registra las tareas.
inline void anexarOla(ResultadoModo& res, const PlanOla& plan, const vector<vector<int>>& metas,
                      const vector<int>& pedidoDeRobot) {
    int offset = res.tiempoTotal;
    res.inicioOla.push_back(offset);
    int n = (int)plan.rutas.size();
    if (res.rutas.empty()) res.rutas.assign(n, {});
    for (int r = 0; r < n; r++) {
        const auto& ruta = plan.rutas[r];
        res.rutas[r].insert(res.rutas[r].end(), ruta.begin() + (res.rutas[r].empty() ? 0 : 1), ruta.end());
        if (metas[r].empty()) continue;
        Tarea ta{r, pedidoDeRobot[r], metas[r][0], metas[r][1], offset, -1, -1, offset + (int)ruta.size() - 1};
        int t = 0;
        while (ruta[t] != metas[r][0]) t++;
        ta.tRecogida = offset + t;
        while (ruta[t] != metas[r][1]) t++;
        ta.tEntrega = offset + t;
        // tFin real: primer instante desde el que ya no se mueve
        int fin = (int)ruta.size() - 1;
        while (fin > 0 && ruta[fin - 1] == ruta.back()) fin--;
        ta.tFin = offset + fin;
        res.tareas.push_back(ta);
    }
    for (auto [t, c] : detectarChoques(plan.rutas)) res.choques.push_back({offset + t, c});
    res.tiempoTotal += plan.makespan;
}

inline ResultadoDia simularDia(const Almacen& A, int nRobots, const vector<Pedido>& pedidos, Metodo metodo,
                               mt19937& rng, bool guardarDetalle, bool simularSinCoordinar = true) {
    ResultadoDia res;
    vector<int> casaRobot(A.casas.begin(), A.casas.begin() + nRobots);
    size_t siguiente = 0;
    while (siguiente < pedidos.size()) {
        int k = (int)min<size_t>(nRobots, pedidos.size() - siguiente);
        vector<Pedido> ola(pedidos.begin() + siguiente, pedidos.begin() + siguiente + k);
        siguiente += k;
        res.olas++;

        // Matriz de costos robot x pedido (distancias BFS reales)
        vector<vector<int>> costo(nRobots, vector<int>(k));
        vector<vector<int>> estacion(nRobots, vector<int>(k));
        for (int i = 0; i < nRobots; i++)
            for (int j = 0; j < k; j++) {
                int casa = casaRobot[i], p = ola[j].recogida;
                int e = estacionMasConveniente(A, p, casa);
                estacion[i][j] = e;
                costo[i][j] = A.dist(p)[casa] + A.dist(e)[p] + A.dist(casa)[e];
            }
        Asignacion as = asignar(metodo, costo);
        res.costoAsignacion += as.costo;
        res.operacionesAsignacion += as.operaciones;

        vector<vector<int>> metas(nRobots);
        vector<int> pedidoDeRobot(nRobots, -1);
        for (int j = 0; j < k; j++) {
            int r = as.robotDePedido[j];
            metas[r] = {ola[j].recogida, estacion[r][j], casaRobot[r]};
            pedidoDeRobot[r] = ola[j].id;
        }

        auto t0 = chrono::steady_clock::now();
        PlanOla plan = planearOla(A, casaRobot, metas, rng);
        res.msPlanificacion += chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
        res.intentosLasVegas += plan.intentos;
        res.expandidosAstar += plan.expandidos;

        if (guardarDetalle) anexarOla(res.coord, plan, metas, pedidoDeRobot);
        else res.coord.tiempoTotal += plan.makespan;

        if (simularSinCoordinar) {
            PlanOla libre = planearOlaSinCoordinar(A, casaRobot, metas);
            if (guardarDetalle) anexarOla(res.libre, libre, metas, pedidoDeRobot);
            else {
                res.libre.tiempoTotal += libre.makespan;
                for (auto ch : detectarChoques(libre.rutas)) res.libre.choques.push_back(ch);
            }
        }
    }
    return res;
}

inline vector<Pedido> pedidosAleatorios(const Almacen& A, int cantidad, mt19937& rng) {
    uniform_int_distribution<int> u(0, (int)A.recogidas.size() - 1);
    vector<Pedido> v;
    for (int i = 0; i < cantidad; i++) v.push_back({i + 1, A.recogidas[u(rng)]});
    return v;
}

struct FilaMonteCarlo {
    int robots;
    double media, desviacion, pLimite, choquesSinCoord, intentosLV, msPorDia;
    int minimo, maximo;
};

// Para cada cantidad de robots simula 'dias' días con 'pedidosPorDia' pedidos al azar.
// Se usan los MISMOS días aleatorios para todas las cantidades de robots
// (números aleatorios comunes), así la comparación es justa.
inline vector<FilaMonteCarlo> monteCarlo(const Almacen& A, const vector<int>& robotsLista, int dias,
                                         int pedidosPorDia, int limite, unsigned semilla) {
    vector<FilaMonteCarlo> filas;
    for (int R : robotsLista) {
        mt19937 rngPedidos(semilla), rngLV(semilla + 1);
        vector<double> tiempos;
        double choques = 0, intentos = 0, ms = 0;
        int dentro = 0;
        for (int d = 0; d < dias; d++) {
            auto pedidos = pedidosAleatorios(A, pedidosPorDia, rngPedidos);
            auto t0 = chrono::steady_clock::now();
            auto res = simularDia(A, R, pedidos, FLUJO, rngLV, false, true);
            ms += chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
            tiempos.push_back(res.coord.tiempoTotal);
            choques += res.libre.choques.size();
            intentos += (double)res.intentosLasVegas / res.olas;
            if (res.coord.tiempoTotal <= limite) dentro++;
        }
        double media = 0;
        for (double t : tiempos) media += t;
        media /= dias;
        double var = 0;
        for (double t : tiempos) var += (t - media) * (t - media);
        FilaMonteCarlo f;
        f.robots = R;
        f.media = media;
        f.desviacion = sqrt(var / max(1, dias - 1));
        f.pLimite = (double)dentro / dias;
        f.choquesSinCoord = choques / dias;
        f.intentosLV = intentos / dias;
        f.msPorDia = ms / dias;
        f.minimo = (int)*min_element(tiempos.begin(), tiempos.end());
        f.maximo = (int)*max_element(tiempos.begin(), tiempos.end());
        filas.push_back(f);
    }
    return filas;
}
