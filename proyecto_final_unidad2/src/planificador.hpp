// planificador.hpp
// Planificación de rutas SIN CHOQUES para varios robots a la vez.
//
// Idea central: el grafo del almacén se "estira" en el tiempo. Un estado ya no
// es solo una celda, sino el par (celda, instante t). Desde (c, t) se puede ir a
// (vecino, t+1) o ESPERAR en (c, t+1). Así un robot puede esquivar a otro
// desviándose o esperando.
//
//  - A* espacio-tiempo: búsqueda informada sobre ese grafo; la heurística es la
//    distancia BFS real a la meta (admisible y consistente).
//  - Tabla de reservas: los robots se planean uno por uno (por prioridad) y cada
//    uno reserva sus (celda, t) y sus movimientos; los siguientes los evitan.
//  - Las Vegas: si un orden de prioridades no encuentra plan dentro del
//    horizonte, se baraja el orden al azar y se reintenta. El resultado siempre
//    es correcto (sin choques); lo aleatorio es cuántos intentos se necesitan.
#pragma once
#include <numeric>
#include <random>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include "almacen.hpp"

struct Reservas {
    int N;
    unordered_set<long long> vert;   // (celda, t) ocupados
    unordered_set<long long> arist;  // movimientos (a -> b saliendo en t)
    vector<int> fijoDesde;           // la celda queda ocupada desde t para siempre
    vector<int> ultimoUso;           // último t en que alguien pasa por la celda

    explicit Reservas(int n) : N(n), fijoDesde(n, INF), ultimoUso(n, -1) {}
    long long kv(int c, int t) const { return (long long)t * N + c; }
    long long ke(int a, int b, int t) const { return ((long long)t * N + a) * N + b; }

    // ¿Puedo estar en c en el instante t?  (conflicto de vértice)
    bool celdaLibre(int c, int t) const { return t < fijoDesde[c] && !vert.count(kv(c, t)); }
    // ¿Puedo moverme a->b entre t y t+1 sin cruzarme con alguien que va b->a? (conflicto de arista)
    bool movLibre(int a, int b, int t) const { return !arist.count(ke(b, a, t)); }

    void reservar(const vector<int>& ruta) {
        for (int t = 0; t < (int)ruta.size(); t++) {
            vert.insert(kv(ruta[t], t));
            ultimoUso[ruta[t]] = max(ultimoUso[ruta[t]], t);
            if (t + 1 < (int)ruta.size() && ruta[t] != ruta[t + 1]) arist.insert(ke(ruta[t], ruta[t + 1], t));
        }
        int c = ruta.back();  // al terminar el robot se queda estacionado
        fijoDesde[c] = min(fijoDesde[c], (int)ruta.size() - 1);
    }
};

// A* espacio-tiempo para la ruta completa de un robot:
//   casa -> metas[0] (recogida) -> metas[1] (estación) -> metas[2] (casa)
// El estado es (celda, t, etapa): 'etapa' dice qué meta toca. Al pisar la meta
// de la etapa actual se pasa a la siguiente. Planear todo junto (y no tramo por
// tramo) evita quedar "atrapado" al final de un tramo.
// La última meta es donde el robot se queda estacionado, así que solo se acepta
// llegar cuando nadie más vaya a pasar por esa celda después.
// Devuelve las posiciones para t = 0, 1, ..., llegada (vacío si no hay ruta).
inline vector<int> planearRobot(const Almacen& A, const Reservas& R, int casa, const vector<int>& metas,
                                int tMax, long long& expandidos) {
    const int L = (int)metas.size();
    const long long N = A.celdas();
    vector<long long> resto(L, 0);  // distancia ideal de la meta e a la última meta
    for (int e = L - 2; e >= 0; e--) resto[e] = resto[e + 1] + A.dist(metas[e + 1])[metas[e]];
    auto h = [&](int c, int e) -> long long { return A.dist(metas[e])[c] + resto[e]; };  // heurística admisible
    auto key = [&](int c, int t, int e) { return ((long long)t * N + c) * L + e; };
    auto avanzar = [&](int c, int e) { while (e < L - 1 && c == metas[e]) e++; return e; };

    if (h(casa, 0) >= INF) return {};
    using Estado = tuple<long long, int, int, int>;  // f = t + h, t, celda, etapa
    priority_queue<Estado, vector<Estado>, greater<Estado>> pq;
    unordered_map<long long, long long> padre;
    int e0 = avanzar(casa, 0);
    pq.push({h(casa, e0), 0, casa, e0});
    padre[key(casa, 0, e0)] = -1;

    while (!pq.empty()) {
        auto [f, t, c, e] = pq.top();
        pq.pop();
        expandidos++;
        if (e == L - 1 && c == metas[e] && t > R.ultimoUso[c]) {  // META FINAL
            vector<int> ruta;
            for (long long k = key(c, t, e); k != -1; k = padre[k]) ruta.push_back((int)((k / L) % N));
            reverse(ruta.begin(), ruta.end());
            return ruta;
        }
        if (t >= tMax) continue;
        auto probar = [&](int nc) {
            int nt = t + 1;
            int ne = avanzar(nc, e);
            if (nt + h(nc, ne) > tMax) return;             // ya no llega a tiempo
            if (!R.celdaLibre(nc, nt)) return;             // alguien estará ahí (choque de vértice)
            if (nc != c && !R.movLibre(c, nc, t)) return;  // nos cruzaríamos de frente (choque de arista)
            long long k = key(nc, nt, ne);
            if (padre.count(k)) return;                    // estado ya visto (mismo costo t)
            padre[k] = key(c, t, e);
            pq.push({nt + h(nc, ne), nt, nc, ne});
        };
        probar(c);                           // esperar
        for (int nc : A.ady[c]) probar(nc);  // moverse
    }
    return {};
}

// Longitud de la ruta ignorando a los demás robots (solo BFS).
inline int largoIdeal(const Almacen& A, int casa, const vector<int>& metas) {
    int total = 0, x = casa;
    for (int m : metas) { total += A.dist(m)[x]; x = m; }
    return total;
}

struct PlanOla {
    vector<vector<int>> rutas;  // rutas[r][t] = celda del robot r en el instante t
    int makespan = 0;           // instante en que termina el último robot
    int intentos = 0;           // intentos de Las Vegas
    long long expandidos = 0;   // estados que expandió A*
};

// Planificación priorizada + reintentos Las Vegas.
// metas[r] vacío => el robot r no tiene pedido en esta ola y se queda en casa.
inline PlanOla planearOla(const Almacen& A, const vector<int>& casaRobot,
                          const vector<vector<int>>& metas, mt19937& rng) {
    int n = (int)casaRobot.size();
    PlanOla plan;
    vector<int> activos;
    int mayor = 0, suma = 0;
    for (int r = 0; r < n; r++)
        if (!metas[r].empty()) {
            activos.push_back(r);
            int L = largoIdeal(A, casaRobot[r], metas[r]);
            mayor = max(mayor, L);
            suma += L;
        }
    // Primer orden (heurístico): los de ruta más larga tienen prioridad.
    vector<int> orden = activos;
    sort(orden.begin(), orden.end(), [&](int x, int y) {
        return largoIdeal(A, casaRobot[x], metas[x]) > largoIdeal(A, casaRobot[y], metas[y]);
    });
    int tMax = mayor + 4 * (int)activos.size() + 20;  // horizonte inicial (ajustado)
    const int INTENTOS_POR_HORIZONTE = 20;

    while (true) {
        for (int k = 0; k < INTENTOS_POR_HORIZONTE; k++) {
            plan.intentos++;
            Reservas R(A.celdas());
            plan.rutas.assign(n, {});
            for (int r = 0; r < n; r++)
                if (metas[r].empty()) { plan.rutas[r] = {casaRobot[r]}; R.reservar(plan.rutas[r]); }
            bool ok = true;
            for (int r : orden) {
                auto ruta = planearRobot(A, R, casaRobot[r], metas[r], tMax, plan.expandidos);
                if (ruta.empty()) { ok = false; break; }
                R.reservar(ruta);
                plan.rutas[r] = ruta;
            }
            if (ok) {
                plan.makespan = 0;
                for (auto& ruta : plan.rutas) plan.makespan = max(plan.makespan, (int)ruta.size() - 1);
                for (auto& ruta : plan.rutas) ruta.resize(plan.makespan + 1, ruta.back());
                return plan;
            }
            shuffle(orden.begin(), orden.end(), rng);  // Las Vegas: nuevo orden al azar
        }
        // Con horizonte = suma de rutas siempre existe plan (cada robot puede
        // esperar en su casa a que terminen los anteriores), así que esto termina.
        tMax = max(tMax * 2, suma + (int)activos.size() + 10);
    }
}

// Planificación INGENUA: cada robot toma su camino BFS sin mirar a nadie.
// Sirve para contar cuántos choques habría sin coordinación.
inline PlanOla planearOlaSinCoordinar(const Almacen& A, const vector<int>& casaRobot,
                                      const vector<vector<int>>& metas) {
    int n = (int)casaRobot.size();
    PlanOla plan;
    plan.rutas.assign(n, {});
    for (int r = 0; r < n; r++) {
        vector<int> ruta = {casaRobot[r]};
        int x = casaRobot[r];
        for (int m : metas[r]) {
            auto c = A.caminoBFS(x, m);
            ruta.insert(ruta.end(), c.begin() + 1, c.end());
            x = m;
        }
        plan.rutas[r] = ruta;
        plan.makespan = max(plan.makespan, (int)ruta.size() - 1);
    }
    for (auto& ruta : plan.rutas) ruta.resize(plan.makespan + 1, ruta.back());
    plan.intentos = 1;
    return plan;
}

// Choques de un conjunto de rutas: dos robots en la misma celda al mismo
// tiempo, o dos robots que intercambian celdas (se cruzan de frente).
// Se cuentan EVENTOS: si un mismo par de robots sigue encimado varios ticks
// seguidos, cuenta como un solo choque. Devuelve pares (t, celda).
inline vector<pair<int, int>> detectarChoques(const vector<vector<int>>& rutas) {
    vector<pair<int, int>> choques;
    if (rutas.empty()) return choques;
    int n = (int)rutas.size(), T = (int)rutas[0].size();
    vector<int> ultimo(n * n, -5);  // último t en que el par (a,b) estuvo chocando
    auto registrar = [&](int a, int b, int t, int celda) {
        int& u = ultimo[a * n + b];
        if (u < t - 1) choques.push_back({t, celda});  // empieza un choque nuevo
        u = t;
    };
    for (int t = 0; t < T; t++)
        for (int a = 0; a < n; a++)
            for (int b = a + 1; b < n; b++) {
                if (rutas[a][t] == rutas[b][t]) registrar(a, b, t, rutas[a][t]);
                else if (t + 1 < T && rutas[a][t] == rutas[b][t + 1] && rutas[b][t] == rutas[a][t + 1])
                    registrar(a, b, t, rutas[a][t + 1]);
            }
    return choques;
}
