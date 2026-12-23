// asignacion.hpp
// ¿Qué robot atiende qué pedido?  Tres formas de resolverlo:
//
//  1. VORAZ: cada pedido (en orden de llegada) toma el robot libre más cercano.
//     Rápido, O(k·n), pero no garantiza el óptimo.
//  2. FLUJO DE COSTO MÍNIMO: se arma una red
//        fuente -> robots -> pedidos -> sumidero   (capacidad 1 en cada arista)
//     y se envía el flujo máximo con el menor costo total. Cada unidad de flujo
//     es "un robot atiende un pedido". Los caminos de aumento se buscan con
//     BELLMAN-FORD porque el grafo residual tiene costos negativos.
//     Óptimo. O(k · V · E).
//  3. BACKTRACKING con poda (ramificación y acotación): prueba asignaciones
//     y corta las ramas cuyo costo parcial ya supera al mejor encontrado.
//     Óptimo pero exponencial: solo sirve para pocos robots. Se usa para
//     COMPROBAR que el flujo da el óptimo.
//
// costo[i][j] = costo (pasos) de que el robot i atienda el pedido j.
// Se exige k = #pedidos <= n = #robots.
#pragma once
#include <climits>
#include <vector>
using namespace std;

struct Asignacion {
    vector<int> robotDePedido;  // robotDePedido[j] = robot que atiende el pedido j
    long long costo = 0;
    long long operaciones = 0;  // relajaciones / nodos explorados (para el análisis)
};

inline Asignacion asignarVoraz(const vector<vector<int>>& costo) {
    int n = (int)costo.size(), k = n ? (int)costo[0].size() : 0;
    Asignacion a;
    a.robotDePedido.assign(k, -1);
    vector<bool> ocupado(n, false);
    for (int j = 0; j < k; j++) {
        int mejor = -1;
        for (int i = 0; i < n; i++) {
            a.operaciones++;
            if (!ocupado[i] && (mejor == -1 || costo[i][j] < costo[mejor][j])) mejor = i;
        }
        ocupado[mejor] = true;
        a.robotDePedido[j] = mejor;
        a.costo += costo[mejor][j];
    }
    return a;
}

struct RedFlujo {
    struct Arista { int a, cap, costo, rev; };
    vector<vector<Arista>> g;
    explicit RedFlujo(int n) : g(n) {}
    void agregar(int u, int v, int cap, int costo) {
        g[u].push_back({v, cap, costo, (int)g[v].size()});
        g[v].push_back({u, 0, -costo, (int)g[u].size() - 1});
    }
};

inline Asignacion asignarFlujoCostoMinimo(const vector<vector<int>>& costo) {
    int n = (int)costo.size(), k = n ? (int)costo[0].size() : 0;
    int S = 0, T = n + k + 1, V = n + k + 2;
    RedFlujo red(V);
    for (int i = 0; i < n; i++) red.agregar(S, 1 + i, 1, 0);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < k; j++) red.agregar(1 + i, 1 + n + j, 1, costo[i][j]);
    for (int j = 0; j < k; j++) red.agregar(1 + n + j, T, 1, 0);

    Asignacion a;
    for (int flujo = 0; flujo < k; flujo++) {
        // Bellman-Ford: camino de costo mínimo de S a T en la red residual.
        vector<long long> d(V, LLONG_MAX);
        vector<int> pv(V, -1), pe(V, -1);
        d[S] = 0;
        for (int it = 0; it < V - 1; it++) {
            bool cambio = false;
            for (int u = 0; u < V; u++) {
                if (d[u] == LLONG_MAX) continue;
                for (int e = 0; e < (int)red.g[u].size(); e++) {
                    auto& ar = red.g[u][e];
                    a.operaciones++;
                    if (ar.cap > 0 && d[u] + ar.costo < d[ar.a]) {
                        d[ar.a] = d[u] + ar.costo;
                        pv[ar.a] = u; pe[ar.a] = e;
                        cambio = true;
                    }
                }
            }
            if (!cambio) break;  // ya convergió
        }
        if (d[T] == LLONG_MAX) break;
        for (int v = T; v != S; v = pv[v]) {  // aumentar 1 unidad
            auto& ar = red.g[pv[v]][pe[v]];
            ar.cap -= 1;
            red.g[v][ar.rev].cap += 1;
        }
        a.costo += d[T];
    }
    a.robotDePedido.assign(k, -1);
    for (int i = 0; i < n; i++)
        for (auto& ar : red.g[1 + i])
            if (ar.a > n && ar.a <= n + k && ar.cap == 0) a.robotDePedido[ar.a - 1 - n] = i;
    return a;
}

inline void backtrack(const vector<vector<int>>& costo, int j, long long parcial, vector<bool>& usado,
                      vector<int>& actual, Asignacion& mejor) {
    int n = (int)costo.size(), k = (int)costo[0].size();
    mejor.operaciones++;
    if (parcial >= mejor.costo) return;  // PODA: esta rama no puede mejorar
    if (j == k) { mejor.costo = parcial; mejor.robotDePedido = actual; return; }
    for (int i = 0; i < n; i++)
        if (!usado[i]) {
            usado[i] = true; actual[j] = i;
            backtrack(costo, j + 1, parcial + costo[i][j], usado, actual, mejor);
            usado[i] = false;  // retroceso
        }
}

inline Asignacion asignarBacktracking(const vector<vector<int>>& costo) {
    int n = (int)costo.size(), k = n ? (int)costo[0].size() : 0;
    Asignacion mejor = asignarVoraz(costo);  // cota inicial: la solución voraz
    mejor.costo += 1;                         // para que el óptimo (aunque sea igual) se registre
    mejor.operaciones = 0;
    vector<bool> usado(n, false);
    vector<int> actual(k, -1);
    backtrack(costo, 0, 0, usado, actual, mejor);
    return mejor;
}
