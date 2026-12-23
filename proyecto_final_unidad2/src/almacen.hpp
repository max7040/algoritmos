// almacen.hpp
// Modelo del almacén como GRAFO: cada celda transitable es un vértice y
// cada par de celdas vecinas (arriba, abajo, izquierda, derecha) es una arista.
//
// Símbolos del mapa:
//   '#'  pared            (no transitable)
//   'S'  estantería       (no transitable; los productos están aquí)
//   '.'  pasillo
//   'E'  estación de entrega (donde el robot deja el pedido)
//   'P'  estacionamiento (casa de un robot)
//
// Las celdas '.' pegadas a una estantería son PUNTOS DE RECOGIDA.
#pragma once
#include <algorithm>
#include <fstream>
#include <queue>
#include <string>
#include <vector>
using namespace std;

const int INF = 1000000000;

struct Almacen {
    int filas = 0, cols = 0;
    vector<string> g;
    vector<vector<int>> ady;          // lista de adyacencia (grafo)
    vector<int> casas, estaciones, recogidas;
    mutable vector<vector<int>> cacheDist;  // BFS memorizados por origen

    int id(int f, int c) const { return f * cols + c; }
    int fila(int x) const { return x / cols; }
    int col(int x) const { return x % cols; }
    int celdas() const { return filas * cols; }
    char en(int x) const { return g[fila(x)][col(x)]; }
    bool transitable(int x) const { return en(x) != '#' && en(x) != 'S'; }

    // Construye listas de casas, estaciones, recogidas y la adyacencia.
    void preparar() {
        cols = 0;
        for (auto& s : g) cols = max(cols, (int)s.size());
        for (auto& s : g) s.resize(cols, '#');
        filas = (int)g.size();
        casas.clear(); estaciones.clear(); recogidas.clear();
        ady.assign(celdas(), {});
        cacheDist.assign(celdas(), {});
        const int df[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
        for (int f = 0; f < filas; f++)
            for (int c = 0; c < cols; c++) {
                int x = id(f, c);
                if (!transitable(x)) continue;
                bool junto_a_estante = false;
                for (int k = 0; k < 4; k++) {
                    int nf = f + df[k], nc = c + dc[k];
                    if (nf < 0 || nf >= filas || nc < 0 || nc >= cols) continue;
                    int y = id(nf, nc);
                    if (transitable(y)) ady[x].push_back(y);
                    if (en(y) == 'S') junto_a_estante = true;
                }
                if (en(x) == 'P') casas.push_back(x);
                else if (en(x) == 'E') estaciones.push_back(x);
                else if (junto_a_estante) recogidas.push_back(x);
            }
    }

    bool cargar(const string& ruta) {
        ifstream in(ruta);
        if (!in) return false;
        g.clear();
        string linea;
        while (getline(in, linea)) {
            if (!linea.empty() && linea.back() == '\r') linea.pop_back();
            if (!linea.empty()) g.push_back(linea);
        }
        if (g.empty()) return false;
        preparar();
        return true;
    }

    void guardar(const string& ruta) const {
        ofstream out(ruta);
        for (auto& s : g) out << s << "\n";
    }

    // Genera un almacén de bx bloques de estanterías a lo ancho y by a lo alto.
    // Arriba hay estaciones de entrega, abajo los estacionamientos de robots.
    static Almacen generar(int bx, int by) {
        Almacen a;
        int cols = 5 * bx + 5;
        auto pared = string(cols, '#');
        auto pasillo = [&]() { string r(cols, '#'); for (int c = 1; c < cols - 1; c++) r[c] = '.'; return r; };
        a.g.push_back(pared);
        string est = pared;                       // estaciones en bolsillos
        for (int c = 3; c < cols - 2; c += 7) est[c] = 'E';
        a.g.push_back(est);
        a.g.push_back(pasillo());
        for (int b = 0; b < by; b++) {
            string r = pasillo();
            for (int k = 0; k < bx; k++)
                for (int j = 0; j < 4; j++) r[3 + 5 * k + j] = 'S';
            a.g.push_back(r);
            a.g.push_back(r);
            a.g.push_back(pasillo());
        }
        string par = pared;                       // estacionamientos en bolsillos
        for (int c = 1; c < cols - 1; c += 2) par[c] = 'P';
        a.g.push_back(par);
        a.g.push_back(pared);
        a.preparar();
        return a;
    }

    // BFS desde 'origen': distancia mínima (en pasos) a todas las celdas.
    // O(V + E). Se memoriza porque se consulta muchísimas veces.
    const vector<int>& dist(int origen) const {
        vector<int>& d = cacheDist[origen];
        if (!d.empty()) return d;
        d.assign(celdas(), INF);
        queue<int> q;
        d[origen] = 0;
        q.push(origen);
        while (!q.empty()) {
            int u = q.front(); q.pop();
            for (int v : ady[u])
                if (d[v] == INF) { d[v] = d[u] + 1; q.push(v); }
        }
        return d;
    }

    // Camino más corto de a hasta b (incluye ambos), usando la tabla BFS de b.
    vector<int> caminoBFS(int a, int b) const {
        const vector<int>& d = dist(b);
        vector<int> camino;
        if (d[a] >= INF) return camino;
        int x = a;
        camino.push_back(x);
        while (x != b) {
            for (int y : ady[x])
                if (d[y] == d[x] - 1) { x = y; break; }
            camino.push_back(x);
        }
        return camino;
    }
};
