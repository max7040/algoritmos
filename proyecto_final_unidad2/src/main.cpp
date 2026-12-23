// main.cpp — Robots de almacén sin choques
// Proyecto final, Unidad II — Análisis y Diseño de Algoritmos (SIS214)
//
// Compilar (desde la carpeta del proyecto):
//   g++ -O2 -std=c++17 src/main.cpp -o almacen
// Ejecutar:
//   ./almacen                  (demo + Monte Carlo + benchmark)
//   ./almacen demo             (solo la demo, rápido)
// Opciones: --robots N  --pedidos M  --semilla S  --metodo voraz|flujo|backtracking
//           --dias D  --limite T
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "simulacion.hpp"

namespace fs = std::filesystem;

struct Config {
    string modo = "todo";
    int robots = 8, pedidos = 40, dias = 200, limite = 700;
    unsigned semilla = 7;
    Metodo metodo = FLUJO;
};

Config leerArgs(int argc, char** argv) {
    Config c;
    for (int i = 1; i < argc; i++) {
        string a = argv[i];
        auto sig = [&]() { return i + 1 < argc ? string(argv[++i]) : string(); };
        if (a == "--robots") c.robots = stoi(sig());
        else if (a == "--pedidos") c.pedidos = stoi(sig());
        else if (a == "--semilla") c.semilla = (unsigned)stoul(sig());
        else if (a == "--dias") c.dias = stoi(sig());
        else if (a == "--limite") c.limite = stoi(sig());
        else if (a == "--metodo") {
            string m = sig();
            c.metodo = m == "voraz" ? VORAZ : m == "backtracking" ? BACKTRACKING : FLUJO;
        } else c.modo = a;
    }
    return c;
}

// ---------- utilidades para escribir JSON a mano ----------
string jsonLista(const vector<int>& v) {
    ostringstream o;
    o << "[";
    for (size_t i = 0; i < v.size(); i++) o << (i ? "," : "") << v[i];
    o << "]";
    return o.str();
}

string jsonModo(const ResultadoModo& m) {
    ostringstream o;
    o << "{\"tiempo\":" << m.tiempoTotal << ",\"olas\":" << jsonLista(m.inicioOla) << ",\"rutas\":[";
    for (size_t r = 0; r < m.rutas.size(); r++) o << (r ? "," : "") << jsonLista(m.rutas[r]);
    o << "],\"tareas\":[";
    for (size_t i = 0; i < m.tareas.size(); i++) {
        auto& t = m.tareas[i];
        o << (i ? "," : "") << "{\"robot\":" << t.robot << ",\"pedido\":" << t.pedido << ",\"recogida\":" << t.recogida
          << ",\"estacion\":" << t.estacion << ",\"tInicio\":" << t.tInicio << ",\"tRecogida\":" << t.tRecogida
          << ",\"tEntrega\":" << t.tEntrega << ",\"tFin\":" << t.tFin << "}";
    }
    o << "],\"choques\":[";
    for (size_t i = 0; i < m.choques.size(); i++)
        o << (i ? "," : "") << "[" << m.choques[i].first << "," << m.choques[i].second << "]";
    o << "]}";
    return o.str();
}

// ---------- benchmarks ----------
struct FilaBenchAsig { int n; double usVoraz, usFlujo, usBT; double opsFlujo, opsBT; double brechaVoraz; bool flujoOptimo; };

vector<FilaBenchAsig> benchAsignacion(unsigned semilla) {
    vector<FilaBenchAsig> filas;
    mt19937 rng(semilla);
    uniform_int_distribution<int> u(1, 100);
    for (int n = 2; n <= 10; n++) {
        int reps = n <= 8 ? 40 : 10;
        FilaBenchAsig f{n, 0, 0, 0, 0, 0, 0, true};
        for (int r = 0; r < reps; r++) {
            vector<vector<int>> c(n, vector<int>(n));
            for (auto& fila : c) for (auto& x : fila) x = u(rng);
            auto medir = [&](auto fn, double& acum) {
                auto t0 = chrono::steady_clock::now();
                auto res = fn(c);
                acum += chrono::duration<double, micro>(chrono::steady_clock::now() - t0).count();
                return res;
            };
            auto v = medir(asignarVoraz, f.usVoraz);
            auto fl = medir(asignarFlujoCostoMinimo, f.usFlujo);
            auto bt = medir(asignarBacktracking, f.usBT);
            f.opsFlujo += fl.operaciones;
            f.opsBT += bt.operaciones;
            f.brechaVoraz += 100.0 * (v.costo - bt.costo) / bt.costo;
            if (fl.costo != bt.costo) f.flujoOptimo = false;
        }
        f.usVoraz /= reps; f.usFlujo /= reps; f.usBT /= reps;
        f.opsFlujo /= reps; f.opsBT /= reps; f.brechaVoraz /= reps;
        filas.push_back(f);
    }
    return filas;
}

struct FilaBenchPlan { string escenario; int celdas, robots; double msPorOla, expandidosPorOla, intentosPorOla; };

vector<FilaBenchPlan> benchPlanificador(const Almacen& base, unsigned semilla) {
    vector<FilaBenchPlan> filas;
    auto correr = [&](const Almacen& A, int R, const string& esc) {
        mt19937 rng(semilla), rngLV(semilla + 1);
        double ms = 0, exp = 0, intentos = 0;
        int olas = 0;
        for (int d = 0; d < 3; d++) {
            auto ped = pedidosAleatorios(A, 3 * R, rng);
            auto res = simularDia(A, R, ped, FLUJO, rngLV, false, false);
            ms += res.msPlanificacion; exp += res.expandidosAstar; intentos += res.intentosLasVegas; olas += res.olas;
        }
        int libres = 0;
        for (int x = 0; x < A.celdas(); x++) libres += A.transitable(x);
        filas.push_back({esc, libres, R, ms / olas, exp / olas, intentos / olas});
    };
    for (int R = 2; R <= (int)base.casas.size() - 1; R += 2) correr(base, R, "robots");
    for (int bx = 2; bx <= 12; bx += 2) {
        Almacen A = Almacen::generar(bx, max(2, bx / 2));
        correr(A, min(8, (int)A.casas.size()), "tamano");
    }
    return filas;
}

int main(int argc, char** argv) {
    Config cfg = leerArgs(argc, argv);
    fs::create_directories("mapas");
    fs::create_directories("resultados");
    fs::create_directories("visor");

    Almacen A;
    if (!A.cargar("mapas/almacen.txt")) {
        A = Almacen::generar(6, 3);
        A.guardar("mapas/almacen.txt");
        cout << "Mapa generado en mapas/almacen.txt\n";
    }
    if (cfg.robots > (int)A.casas.size()) cfg.robots = (int)A.casas.size();
    int libres = 0;
    for (int x = 0; x < A.celdas(); x++) libres += A.transitable(x);

    cout << "=====================================================\n";
    cout << "  ROBOTS DE ALMACEN SIN CHOQUES  (ADA - Unidad II)\n";
    cout << "=====================================================\n";
    cout << "Almacen " << A.filas << "x" << A.cols << " | celdas transitables: " << libres
         << " | puntos de recogida: " << A.recogidas.size() << " | estaciones: " << A.estaciones.size()
         << " | estacionamientos: " << A.casas.size() << "\n\n";

    // ---------------- DEMO ----------------
    mt19937 rngPed(cfg.semilla);
    auto pedidos = pedidosAleatorios(A, cfg.pedidos, rngPed);
    mt19937 rngLV(cfg.semilla + 1);
    auto demo = simularDia(A, cfg.robots, pedidos, cfg.metodo, rngLV, true, true);

    cout << "[DEMO] " << cfg.robots << " robots, " << cfg.pedidos << " pedidos, asignacion: " << nombreMetodo(cfg.metodo) << "\n";
    cout << "  Olas de trabajo ........................ " << demo.olas << "\n";
    cout << "  SIN coordinacion: tiempo " << demo.libre.tiempoTotal << " ticks, CHOQUES: " << demo.libre.choques.size() << "\n";
    cout << "  CON coordinacion: tiempo " << demo.coord.tiempoTotal << " ticks, choques: "
         << detectarChoques(demo.coord.rutas).size() << "\n";
    cout << "  Costo para evitar choques ............. +"
         << fixed << setprecision(1) << 100.0 * (demo.coord.tiempoTotal - demo.libre.tiempoTotal) / demo.libre.tiempoTotal
         << "% de tiempo\n";
    cout << "  Intentos Las Vegas (total) ............ " << demo.intentosLasVegas << " en " << demo.olas << " olas\n";
    cout << "  Estados expandidos por A* ............. " << demo.expandidosAstar << "\n";
    cout << "  Tiempo de calculo de rutas ............ " << setprecision(2) << demo.msPlanificacion << " ms\n\n";

    // Comparar los tres métodos de asignación sobre el MISMO día
    cout << "[ASIGNACION] mismo dia, distintos metodos\n";
    cout << "  metodo               costo(pasos)  tiempo turno  operaciones\n";
    ostringstream jsonComp;
    jsonComp << "[";
    Metodo metodos[3] = {VORAZ, FLUJO, BACKTRACKING};
    for (int i = 0; i < 3; i++) {
        mt19937 r2(cfg.semilla + 1);
        auto res = simularDia(A, cfg.robots, pedidos, metodos[i], r2, false, false);
        cout << "  " << left << setw(20) << nombreMetodo(metodos[i]) << right << setw(13) << res.costoAsignacion
             << setw(14) << res.coord.tiempoTotal << setw(13) << res.operacionesAsignacion << "\n";
        jsonComp << (i ? "," : "") << "{\"metodo\":\"" << nombreMetodo(metodos[i]) << "\",\"costo\":" << res.costoAsignacion
                 << ",\"tiempo\":" << res.coord.tiempoTotal << ",\"operaciones\":" << res.operacionesAsignacion << "}";
    }
    jsonComp << "]";
    cout << "\n";

    string jsonMC = "null", jsonBA = "null", jsonBP = "null";

    if (cfg.modo == "todo") {
        // ---------------- MONTE CARLO ----------------
        vector<int> lista;
        for (int R = 2; R <= (int)A.casas.size() - 1; R += 2) lista.push_back(R);
        int pedDia = 60;
        cout << "[MONTE CARLO] " << cfg.dias << " dias simulados x " << pedDia << " pedidos/dia, limite del turno: "
             << cfg.limite << " ticks\n";
        auto mc = monteCarlo(A, lista, cfg.dias, pedDia, cfg.limite, cfg.semilla);
        cout << "  robots  tiempo medio   desv   min   max  P(<=limite)  choques evitados/dia\n";
        ofstream csv("resultados/montecarlo.csv");
        csv << "robots,tiempo_medio,desviacion,minimo,maximo,p_limite,choques_sin_coord,intentos_lv_por_ola,ms_por_dia\n";
        ostringstream j;
        j << "{\"dias\":" << cfg.dias << ",\"pedidos\":" << pedDia << ",\"limite\":" << cfg.limite << ",\"filas\":[";
        for (size_t i = 0; i < mc.size(); i++) {
            auto& f = mc[i];
            cout << setw(8) << f.robots << setw(14) << setprecision(1) << f.media << setw(7) << f.desviacion << setw(6)
                 << f.minimo << setw(6) << f.maximo << setw(12) << setprecision(1) << 100 * f.pLimite << "%"
                 << setw(18) << f.choquesSinCoord << "\n";
            csv << f.robots << "," << f.media << "," << f.desviacion << "," << f.minimo << "," << f.maximo << ","
                << f.pLimite << "," << f.choquesSinCoord << "," << f.intentosLV << "," << f.msPorDia << "\n";
            j << (i ? "," : "") << "{\"robots\":" << f.robots << ",\"media\":" << f.media << ",\"desv\":" << f.desviacion
              << ",\"min\":" << f.minimo << ",\"max\":" << f.maximo << ",\"pLimite\":" << f.pLimite
              << ",\"choques\":" << f.choquesSinCoord << ",\"intentos\":" << f.intentosLV << "}";
        }
        j << "]}";
        jsonMC = j.str();
        cout << "\n";

        // ---------------- BENCHMARK ----------------
        cout << "[BENCHMARK] asignacion (n robots = n pedidos, costos al azar)\n";
        cout << "   n   voraz(us)   flujo(us)  backtr(us)   ops flujo    ops backtr  brecha voraz  flujo=optimo\n";
        auto ba = benchAsignacion(cfg.semilla);
        ofstream csvA("resultados/benchmark_asignacion.csv");
        csvA << "n,us_voraz,us_flujo,us_backtracking,ops_flujo,ops_backtracking,brecha_voraz_pct,flujo_optimo\n";
        ostringstream ja;
        ja << "[";
        for (size_t i = 0; i < ba.size(); i++) {
            auto& f = ba[i];
            cout << setw(4) << f.n << setw(12) << setprecision(2) << f.usVoraz << setw(12) << f.usFlujo << setw(12)
                 << f.usBT << setw(12) << setprecision(0) << f.opsFlujo << setw(14) << f.opsBT << setw(12)
                 << setprecision(1) << f.brechaVoraz << "%" << setw(14) << (f.flujoOptimo ? "si" : "NO") << "\n";
            csvA << f.n << "," << f.usVoraz << "," << f.usFlujo << "," << f.usBT << "," << f.opsFlujo << ","
                 << f.opsBT << "," << f.brechaVoraz << "," << f.flujoOptimo << "\n";
            ja << (i ? "," : "") << "{\"n\":" << f.n << ",\"voraz\":" << f.usVoraz << ",\"flujo\":" << f.usFlujo
               << ",\"bt\":" << f.usBT << ",\"opsFlujo\":" << f.opsFlujo << ",\"opsBT\":" << f.opsBT
               << ",\"brecha\":" << f.brechaVoraz << ",\"optimo\":" << (f.flujoOptimo ? "true" : "false") << "}";
        }
        ja << "]";
        jsonBA = ja.str();
        cout << "\n[BENCHMARK] planificador A* espacio-tiempo\n";
        cout << "  escenario  celdas  robots   ms/ola   estados/ola  intentos LV/ola\n";
        auto bp = benchPlanificador(A, cfg.semilla);
        ofstream csvP("resultados/benchmark_planificador.csv");
        csvP << "escenario,celdas,robots,ms_por_ola,estados_por_ola,intentos_por_ola\n";
        ostringstream jp;
        jp << "[";
        for (size_t i = 0; i < bp.size(); i++) {
            auto& f = bp[i];
            cout << "  " << left << setw(9) << f.escenario << right << setw(7) << f.celdas << setw(8) << f.robots
                 << setw(9) << setprecision(2) << f.msPorOla << setw(14) << setprecision(0) << f.expandidosPorOla
                 << setw(17) << setprecision(2) << f.intentosPorOla << "\n";
            csvP << f.escenario << "," << f.celdas << "," << f.robots << "," << f.msPorOla << ","
                 << f.expandidosPorOla << "," << f.intentosPorOla << "\n";
            jp << (i ? "," : "") << "{\"escenario\":\"" << f.escenario << "\",\"celdas\":" << f.celdas
               << ",\"robots\":" << f.robots << ",\"ms\":" << f.msPorOla << ",\"estados\":" << f.expandidosPorOla
               << ",\"intentos\":" << f.intentosPorOla << "}";
        }
        jp << "]";
        jsonBP = jp.str();
        cout << "\n";
    }

    // ---------------- EXPORTAR PARA EL VISOR ----------------
    ofstream js("visor/datos.js");
    js << setprecision(4) << defaultfloat;
    js << "// Generado por almacen.exe — no editar a mano\nwindow.DATOS = {\n";
    js << "\"mapa\":[";
    for (int f = 0; f < A.filas; f++) js << (f ? "," : "") << "\"" << A.g[f] << "\"";
    js << "],\n\"robots\":" << cfg.robots << ",\"metodo\":\"" << nombreMetodo(cfg.metodo) << "\",\"semilla\":" << cfg.semilla
       << ",\"olas\":" << demo.olas << ",\"intentosLV\":" << demo.intentosLasVegas
       << ",\"expandidos\":" << demo.expandidosAstar << ",\"msPlan\":" << demo.msPlanificacion << ",\n";
    js << "\"pedidos\":[";
    for (size_t i = 0; i < pedidos.size(); i++) js << (i ? "," : "") << "{\"id\":" << pedidos[i].id << ",\"recogida\":" << pedidos[i].recogida << "}";
    js << "],\n\"coord\":" << jsonModo(demo.coord) << ",\n\"libre\":" << jsonModo(demo.libre) << ",\n";
    js << "\"comparacion\":" << jsonComp.str() << ",\n\"montecarlo\":" << jsonMC << ",\n\"benchAsignacion\":" << jsonBA
       << ",\n\"benchPlanificador\":" << jsonBP << "\n};\n";
    cout << "Listo: abre visor/index.html en el navegador para ver la simulacion.\n";
    return 0;
}
