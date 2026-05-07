/*
 * ╔══════════════════════════════════════════════════════╗
 * ║   Internet Backbone Congestion & Traffic Management  ║
 * ║   Design & Analysis of Algorithms — Lab Project      ║
 * ║   Subject Code : 24B15CS221                          ║
 * ║   Institute    : JIIT, Noida                         ║
 * ║   Batch        : B7 | 2nd Year Even Sem 2026         ║
 * ╠══════════════════════════════════════════════════════╣
 * ║   Team Members :                                     ║
 * ║     Mradul Kataria   — 2401030299                    ║
 * ║     Shreyas Mishra   — 2401030313                    ║
 * ║     Durlabh Thareja  — 2401030305                    ║
 * ║   Submitted To : Dr. Aastha Maheshwari               ║
 * ╠══════════════════════════════════════════════════════╣
 * ║   Algorithms Implemented:                            ║
 * ║     1. Dijkstra       — Shortest Path Routing        ║
 * ║     2. Greedy         — Priority Traffic Scheduling  ║
 * ║     3. Edmonds-Karp   — Max Flow / BW Management     ║
 * ║     4. DP (Knapsack)  — Fair Bandwidth Allocation    ║
 * ║     5. Backtracking   — Constrained Route Discovery  ║
 * ╠══════════════════════════════════════════════════════╣
 * ║   Compile : g++ -O2 -std=c++17 -o sim network_sim.cpp║
 * ║   Run     : ./sim                                    ║
 * ╚══════════════════════════════════════════════════════╝
 */

#include <iostream>
#include <vector>
#include <queue>
#include <algorithm>
#include <climits>
#include <cstdlib>
#include <ctime>
#include <string>
#include <iomanip>
#include <sstream>
#include <set>

using namespace std;

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//  CONSTANTS & HELPERS
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

const int INF = INT_MAX;

void printLine(char c = '-', int w = 56) {
    cout << string(w, c) << "\n";
}

void printHeader(const string& title) {
    printLine('=');
    int pad = (56 - (int)title.size()) / 2;
    cout << string(pad, ' ') << title << "\n";
    printLine('=');
}

void printSubHeader(const string& title) {
    printLine('-');
    cout << "  " << title << "\n";
    printLine('-');
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//  DATA STRUCTURES
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

struct Link {
    int to;
    int bw;        // capacity in Mbps
    int latency;   // ms
    int load;      // current usage in Mbps

    bool congested() const { return load > bw * 0.8; }
    double util()    const { return (double)load / bw; }
};

struct TrafficFlow {
    int id, src, dst;
    int required;    // Mbps requested
    int allocated;   // Mbps actually given
    int priority;    // 1 = highest, 3 = lowest
    string type;     // voip / video / data
    vector<int> path;

    string typeLabel() const {
        if (type == "voip")  return "[VoIP ]";
        if (type == "video") return "[Video]";
        return "[Data ]";
    }
    string priorityLabel() const {
        if (priority == 1) return "HIGH  ";
        if (priority == 2) return "MEDIUM";
        return "LOW   ";
    }
};

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//  NETWORK CLASS
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

class Network {
    int V;                          // number of routers
    vector<vector<Link>> adj;       // adjacency list
    vector<TrafficFlow> flows;
    vector<vector<int>> cap;        // capacity matrix for max-flow

    // internal: used to restore state between algorithm runs
    vector<vector<Link>> savedAdj;

    void saveState()    { savedAdj = adj; }
    void restoreState() { adj = savedAdj; }

    // ── path to string helper ──
    string pathStr(const vector<int>& p) const {
        if (p.empty()) return "NO PATH";
        string s;
        for (int i = 0; i < (int)p.size(); i++) {
            if (i) s += " -> ";
            s += "R" + to_string(p[i]);
        }
        return s;
    }

public:
    // ── Constructor ──────────────────────────────────
    Network(int v) : V(v), adj(v), cap(v, vector<int>(v, 0)) {}

    int size() const { return V; }

    // ── Add undirected link ───────────────────────────
    void addLink(int u, int v, int bw, int lat) {
        adj[u].push_back({v, bw, lat, 0});
        adj[v].push_back({u, bw, lat, 0});
        cap[u][v] += bw;
        cap[v][u] += bw;
    }

    // ── Add traffic flow ──────────────────────────────
    void addFlow(int src, int dst, int req, int pri, const string& type) {
        flows.push_back({(int)flows.size(), src, dst, req, 0, pri, type, {}});
    }

    // ── Random traffic generator ──────────────────────
    void generateRandomTraffic(int count) {
        const string types[] = {"voip", "video", "data"};
        const int    pris[]  = {1, 2, 3};
        cout << "\n[INFO] Generating " << count << " random traffic flows...\n";
        for (int i = 0; i < count; i++) {
            int s   = rand() % V;
            int d   = rand() % V;
            if (s == d) d = (d + 1) % V;
            int t   = rand() % 3;
            int req = 10 + rand() % 50;
            addFlow(s, d, req, pris[t], types[t]);
            cout << "  Flow " << flows.size()-1
                 << ": R" << s << " -> R" << d
                 << " | " << types[t] << " | " << req << " Mbps\n";
        }
    }

    // ── Print network summary ─────────────────────────
    void printSummary() const {
        printSubHeader("NETWORK SUMMARY");
        cout << "  Routers      : " << V << "\n";
        int linkCount = 0;
        for (auto& ls : adj) linkCount += (int)ls.size();
        cout << "  Links        : " << linkCount / 2 << " (bidirectional)\n";
        cout << "  Traffic Flows: " << flows.size() << "\n";
        int voip=0, video=0, data=0;
        for (auto& f : flows) {
            if (f.type=="voip") voip++;
            else if (f.type=="video") video++;
            else data++;
        }
        cout << "  VoIP (P1)    : " << voip
             << " | Video (P2): " << video
             << " | Data (P3): " << data << "\n";
        printLine();
    }

    // ── Show time complexity ──────────────────────────
    void showComplexity() const {
        printSubHeader("TIME COMPLEXITY ANALYSIS");
        cout << "  Algorithm       Complexity       Space\n";
        printLine('-');
        cout << "  Dijkstra        O((V+E) log V)   O(V)\n";
        cout << "  Greedy          O(F log F)        O(F)\n";
        cout << "  Edmonds-Karp    O(V * E^2)        O(V^2)\n";
        cout << "  DP Allocation   O(F * W)          O(F * W)\n";
        cout << "  Backtracking    O(V!) -> pruned   O(V)\n";
        cout << "\n  V=Routers, E=Links, F=Flows, W=Bandwidth\n";
        printLine();
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM 1 — DIJKSTRA  O((V+E) log V)
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    vector<int> dijkstra(int src, int dst, bool verbose = false) {
        vector<int> dist(V, INF), prev(V, -1);
        priority_queue<pair<int,int>, vector<pair<int,int>>, greater<>> pq;
        dist[src] = 0;
        pq.push({0, src});

        if (verbose)
            cout << "\n[INFO] Dijkstra: finding shortest path R"
                 << src << " -> R" << dst << "\n";

        while (!pq.empty()) {
            auto [d, u] = pq.top(); pq.pop();
            if (d > dist[u]) continue;

            for (auto& lk : adj[u]) {
                // congestion penalty: heavily loaded links cost more
                int penalty = lk.congested() ? 200 : 0;
                int w = lk.latency + penalty;
                if (dist[u] + w < dist[lk.to]) {
                    dist[lk.to] = dist[u] + w;
                    prev[lk.to] = u;
                    pq.push({dist[lk.to], lk.to});
                }
            }
        }

        vector<int> path;
        for (int v = dst; v != -1; v = prev[v]) path.push_back(v);
        reverse(path.begin(), path.end());
        if (path.empty() || path[0] != src) return {};
        return path;
    }

    void runDijkstra() {
        printSubHeader("ALGORITHM 1 — DIJKSTRA (Shortest Path)");
        cout << "  [INFO] Computing shortest paths for all flows...\n\n";

        for (auto& f : flows) {
            f.path = dijkstra(f.src, f.dst);
            f.allocated = f.path.empty() ? 0 : f.required;

            cout << "  Flow " << setw(2) << f.id
                 << " " << f.typeLabel()
                 << " Priority: " << f.priorityLabel()
                 << " | R" << f.src << " -> R" << f.dst << "\n";

            if (f.path.empty()) {
                cout << "  [WARNING] No path found!\n";
            } else {
                cout << "  Path  : " << pathStr(f.path) << "\n";
                cout << "  Status: Routed Successfully\n";
            }
            printLine('-');
        }
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM 2 — GREEDY PRIORITY SCHEDULING  O(F log F)
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    void greedySchedule(bool verbose = true) {
        if (verbose)
            printSubHeader("ALGORITHM 2 — GREEDY (Priority Scheduling)");

        // Sort: priority 1 (VoIP) served first
        sort(flows.begin(), flows.end(),
             [](const TrafficFlow& a, const TrafficFlow& b) {
                 return a.priority < b.priority;
             });

        if (verbose)
            cout << "  [INFO] Flows sorted by priority. Scheduling...\n\n";

        for (auto& f : flows) {
            f.path = dijkstra(f.src, f.dst);
            if (f.path.empty()) { f.allocated = 0; continue; }

            // find available BW along path
            int avail = INF;
            for (int i = 0; i + 1 < (int)f.path.size(); i++) {
                for (auto& lk : adj[f.path[i]])
                    if (lk.to == f.path[i+1])
                        avail = min(avail, lk.bw - lk.load);
            }
            f.allocated = min(f.required, max(0, avail));

            // commit load on path
            for (int i = 0; i + 1 < (int)f.path.size(); i++)
                for (auto& lk : adj[f.path[i]])
                    if (lk.to == f.path[i+1])
                        lk.load = min(lk.bw, lk.load + f.allocated);

            if (verbose) {
                cout << "  Flow " << setw(2) << f.id
                     << " " << f.typeLabel()
                     << " Priority: " << f.priorityLabel()
                     << " | R" << f.src << " -> R" << f.dst << "\n";
                cout << "  Path     : " << pathStr(f.path) << "\n";
                cout << "  Required : " << f.required << " Mbps"
                     << " | Allocated: " << f.allocated << " Mbps";
                if (f.allocated < f.required)
                    cout << "  [WARNING] Bandwidth limited by congestion";
                cout << "\n";
                cout << "  Status   : "
                     << (f.allocated > 0 ? "Routed Successfully" : "FAILED")
                     << "\n";
                printLine('-');
            }
        }
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM 3 — EDMONDS-KARP MAX FLOW  O(V * E^2)
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    int edmondsKarp(int s, int t) {
        vector<vector<int>> res = cap;
        int maxFlow = 0;

        while (true) {
            // BFS for augmenting path
            vector<int> parent(V, -1);
            queue<int> q;
            q.push(s); parent[s] = s;

            while (!q.empty() && parent[t] == -1) {
                int u = q.front(); q.pop();
                for (int v = 0; v < V; v++) {
                    if (parent[v] == -1 && res[u][v] > 0) {
                        parent[v] = u;
                        q.push(v);
                    }
                }
            }
            if (parent[t] == -1) break;

            // bottleneck
            int pf = INF;
            for (int v = t; v != s; v = parent[v])
                pf = min(pf, res[parent[v]][v]);

            // update residual
            for (int v = t; v != s; v = parent[v]) {
                res[parent[v]][v] -= pf;
                res[v][parent[v]] += pf;
            }
            maxFlow += pf;
        }
        return maxFlow;
    }

    void runMaxFlow() {
        printSubHeader("ALGORITHM 3 — EDMONDS-KARP (Max Flow)");
        cout << "  [INFO] Computing maximum bandwidth between all gateway pairs...\n\n";

        // Show flows between a few key pairs
        vector<pair<int,int>> pairs;
        for (int s = 0; s < V; s++)
            for (int t = s+1; t < V; t++)
                if (!adj[s].empty() || !adj[t].empty())
                    pairs.push_back({s, t});

        // show for first flow's src/dst + R0->RV-1
        set<pair<int,int>> shown;
        shown.insert({0, V-1});
        int mf = edmondsKarp(0, V-1);
        cout << "  R0 -> R" << V-1
             << " | Max Flow = " << mf << " Mbps\n";
        printLine('-');

        for (auto& f : flows) {
            pair<int,int> key = {min(f.src,f.dst), max(f.src,f.dst)};
            if (shown.count(key)) continue;
            shown.insert(key);
            int flow = edmondsKarp(f.src, f.dst);
            cout << "  R" << f.src << " -> R" << f.dst
                 << " | Max Flow = " << flow << " Mbps"
                 << " | Flow requires: " << f.required << " Mbps"
                 << (flow >= f.required ? "  OK" : "  [WARNING] Insufficient capacity")
                 << "\n";
        }
        printLine();
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM 4 — DP FAIR ALLOCATION  O(F * W)
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    void dpFairAllocation(int W = 150) {
        printSubHeader("ALGORITHM 4 — DP KNAPSACK (Fair Bandwidth Allocation)");
        cout << "  [INFO] Total link capacity budget: " << W << " Mbps\n\n";

        int F = flows.size();
        vector<int> req(F), val(F);
        for (int i = 0; i < F; i++) {
            req[i] = flows[i].required;
            // higher priority → higher value for knapsack
            val[i] = (4 - flows[i].priority) * 20 + flows[i].required;
        }

        // dp[i][w] = max value using first i flows, capacity w
        vector<vector<int>> dp(F+1, vector<int>(W+1, 0));
        for (int i = 1; i <= F; i++)
            for (int w = 0; w <= W; w++) {
                dp[i][w] = dp[i-1][w];
                if (req[i-1] <= w)
                    dp[i][w] = max(dp[i][w],
                                   dp[i-1][w - req[i-1]] + val[i-1]);
            }

        // trace back which flows are selected
        int w = W;
        for (int i = F; i >= 1; i--) {
            if (dp[i][w] != dp[i-1][w]) {
                flows[i-1].allocated = flows[i-1].required;
                w -= req[i-1];
            } else {
                flows[i-1].allocated = 0;
            }
            if (!flows[i-1].path.size())
                flows[i-1].path = dijkstra(flows[i-1].src, flows[i-1].dst);
        }

        int totalAlloc = 0, totalReq = 0;
        for (int i = 0; i < F; i++) {
            totalAlloc += flows[i].allocated;
            totalReq   += flows[i].required;
            cout << "  Flow " << setw(2) << i
                 << " " << flows[i].typeLabel()
                 << " Priority: " << flows[i].priorityLabel()
                 << " | Required: " << setw(3) << flows[i].required << " Mbps"
                 << " | Allocated: " << setw(3) << flows[i].allocated << " Mbps"
                 << (flows[i].allocated > 0 ? "  OK" : "  DEFERRED")
                 << "\n";
        }
        printLine('-');
        cout << "  Total Required : " << totalReq   << " Mbps\n";
        cout << "  Total Allocated: " << totalAlloc << " Mbps"
             << " (within " << W << " Mbps budget)\n";
        cout << "  DP Optimal Value: " << dp[F][W] << "\n";
        printLine();
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM 5 — BACKTRACKING  O(V!) pruned
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    bool backtrack(int cur, int dst, int minBW,
                   vector<bool>& vis, vector<int>& path, int depth = 0) {
        if (cur == dst) return true;
        if (depth > V)  return false;   // pruning

        for (auto& lk : adj[cur]) {
            int avail = lk.bw - lk.load;
            if (!vis[lk.to] && avail >= minBW) {
                vis[lk.to] = true;
                path.push_back(lk.to);
                if (backtrack(lk.to, dst, minBW, vis, path, depth+1))
                    return true;
                path.pop_back();
                vis[lk.to] = false;
            }
        }
        return false;
    }

    void runBacktracking() {
        printSubHeader("ALGORITHM 5 — BACKTRACKING (Constrained Routing)");
        cout << "  [INFO] Finding paths with guaranteed minimum bandwidth...\n\n";

        for (auto& f : flows) {
            int minBW = max(1, f.required / 2); // need at least 50% of required
            vector<bool> vis(V, false);
            vector<int>  path = {f.src};
            vis[f.src] = true;

            bool found = backtrack(f.src, f.dst, minBW, vis, path);
            f.path      = found ? path : dijkstra(f.src, f.dst);
            f.allocated = found ? f.required : 0;

            cout << "  Flow " << setw(2) << f.id
                 << " " << f.typeLabel()
                 << " | R" << f.src << " -> R" << f.dst
                 << " | Min BW constraint: " << minBW << " Mbps\n";
            cout << "  Path  : " << pathStr(f.path) << "\n";
            cout << "  Status: "
                 << (found ? "Constrained path found" : "No constrained path — fallback to Dijkstra")
                 << "\n";
            printLine('-');
        }
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  CONGESTION DETECTION
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    void detectCongestion() {
        printSubHeader("CONGESTION ANALYSIS");
        bool any = false;

        for (int u = 0; u < V; u++) {
            for (auto& lk : adj[u]) {
                if (lk.to <= u) continue; // undirected: show once
                double util = lk.util() * 100.0;
                string bar(min(40,(int)(util*0.4)), '#');
                string space(40 - bar.size(), '.');

                cout << "  R" << u << " <-> R" << lk.to
                     << "  [" << bar << space << "] "
                     << fixed << setprecision(1) << util << "%"
                     << "  " << lk.load << "/" << lk.bw << " Mbps";

                if (lk.congested()) {
                    cout << "  [WARNING] CONGESTED";
                    any = true;
                }
                cout << "\n";
            }
        }
        if (!any) cout << "\n  All links within normal capacity.\n";
        printLine();
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  ALGORITHM COMPARISON
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    void compareAlgorithms() {
        printSubHeader("ALGORITHM COMPARISON");

        // --- Greedy run ---
        saveState();
        for (auto& f : flows) { f.allocated = 0; f.path.clear(); }
        // reset loads
        for (auto& ls : adj) for (auto& lk : ls) lk.load = 0;
        greedySchedule(false);
        int greedyTotal = 0, greedyFlows = 0;
        for (auto& f : flows) { greedyTotal += f.allocated; if (f.allocated>0) greedyFlows++; }
        restoreState();

        // --- Dijkstra run ---
        for (auto& f : flows) {
            f.path = dijkstra(f.src, f.dst);
            f.allocated = f.path.empty() ? 0 : f.required;
        }
        int dijkTotal = 0, dijkFlows = 0;
        for (auto& f : flows) { dijkTotal += f.allocated; if (f.allocated>0) dijkFlows++; }

        // --- Max flow ---
        int mf = edmondsKarp(0, V-1);

        // --- DP ---
        for (auto& f : flows) { f.allocated = 0; f.path.clear(); }
        for (auto& ls : adj) for (auto& lk : ls) lk.load = 0;
        // quick DP without print
        int F = flows.size(), W = 150;
        vector<int> req(F), val(F);
        for (int i=0;i<F;i++) { req[i]=flows[i].required; val[i]=(4-flows[i].priority)*20+flows[i].required; }
        vector<vector<int>> dp(F+1, vector<int>(W+1,0));
        for (int i=1;i<=F;i++) for (int w=0;w<=W;w++) {
            dp[i][w]=dp[i-1][w];
            if(req[i-1]<=w) dp[i][w]=max(dp[i][w],dp[i-1][w-req[i-1]]+val[i-1]);
        }
        int ww=W, dpTotal=0, dpFlows=0;
        for (int i=F;i>=1;i--) {
            if(dp[i][ww]!=dp[i-1][ww]) {
                flows[i-1].allocated=flows[i-1].required; ww-=req[i-1]; dpTotal+=flows[i-1].allocated; dpFlows++;
            }
        }

        cout << "\n";
        cout << "  " << setw(22) << left << "Algorithm"
             << setw(18) << "Allocated (Mbps)"
             << setw(14) << "Flows Served"
             << "Notes\n";
        printLine('-');
        cout << "  " << setw(22) << left << "1. Dijkstra"
             << setw(18) << dijkTotal
             << setw(14) << dijkFlows
             << "Ignores load; always finds a path\n";
        cout << "  " << setw(22) << left << "2. Greedy"
             << setw(18) << greedyTotal
             << setw(14) << greedyFlows
             << "Priority-first; fast but suboptimal\n";
        cout << "  " << setw(22) << left << "3. Max Flow (R0->RN)"
             << setw(18) << mf
             << setw(14) << "-"
             << "Network theoretical upper limit\n";
        cout << "  " << setw(22) << left << "4. DP Fair Alloc"
             << setw(18) << dpTotal
             << setw(14) << dpFlows
             << "Optimal within budget; fair\n";

        printLine('-');
        cout << "\n  Key Observations:\n";
        cout << "  - Dijkstra finds paths but ignores current congestion\n";
        cout << "  - Greedy is O(F log F); fast but can starve low-priority flows\n";
        cout << "  - Max Flow (" << mf << " Mbps) is the hard upper bound for R0->R" << V-1 << "\n";
        cout << "  - DP gives the fairest allocation within a fixed bandwidth budget\n";
        cout << "  - Backtracking guarantees minimum BW per path (at cost of speed)\n";
        printLine();
    }

    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    //  INTERACTIVE LINK BUILDER
    // ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
    void inputLinks() {
        int e;
        cout << "  Enter number of links to add: ";
        cin >> e;
        for (int i = 0; i < e; i++) {
            int u, v, bw, lat;
            cout << "  Link " << i+1 << " — enter: src dst bandwidth(Mbps) latency(ms): ";
            cin >> u >> v >> bw >> lat;
            if (u < 0||u >= V||v < 0||v >= V) {
                cout << "  [WARNING] Invalid node IDs (must be 0 to " << V-1 << "). Skipping.\n";
                continue;
            }
            addLink(u, v, bw, lat);
            cout << "  [INFO] Link R" << u << " <-> R" << v
                 << " added (" << bw << " Mbps, " << lat << " ms)\n";
        }
    }

    void inputFlows() {
        int f;
        cout << "  Enter number of flows to add: ";
        cin >> f;
        for (int i = 0; i < f; i++) {
            int s, d, req, pri;
            string type;
            cout << "  Flow " << i+1 << " — enter: src dst required_bw priority(1-3) type(voip/video/data): ";
            cin >> s >> d >> req >> pri >> type;
            if (s < 0||s >= V||d < 0||d >= V) {
                cout << "  [WARNING] Invalid node. Skipping.\n";
                continue;
            }
            pri = max(1, min(3, pri));
            addFlow(s, d, req, pri, type);
            cout << "  [INFO] Flow added: R" << s << " -> R" << d
                 << " | " << type << " | " << req << " Mbps | Priority " << pri << "\n";
        }
    }
};

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//  DEFAULT NETWORK BUILDER
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

Network buildDefaultNetwork() {
    Network net(8);
    // backbone topology — 8 routers, 11 links
    net.addLink(0, 1, 100, 5);
    net.addLink(0, 2,  80, 8);
    net.addLink(1, 3,  60, 3);
    net.addLink(1, 4,  90, 6);
    net.addLink(2, 3,  70, 4);
    net.addLink(2, 5,  50, 9);
    net.addLink(3, 6, 100, 2);
    net.addLink(4, 6,  80, 5);
    net.addLink(4, 7,  60, 7);
    net.addLink(5, 7,  70, 6);
    net.addLink(6, 7,  90, 3);

    net.addFlow(0, 7, 30, 1, "voip");
    net.addFlow(0, 6, 50, 2, "video");
    net.addFlow(1, 7, 20, 1, "voip");
    net.addFlow(2, 6, 40, 3, "data");
    net.addFlow(0, 5, 25, 2, "video");
    net.addFlow(1, 6, 35, 3, "data");
    return net;
}

// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
//  MAIN — INTERACTIVE MENU
// ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

int main() {
    srand((unsigned)time(nullptr));

    printHeader("INTERNET BACKBONE TRAFFIC MANAGEMENT");
    cout << "\n  JIIT | DAA Lab 24B15CS221 | Batch B7 | 2026\n";
    cout << "  Team: Mradul Kataria | Shreyas Mishra | Durlabh Thareja\n";
    cout << "  Guide: Dr. Aastha Maheshwari\n\n";

    // ── Network Setup ──────────────────────────────────
    int setupChoice;
    cout << "  Select Network Setup:\n";
    cout << "    1. Use Default Network (8 routers, 11 links, 6 flows)\n";
    cout << "    2. Build Custom Network\n";
    cout << "  Enter choice: ";
    cin >> setupChoice;

    Network net(0);

    if (setupChoice == 2) {
        int V;
        cout << "\n  Enter number of routers: ";
        cin >> V;
        if (V < 2 || V > 20) { cout << "  Using default (invalid size).\n"; net = buildDefaultNetwork(); }
        else {
            net = Network(V);
            cout << "\n  -- Add Links --\n";
            net.inputLinks();
            cout << "\n  -- Add Traffic Flows --\n";

            int addRandom;
            cout << "\n  Add random traffic? (1=yes / 0=manual): ";
            cin >> addRandom;
            if (addRandom)
                net.generateRandomTraffic(3 + rand()%4);
            else
                net.inputFlows();
        }
    } else {
        net = buildDefaultNetwork();
        cout << "\n  [INFO] Default network loaded.\n";
    }

    net.printSummary();

    // ── Main Menu ──────────────────────────────────────
    int choice;
    do {
        cout << "\n";
        printHeader("MAIN MENU");
        cout << "  1. Run Dijkstra        — Shortest Path Routing\n";
        cout << "  2. Run Greedy          — Priority Traffic Scheduling\n";
        cout << "  3. Run Max Flow        — Bandwidth Capacity Analysis\n";
        cout << "  4. Run DP Allocation   — Fair Bandwidth Distribution\n";
        cout << "  5. Run Backtracking    — Constrained Route Discovery\n";
        cout << "  6. Detect Congestion   — Link Utilization Report\n";
        cout << "  7. Compare Algorithms  — Side-by-side Analysis\n";
        cout << "  8. Time Complexity     — Big-O Summary\n";
        cout << "  9. Add Random Traffic  — Generate New Flows\n";
        cout << "  0. Exit\n";
        printLine();
        cout << "  Enter choice: ";
        cin >> choice;
        cout << "\n";

        switch (choice) {
            case 1: net.runDijkstra();       break;
            case 2: net.greedySchedule();    break;
            case 3: net.runMaxFlow();        break;
            case 4: net.dpFairAllocation();  break;
            case 5: net.runBacktracking();   break;
            case 6: net.detectCongestion();  break;
            case 7: net.compareAlgorithms(); break;
            case 8: net.showComplexity();    break;
            case 9:
                net.generateRandomTraffic(rand()%4 + 1);
                cout << "\n  [INFO] New flows added. Re-run algorithms to process them.\n";
                break;
            case 0:
                printLine('=');
                cout << "  Simulation ended. Thank you.\n";
                printLine('=');
                break;
            default:
                cout << "  [WARNING] Invalid choice. Please enter 0-9.\n";
        }
    } while (choice != 0);

    return 0;
}
