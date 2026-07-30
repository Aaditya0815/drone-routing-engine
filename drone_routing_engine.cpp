#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <numeric>
#include <sstream>
#include <algorithm>
#include <cstring>
#include <json/json.h>

using namespace std;

const double BATTERY_CAPACITY = 500.0;
const double CHARGE_RATE = 2.0;
const double EPS = 1e-9;

struct Point    { double x, y; };
struct Delivery { string id; double x, y, weight, deadline; };
struct Drone    { string id; double max_payload; double available_time = 0.0; };
struct NFZ {
    string shape;
    double T_start, T_end;
    double cx, cy, r;
    double x1, y1, x2, y2;
};

double dist(const Point &a, const Point &b) { return hypot(a.x-b.x, a.y-b.y); }
double energyCost(double d, double payload)  { return d * (1.0 + payload); }

bool getSegmentNFZIntersection(const Point &a, const Point &b, const NFZ &z,
                               double &tEnter, double &tExit) {
    if (z.shape == "circle") {
        double dx=b.x-a.x, dy=b.y-a.y;
        double fx=a.x-z.cx, fy=a.y-z.cy;
        double A=dx*dx+dy*dy;
        if (A < EPS) {
            if (fx*fx+fy*fy <= z.r*z.r+EPS) { tEnter=0; tExit=0; return true; }
            return false;
        }
        double B=2.0*(fx*dx+fy*dy), C=fx*fx+fy*fy-z.r*z.r;
        double disc=B*B-4.0*A*C;
        if (disc < 0) return false;
        disc=sqrt(disc);
        double t1=(-B-disc)/(2.0*A), t2=(-B+disc)/(2.0*A);
        if (t2 < -EPS || t1 > 1.0+EPS) return false;
        tEnter=max(0.0,t1); tExit=min(1.0,t2);
        return tEnter <= tExit+EPS;
    } else {
        double minX=min(z.x1,z.x2), maxX=max(z.x1,z.x2);
        double minY=min(z.y1,z.y2), maxY=max(z.y1,z.y2);
        double dx=b.x-a.x, dy=b.y-a.y, t0=0.0, t1=1.0;
        auto clip=[&](double p, double q)->bool {
            if (fabs(p)<EPS) return q>=0;
            double r=q/p;
            if (p<0) { if (r>t1) return false; if (r>t0) t0=r; }
            else     { if (r<t0) return false; if (r<t1) t1=r; }
            return true;
        };
        if (!clip(-dx,a.x-minX)||!clip(dx,maxX-a.x)||
            !clip(-dy,a.y-minY)||!clip(dy,maxY-a.y)) return false;
        if (t0>t1+EPS) return false;
        tEnter=t0; tExit=t1; return true;
    }
}

double waitUntilSafe(const Point &a, const Point &b, double curTime,
                     const vector<NFZ> &nfzs) {
    double d = dist(a, b);
    if (d < EPS) return curTime;
    vector<pair<double,double>> blocked;
    blocked.reserve(nfzs.size());
    for (const auto &z : nfzs) {
        double tEnter, tExit;
        if (!getSegmentNFZIntersection(a, b, z, tEnter, tExit)) continue;
        double bStart = z.T_start - tExit  * d;
        double bEnd   = z.T_end   - tEnter * d;
        if (bEnd < curTime - EPS || bEnd < bStart - EPS) continue;
        blocked.push_back({max(bStart, curTime), bEnd});
    }
    if (blocked.empty()) return curTime;
    sort(blocked.begin(), blocked.end());
    double dep = curTime;
    for (const auto &iv : blocked) {
        if (iv.first > dep + EPS) break;
        if (iv.second >= dep - EPS) dep = iv.second + 0.01;
    }
    return dep;
}

void addStep(Json::Value &path, double x, double y, double t, const string &action,
             const string &delivery_id = "", const vector<string> &delivery_ids = {}) {
    Json::Value step;
    step["x"]=x; step["y"]=y;
    step["t"]=round(t*100.0)/100.0;
    step["action"]=action;
    if (action=="PICKUP") {
        Json::Value arr(Json::arrayValue);
        for (const auto &id : delivery_ids) arr.append(id);
        step["delivery_ids"]=arr;
    }
    if (action=="DELIVER") step["delivery_id"]=delivery_id;
    path.append(step);
}

bool simulateTrip(Drone &drone,
                  const vector<int> &bundle,
                  const vector<Delivery> &deliveries,
                  const Point &wh,
                  const vector<Point> &stations,
                  const vector<NFZ> &nfzs,
                  Json::Value &outPath) {
    Point  cur     = wh;
    double curTime = drone.available_time;
    double battery = BATTERY_CAPACITY;
    double payload = 0.0;
    for (int idx : bundle) payload += deliveries[idx].weight;

    vector<string> pickupIds;
    for (int idx : bundle) pickupIds.push_back(deliveries[idx].id);

    Json::Value path(Json::arrayValue);
    addStep(path, wh.x, wh.y, curTime, "PICKUP", "", pickupIds);

    for (int idx : bundle) {
        const Delivery &del = deliveries[idx];
        Point tgt = {del.x, del.y};

        double dep = waitUntilSafe(cur, tgt, curTime, nfzs);
        if (dep > curTime + EPS) { addStep(path, cur.x, cur.y, dep, "WAIT"); curTime = dep; }

        double d1 = dist(cur, tgt), arrive = curTime + d1;
        if (arrive > del.deadline + EPS) return false;

        double legE = energyCost(d1, payload);
        if (battery < legE - EPS) return false;

        battery -= legE; payload -= del.weight; curTime = arrive; cur = tgt;
        addStep(path, tgt.x, tgt.y, curTime, "DELIVER", del.id);
    }

    double retDist = dist(cur, wh), retE = energyCost(retDist, 0.0);

    if (battery < retE - EPS && !stations.empty()) {
        bool charged = false;
        for (const auto &cs : stations) {
            double toCS = dist(cur, cs), eToCS = energyCost(toCS, 0.0);
            if (battery < eToCS - EPS) continue;

            double dep = waitUntilSafe(cur, cs, curTime, nfzs);
            if (dep > curTime + EPS) { addStep(path, cur.x, cur.y, dep, "WAIT"); curTime = dep; }

            battery -= eToCS; curTime += toCS;
            addStep(path, cs.x, cs.y, curTime, "CHARGE");

            double need = dist(cs, wh), missing = max(0.0, need - battery);
            double chargeT = missing / CHARGE_RATE;
            curTime += chargeT; battery += chargeT * CHARGE_RATE;
            addStep(path, cs.x, cs.y, curTime, "CHARGE_COMPLETE");

            cur = cs; charged = true; break;
        }
        if (!charged) return false;
        retDist = dist(cur, wh); retE = energyCost(retDist, 0.0);
    }
    if (battery < retE - EPS) return false;

    double dep = waitUntilSafe(cur, wh, curTime, nfzs);
    if (dep > curTime + EPS) { addStep(path, cur.x, cur.y, dep, "WAIT"); curTime = dep; }

    battery -= retE; curTime += retDist;
    addStep(path, wh.x, wh.y, curTime, "RETURN");

    drone.available_time = curTime;
    outPath = path;
    return true;
}

int main() {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    string raw((istreambuf_iterator<char>(cin)), istreambuf_iterator<char>());
    Json::Value inp;
    Json::CharReaderBuilder rb; string errs;
    istringstream ss(raw);
    Json::parseFromStream(rb, ss, &inp, &errs);

    double mapW = inp["map_size"][0].asDouble();
    double mapH = inp["map_size"][1].asDouble();
    Point wh = {mapW/2.0, mapH/2.0};

    vector<Drone>    drones;
    vector<Delivery> deliveries;
    vector<Point>    stations;
    vector<NFZ>      nfzs;

    for (const auto &d : inp["drones"]) {
        Drone dr; dr.id=d["id"].asString(); dr.max_payload=d["max_payload"].asDouble();
        drones.push_back(dr);
    }
    for (const auto &d : inp["deliveries"]) {
        Delivery del;
        del.id=d["id"].asString(); del.x=d["x"].asDouble(); del.y=d["y"].asDouble();
        del.weight=d["weight"].asDouble(); del.deadline=d["deadline"].asDouble();
        deliveries.push_back(del);
    }
    sort(deliveries.begin(), deliveries.end(),
         [](const Delivery &a, const Delivery &b){ return a.deadline < b.deadline; });

    for (const auto &c : inp.get("charging_stations", Json::Value(Json::arrayValue))) {
        Point p; p.x=c["x"].asDouble(); p.y=c["y"].asDouble(); stations.push_back(p);
    }
    for (const auto &n : inp.get("no_fly_zones", Json::Value(Json::arrayValue))) {
        NFZ z; z.shape=n["shape"].asString();
        z.T_start=n["T_start"].asDouble(); z.T_end=n["T_end"].asDouble();
        if (z.shape=="circle") {
            z.cx=n["center"][0].asDouble(); z.cy=n["center"][1].asDouble();
            z.r=n["radius"].asDouble();
        } else {
            z.x1=n["corners"][0][0].asDouble(); z.y1=n["corners"][0][1].asDouble();
            z.x2=n["corners"][1][0].asDouble(); z.y2=n["corners"][1][1].asDouble();
        }
        nfzs.push_back(z);
    }

    Json::Value manifest(Json::arrayValue);
    vector<bool> assigned(deliveries.size(), false);
    vector<int> droneOrder(drones.size());
    iota(droneOrder.begin(), droneOrder.end(), 0);

    bool progress = true;
    while (progress) {
        progress = false;
        sort(droneOrder.begin(), droneOrder.end(),
             [&](int a, int b){ return drones[a].available_time < drones[b].available_time; });

        for (int dk : droneOrder) {
            Drone &drone = drones[dk];

            vector<int> cands;
            for (int i = 0; i < (int)deliveries.size(); i++) {
                if (assigned[i]) continue;
                if (deliveries[i].weight > drone.max_payload + EPS) continue;
                double d = dist(wh, {deliveries[i].x, deliveries[i].y});
                if (drone.available_time + d <= deliveries[i].deadline + EPS)
                    cands.push_back(i);
            }
            if (cands.empty()) continue;

            vector<int> batch;
            double bWeight = 0;
            for (int ci : cands) {
                if (bWeight + deliveries[ci].weight > drone.max_payload + EPS) continue;
                batch.push_back(ci);
                bWeight += deliveries[ci].weight;
            }

            if (batch.size() > 1) {
                vector<int> ordered;
                vector<bool> picked(batch.size(), false);
                Point cur = wh;
                double simT = drone.available_time;
                for (int step = 0; step < (int)batch.size(); step++) {
                    int best = -1;
                    double bestScore = 1e18;
                    for (int k = 0; k < (int)batch.size(); k++) {
                        if (picked[k]) continue;
                        int idx = batch[k];
                        double d = dist(cur, {deliveries[idx].x, deliveries[idx].y});
                        double arrT = simT + d;
                        if (arrT > deliveries[idx].deadline + EPS) continue;
                        double score = deliveries[idx].deadline * 1000.0 + d;
                        if (score < bestScore) { bestScore = score; best = k; }
                    }
                    if (best == -1) {
                        for (int k = 0; k < (int)batch.size(); k++) {
                            if (picked[k]) continue;
                            int idx = batch[k];
                            double d = dist(cur, {deliveries[idx].x, deliveries[idx].y});
                            double score = deliveries[idx].deadline * 1000.0 + d;
                            if (best == -1 || score < bestScore) { bestScore = score; best = k; }
                        }
                    }
                    if (best == -1) break;
                    picked[best] = true;
                    ordered.push_back(batch[best]);
                    int idx = batch[best];
                    double d = dist(cur, {deliveries[idx].x, deliveries[idx].y});
                    cur = {deliveries[idx].x, deliveries[idx].y};
                    simT += d;
                }
                batch = ordered;
            }

            Json::Value path;
            bool ok = simulateTrip(drone, batch, deliveries, wh, stations, nfzs, path);

            while (!ok && batch.size() > 1) {
                drone.available_time = drones[dk].available_time;
                batch.pop_back();
                ok = simulateTrip(drone, batch, deliveries, wh, stations, nfzs, path);
            }

            if (ok) {
                Json::Value entry;
                entry["drone_id"] = drone.id;
                entry["path"]     = path;
                manifest.append(entry);
                for (int idx : batch) assigned[idx] = true;
                progress = true;
            }
        }
    }

    Json::Value output;
    output["flight_manifest"] = manifest;
    Json::StreamWriterBuilder wb; wb["indentation"]="";
    cout << Json::writeString(wb, output) << endl;
    return 0;
}
