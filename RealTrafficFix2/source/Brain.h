#pragma once
// Brain: the traffic AI redone (2026-12-02). Every car the brain drives publishes its intent (the path it will drive, its
// lane centre with a lane change's S on it, and the acceleration it plans), and plans against everyone's predicted motion:
//  - World: once a frame, every vehicle and ped: position, speed, size, and its path for the next ~5 s (a brain car's own
//    intent; anything else: its heading and yaw rate, at its speed)
//  - Conflicts: each neighbour's predicted positions (every 0.25 s up to 5 s) projected onto our own path: where and when
//    it is inside our corridor. Ahead in our lane = a leader (IDM, with its planned braking known: no waiting for the
//    speed difference to show it). Crossing, merging, cutting in = a conflict decided once per pair (who goes first:
//    already there, lights, lane keeper over lane changer, straight over turning, first to arrive, then the pool index;
//    kept 1.5 s so the two never both wait or both go). The one that yields plans in space-time: the fastest
//    acceleration that keeps it out of the other's path at those times, with a braking fallback (comfortable, else hard)
//  - Speed: IDM+ free road, leaders, the stop line of a red light, and the curves of its own path (backward pass at its
//    comfortable braking) and the route's (curveSpeed)
//  - Lanes (the user: "trocam muito de faixa, nao a seguem de maneira inteligente"): a lane change only for a real gain
//    (MOBIL: the acceleration won over a threshold, polite to the one behind, safe for it), for the route's lane, or for a
//    lane that ends; never back into the lane just left for 12 s; at least the profile's interval between changes
//  - Driving: pure pursuit from the rear axle on the intent at every speed (the game no longer steers in queues),
//    a sideways nudge inside the lane away from anyone too close beside, and the pedals set directly from the planned
//    acceleration (feedforward + integral on the measured one)
namespace Brain {

static bool enabled = true;
static float cfgHorizon = 5.0f;          // s of prediction
static float cfgPoliteness = 0.3f;       // MOBIL: weight of the gain/loss of the one behind in the new lane
static float cfgChangeThreshold = 0.5f;  // m/s2 an overtake must win (x 1.6 for calm drivers, x 0.8 aggressive)
static float cfgMinChangeInterval = 8.0f; // s between two lane changes of a driver (or its profile's, if longer)
static float cfgReturnBlock = 12.0f;     // s before going back into the lane it left
static float cfgHeadwayCalm = 1.5f, cfgHeadwayAggressive = 0.8f; // s to the car ahead
static float cfgCornerUse = 1.0f;        // x the curve grip of the legacy planner
static float cfgSideClearance = 0.9f;    // m wanted to a car beside before nudging away from it

static constexpr int kPts = 48;          // intent points, every kDs m (144 m)
static constexpr float kDs = 3.0f;
static constexpr float kDt = 0.25f;
static constexpr int kSamples = 21;      // 0..5 s

// stats (AutoTest's live line and summary)
static int statPlans = 0, statYields = 0, statLaneChanges = 0, statLaneAborts = 0, statRouteChanges = 0, statFlips = 0,
    statOff = 0, statEmergency = 0, statNudge = 0, statHold = 0, statSharp = 0,
    statGameTempActions = 0, statTurnarounds = 0, statSteerHook = 0;

struct Agent {
    CVehicle* veh = nullptr;
    ExtendedData* x = nullptr;   // brain cars
    int idx = 0;                 // pool index (vehicles), 10000+ for peds
    bool brain = false;
    CVector2D pos, fwd;
    CVector2D off = CVector2D(0.0f, 0.0f); // where it is, from the start of its intent (eased out along it)
    float z = 0.0f, speed = 0.0f, accel = 0.0f, halfL = 2.2f, halfW = 1.0f;
    const CVector2D* pts = nullptr;
    int n = 0;
    CVector2D own[kPts];
    bool changing = false, turning = false, mustStop = false;
    float stillTime = 0.0f;
    bool standing = false;       // not a brain car (the player): stopped 8 s with nobody right ahead of it
};
static std::vector<Agent> world;
static std::unordered_map<CVehicle*, int> agentOf;
static std::unordered_map<CVehicle*, float> otherStill; // s stopped, the cars the brain doesn't drive

struct PairDecision { CVehicle* winner; unsigned int since, seen; };
static std::unordered_map<unsigned long long, PairDecision> pairs;

static unsigned long long PairKey(const void* a, const void* b) {
    const unsigned long long x = reinterpret_cast<uintptr_t>(a), y = reinterpret_cast<uintptr_t>(b);
    return x < y ? (x << 32) ^ y : (y << 32) ^ x;
}

static void BuildWorld() {
    world.clear();
    agentOf.clear();
    const CVector cam = TheCamera.GetPosition();
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v || v->m_nStatus == STATUS_WRECKED) continue;
        const CVector p = v->GetPosition();
        if ((p - cam).Magnitude() > 400.0f) continue;
        Agent a;
        a.veh = v;
        a.idx = i;
        a.pos = p.To2D();
        a.z = p.z;
        a.fwd = v->GetForward().To2D();
        const float fl = a.fwd.Magnitude();
        a.fwd = fl > 0.01f ? a.fwd * (1.0f / fl) : CVector2D(1.0f, 0.0f);
        CVector mn, mx;
        GetEntityDimensions(v, mn, mx);
        a.halfL = std::max(mx.y, -mn.y);
        a.halfW = std::max(mx.x, -mn.x);
        const CVector2D vel = v->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
        a.speed = std::max(CVector2D::Dot(vel, a.fwd), 0.0f);
        ExtendedData& x = vehExData.Get(v);
        a.brain = x.brainOn && x.brainFrame + 2 >= frameCounter && x.intentN >= 3;
        if (a.brain) {
            a.x = &x;
            a.pts = x.intent;
            a.n = x.intentN;
            a.accel = x.brainAccel;
            a.changing = x.laneState == LANE_CHANGING;
            a.turning = x.turnSide != 0 && x.turnDist < 35.0f;
            a.mustStop = x.brainMustStop;
            a.stillTime = x.stillTime;
            a.off = a.pos - x.intent[0];
        }
        else {
            // its heading and yaw rate, at its speed (a car reversing: its own velocity)
            const float sp = vel.Magnitude();
            CVector2D dir = a.fwd;
            if (sp > 1.0f && CVector2D::Dot(vel, a.fwd) < 0.0f) { dir = vel * (1.0f / sp); a.speed = sp; }
            const float k = sp > 2.0f ? std::clamp(v->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS / sp, -0.08f, 0.08f) : 0.0f;
            float h = std::atan2(dir.y, dir.x);
            CVector2D q = a.pos;
            // its yaw rate fading out over about a second (a person's touch on the wheel, held for 5 s, was a 12 m circle
            // across the next lanes: the cars there braked for it)
            const float fade = std::max(sp * 1.2f, 6.0f);
            for (int s = 0; s < kPts; s++) {
                a.own[s] = q;
                q += CVector2D(std::cos(h), std::sin(h)) * kDs;
                h += k * kDs * std::exp(-s * kDs / fade);
            }
            float& still = otherStill[v];
            still = a.speed < 0.5f ? still + CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS : 0.0f;
            a.stillTime = still;
            a.pts = nullptr;
            a.n = kPts;
        }
        world.push_back(a);
    }
    for (int i = 0; i < CPools::ms_pPedPool->m_nSize; i++) {
        CPed* ped = CPools::ms_pPedPool->GetAt(i);
        if (!ped || ped->bInVehicle || !ped->IsAlive()) continue;
        const CVector p = ped->GetPosition();
        if ((p - cam).Magnitude() > 150.0f) continue;
        Agent a;
        a.idx = 10000 + i;
        a.pos = p.To2D();
        a.z = p.z;
        a.halfL = a.halfW = 0.4f;
        const CVector2D vel = ped->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
        a.speed = vel.Magnitude();
        a.fwd = a.speed > 0.2f ? vel * (1.0f / a.speed) : CVector2D(1.0f, 0.0f);
        for (int s = 0; s < kPts; s++) a.own[s] = a.pos + a.fwd * (kDs * s);
        a.n = kPts;
        world.push_back(a);
    }
    for (int i = 0; i < static_cast<int>(world.size()); i++) {
        if (!world[i].pts) world[i].pts = world[i].own;
        if (world[i].veh) agentOf[world[i].veh] = i;
    }
    // a car the brain doesn't drive stopped 8 s with nobody within 15 m ahead of it: standing there (the player parked in
    // a lane: the cars behind waited for good)
    for (Agent& a : world) {
        if (a.brain || !a.veh || a.stillTime < 8.0f) continue;
        a.standing = true;
        for (const Agent& o : world) {
            if (&o == &a || std::abs(o.z - a.z) > 4.0f) continue;
            const CVector2D rel = o.pos - a.pos;
            const float along = CVector2D::Dot(rel, a.fwd);
            if (along > 0.0f && along < 15.0f + a.halfL && std::abs(CVector2D::Cross(a.fwd, rel)) < 2.5f) { a.standing = false; break; }
        }
    }
    if (frameCounter % 300 == 0) {
        for (auto it = otherStill.begin(); it != otherStill.end();) it = agentOf.count(it->first) ? std::next(it) : otherStill.erase(it);
    }
    // decisions not looked at for 3 s are gone
    if (frameCounter % 60 == 0) {
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        for (auto it = pairs.begin(); it != pairs.end();) it = now - it->second.seen > 3000 ? pairs.erase(it) : std::next(it);
    }
}

// distance driven in t s from v with a for up to 2 s (then its speed held), never backwards
static float Travel(float v, float a, float t) {
    const float ta = std::min(t, 2.0f);
    if (a < 0.0f && v + a * ta < 0.0f) return v * v / (-2.0f * a);
    const float d = v * ta + 0.5f * a * ta * ta;
    return d + std::max(v + a * ta, 0.0f) * (t - ta);
}

static CVector2D PointAt(const CVector2D* pts, int n, float d, CVector2D* dirOut = nullptr) {
    const float f = std::max(d, 0.0f) / kDs;
    int k = std::min(static_cast<int>(f), n - 2);
    const CVector2D seg = pts[k + 1] - pts[k];
    const float len = std::max(seg.Magnitude(), 0.001f);
    if (dirOut) *dirOut = seg * (1.0f / len);
    return pts[k] + seg * (f - k); // past the end: straight on
}

// where p is along our path (s, m from pts[0]) and right of it (d), and the path's direction there
static float Project(const CVector2D* pts, int n, const CVector2D& p, float& s, float& d, CVector2D& dir) {
    float best = 1e9f;
    for (int k = 0; k + 1 < n; k++) {
        const CVector2D a = pts[k], ab = pts[k + 1] - a;
        const float len = std::max(ab.Magnitude(), 0.001f);
        const CVector2D u = ab * (1.0f / len);
        const float along = CVector2D::Dot(p - a, u);
        const float t = (k == 0) ? std::min(along, len) : (k + 2 == n ? std::max(along, 0.0f) : std::clamp(along, 0.0f, len));
        const CVector2D q = a + u * t;
        const float dist = (p - q).Magnitude();
        if (dist < best) {
            best = dist;
            s = k * kDs + t * (kDs / len);
            d = CVector2D::Dot(p - a, CVector2D(u.y, -u.x));
            dir = u;
        }
    }
    return best;
}

static float Idm(float v, float vl, float gap, float a, float b, float T, float s0, float vdes) {
    const float free = a * (1.0f - std::pow(std::min(v / std::max(vdes, 0.5f), 2.0f), 4.0f));
    const float sStar = s0 + std::max(0.0f, v * T + v * (v - vl) / (2.0f * std::sqrt(a * b)));
    const float inter = a * (1.0f - (sStar / std::max(gap, 0.1f)) * (sStar / std::max(gap, 0.1f)));
    return std::min(free, inter);
}

// a lane's centre line (lane laneF across the route's links) sampled every kDs from where the car is
static int SampleLane(const ExtendedData& x, CVehicle* veh, float laneF, CVector2D* out, float& offsetOut,
    const std::function<float(float)>& lateral = nullptr) {
    LaneLine line;
    BuildLaneLine(x, laneF, line);
    if (line.n < 3) return 0;
    float s0, right;
    CVector2D fwd = veh->GetForward().To2D();
    fwd = fwd * (1.0f / std::max(fwd.Magnitude(), 0.01f));
    ProjectOnLine(line, veh->GetPosition().To2D(), s0, right, &fwd);
    offsetOut = right;
    const float end = line.cum[line.n - 1];
    int n = 0;
    for (; n < kPts; n++) {
        const float s = s0 + n * kDs;
        if (s > end + 0.01f) break;
        CVector2D p = LinePointAt(line, s);
        if (lateral) {
            const CVector2D t = LinePointAt(line, std::min(s + 1.0f, end)) - LinePointAt(line, std::max(s - 1.0f, 0.0f));
            const float tl = std::max(t.Magnitude(), 0.001f);
            p += CVector2D(t.y, -t.x) * (lateral(n * kDs) / tl);
        }
        out[n] = p;
    }
    return n;
}

struct EgoCtx {
    CVehicle* veh;
    ExtendedData* x;
    const Agent* me;
    float v, halfL, halfW, a, b, bMax, T, s0, vdes, aggr;
};

// the car ahead in a lane (pts: that lane from the car), and the one behind
struct LaneNeighbours { const Agent* lead = nullptr; float leadGap = 1000.0f, leadV = 0.0f; const Agent* back = nullptr; float backGap = 1000.0f; };
static LaneNeighbours FindInLane(const EgoCtx& e, const CVector2D* pts, int n) {
    LaneNeighbours r;
    for (const Agent& o : world) {
        if (o.veh == e.veh || std::abs(o.z - e.me->z) > 4.0f) continue;
        // (300 m: the player at 245 km/h came from 150 m in 2.7 s, less than a lane change takes)
        if ((o.pos - e.me->pos).MagnitudeSqr() > 300.0f * 300.0f) continue;
        float s, d;
        CVector2D dir;
        const float dist = Project(pts, n, o.pos, s, d, dir);
        if (std::abs(d) > 2.2f || dist > 3.0f || CVector2D::Dot(o.fwd, dir) < 0.5f) continue;
        if (s > 0.0f) {
            const float gap = s - o.halfL - e.halfL;
            if (gap < r.leadGap) { r.leadGap = gap; r.lead = &o; r.leadV = o.speed * CVector2D::Dot(o.fwd, dir); }
        }
        else {
            const float gap = -s - o.halfL - e.halfL;
            if (gap < r.backGap) { r.backGap = gap; r.back = &o; }
        }
    }
    return r;
}

// Standing in the lane for good, not in a queue: an empty car, or a brain car stopped 10 s with no light to wait for
static bool IsBlocker(const Agent& o) {
    if (!o.veh || o.speed > 0.5f) return false;
    // (a brain car: nobody stopped right ahead of it either; in a queue every car stood 10 s and the ones behind tried to
    // steer round each other)
    return !o.veh->m_pDriver || o.standing || (o.brain && o.stillTime > 10.0f && !o.mustStop && o.x->brainLeadGap > 15.0f);
}

// Sensors: the cars round it by their bodies where they are now (not by their paths, which can be wrong: a lane that
// ends, a car swinging wide, a change made late), in 8 zones of its own frame. Ahead / behind: in line with it (less than
// 0.3 m apart sideways); beside: one lane over at most. gap: metres between the bodies (along for the front and rear
// zones, across for the sides); closing: m/s they get closer (> 0)
enum Zone { Z_FRONT, Z_FRONT_LEFT, Z_LEFT, Z_REAR_LEFT, Z_REAR, Z_REAR_RIGHT, Z_RIGHT, Z_FRONT_RIGHT, Z_COUNT };
struct Sense { const Agent* car = nullptr; float gap = 1000.0f, closing = 0.0f; };
struct Surround { Sense z[Z_COUNT]; };
static int statSensorVeto = 0, statSensorAbort = 0, statBoxHolds = 0;
static Surround Sensors(const Agent& me) {
    Surround s;
    const CVector2D meVel = me.fwd * me.speed;
    for (const Agent& o : world) {
        if (o.veh == me.veh || !o.veh || std::abs(o.z - me.z) > 4.0f) continue;
        const CVector2D rel = o.pos - me.pos;
        if (rel.MagnitudeSqr() > 120.0f * 120.0f) continue; // (a fast car coming up behind: 60 m was under a second)
        const float along = CVector2D::Dot(rel, me.fwd), across = CVector2D::Cross(me.fwd, rel); // across > 0: on the left
        const float c = std::abs(CVector2D::Dot(o.fwd, me.fwd)), sn = std::sqrt(std::max(1.0f - c * c, 0.0f));
        const float extAlong = o.halfL * c + o.halfW * sn, extAcross = o.halfL * sn + o.halfW * c;
        const float front = along - extAlong - me.halfL, rear = -along - extAlong - me.halfL;
        const float side = std::abs(across) - extAcross - me.halfW;
        if (side > LANE_WIDTH) continue;
        const CVector2D vrel = o.fwd * o.speed - meVel;
        const bool left = across > 0.0f, inLine = side < 0.3f;
        if (!inLine && CVector2D::Dot(o.fwd, me.fwd) < 0.3f) continue; // (beside: only those going our way, not the other carriageway)
        int z;
        float gap, closing;
        if (front > 0.0f) {
            z = inLine ? Z_FRONT : (left ? Z_FRONT_LEFT : Z_FRONT_RIGHT);
            gap = front;
            closing = -CVector2D::Dot(vrel, me.fwd);
        }
        else if (rear > 0.0f) {
            z = inLine ? Z_REAR : (left ? Z_REAR_LEFT : Z_REAR_RIGHT);
            gap = rear;
            closing = CVector2D::Dot(vrel, me.fwd);
        }
        else {
            z = inLine ? Z_FRONT : (left ? Z_LEFT : Z_RIGHT); // (overlapping in line: touching, in front)
            gap = inLine ? 0.0f : side;
            closing = (left ? -1.0f : 1.0f) * CVector2D::Cross(me.fwd, vrel);
        }
        if (gap < s.z[z].gap) s.z[z] = { &o, gap, closing };
    }
    return s;
}
// A side free to move into: nobody beside, the one coming up behind on that side more than 2 s off (and 3 m), room ahead
static bool SideFree(const Surround& s, bool left, float v, const char** why) {
    const Sense& beside = s.z[left ? Z_LEFT : Z_RIGHT];
    const Sense& back = s.z[left ? Z_REAR_LEFT : Z_REAR_RIGHT];
    const Sense& ahead = s.z[left ? Z_FRONT_LEFT : Z_FRONT_RIGHT];
    if (beside.car) { *why = "beside"; return false; }
    if (back.car && back.gap < 3.0f + std::max(back.closing, 0.0f) * 2.0f) { *why = "coming up behind"; return false; }
    if (ahead.car && ahead.gap < 2.0f + std::max(ahead.closing, 0.0f) * 1.0f + 0.1f * v) { *why = "ahead"; return false; }
    return true;
}

static float IdmBehind(const EgoCtx& e, const LaneNeighbours& ln) {
    if (!ln.lead) return Idm(e.v, e.v, 1000.0f, e.a, e.b, e.T, e.s0, e.vdes);
    float vl = ln.leadV;
    if (ln.lead->brain && ln.lead->accel < -0.5f) vl = std::max(vl + ln.lead->accel * 0.6f, 0.0f); // its braking, known
    return Idm(e.v, vl, ln.leadGap, e.a, e.b, e.T, e.s0, e.vdes);
}

// The one behind in a lane, with us ahead at gap: the acceleration it would need (its own driver's if it is a brain car)
static float FollowerAccel(const Agent& f, float gap, float vAhead) {
    float a = 2.0f, b = 3.0f, T = 1.2f, s0 = 2.0f;
    if (f.x) {
        const DriverProfile& p = profiles[f.x->profile];
        a = std::min(p.accel, FULL_THROTTLE_ACCEL);
        b = std::max(p.decel, 2.5f);
        T = Lerp(cfgHeadwayCalm, cfgHeadwayAggressive, f.x->aggression);
        s0 = p.minGap + 1.0f;
    }
    return Idm(f.speed, vAhead, gap, a, b, T, s0, std::max(f.speed, 5.0f) * 1.2f);
}

// Who goes first at a conflict, once per pair (kept 1.5 s). tMe/tOther: when each gets to the conflict, tMeClear: when we're past it
static bool OtherGoesFirst(const EgoCtx& e, const Agent& o, float tMe, float tMeClear, float tOther, bool otherAlreadyIn) {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    if (otherAlreadyIn) return true;
    if (!o.brain) return !(tMeClear + 1.0f < tOther); // the player, peds, cars the brain doesn't drive: only if clearly first
    const unsigned long long key = PairKey(e.veh, o.veh);
    auto it = pairs.find(key);
    if (it != pairs.end() && now - it->second.since < 1500) {
        it->second.seen = now;
        // deadlock: we wait for one that waits too (both still over 4 s): we go
        if (it->second.winner == o.veh && e.x->stillTime > 4.0f && o.stillTime > 4.0f && now - it->second.since > 1000) {
            it->second.winner = e.veh;
            it->second.since = now;
            statFlips++;
        }
        // it should be yielding to us (for 0.3 s now) and still comes into our way: it can't stop, we give way after all
        if (it->second.winner == e.veh && o.brain && now - it->second.since > 300) return true;
        return it->second.winner == o.veh;
    }
    const bool meChanging = e.x->laneState == LANE_CHANGING, meTurning = e.x->turnSide != 0 && e.x->turnDist < 35.0f;
    bool otherFirst;
    if (e.x->brainMustStop && !o.mustStop) otherFirst = true;
    else if (o.mustStop && !e.x->brainMustStop) otherFirst = false;
    else if (o.changing != meChanging) otherFirst = meChanging ? !(tMe + 1.0f < tOther) : (tOther + 1.0f < tMe);
    else if (o.turning != meTurning) otherFirst = meTurning ? !(tMe + 1.5f < tOther) : (tOther + 1.5f < tMe);
    else if (std::abs(tMe - tOther) > 0.4f) otherFirst = tOther < tMe;
    else otherFirst = o.idx < e.me->idx;
    pairs[key] = { otherFirst ? o.veh : e.veh, now, now };
    return otherFirst;
}

struct Window { float t, sLo; };

// The fastest acceleration (now, for 1 s) that keeps our front behind every window (sLo at time t), with a fallback
// braking after it
static bool Feasible(float v, float a, float fallback, float front, const std::vector<Window>& w) {
    for (const Window& k : w) {
        float d;
        const float t1 = 1.0f;
        if (k.t <= t1) d = Travel(v, a, k.t);
        else {
            const float d1 = Travel(v, a, t1), v1 = std::max(v + a * t1, 0.0f);
            const float tb = k.t - t1, tStop = v1 / fallback;
            d = d1 + (tb >= tStop ? v1 * v1 / (2.0f * fallback) : v1 * tb - 0.5f * fallback * tb * tb);
        }
        if (front + d > k.sLo) return false;
    }
    return true;
}

static bool Eligible(CVehicle* veh, ExtendedData& x) {
    if (!enabled) return false;
    const int sub = veh->m_nVehicleSubClass;
    if (sub != VEHICLE_AUTOMOBILE && sub != VEHICLE_MTRUCK && sub != VEHICLE_QUAD) return false;
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    if (now < x.brainOffUntil || now < x.crashoutUntil || x.bypassUntil) return false;
    const char ta = veh->m_autoPilot.m_nTempAction;
    if (ta == TEMPACT_REVERSE || ta == TEMPACT_REVERSE_LEFT || ta == TEMPACT_REVERSE_RIGHT) return false;
    if (veh->bSirenOrAlarm && veh->m_nModelIndex != MODEL_MRWHOOP) return false;
    // only cruising (the traffic, the test's trip car): police, fleeing, chasing and the rest stay the game's
    if (veh->m_autoPilot.m_nCarMission != MISSION_CRUISE) return false;
    return true;
}

// Right before the game steers a car the brain drives this frame (CCarCtrl::SteerAICarWithPhysics, 0x437C20, called by
// each vehicle class's ProcessControl right after CCarAI::UpdateCarAI). Found with REA in gta_sa.exe 1.0 US:
//  - UpdateCarAI (0x41DA30) puts its own manoeuvres in m_nTempAction: reverse (3) for 0.8 s when pressed against
//    something (0x41DDEE, 0x41E775), and its stuck timers (0x41FB04..) more of them; SteerAICarWithPhysics runs the
//    manoeuvre instead of the car's mission (its switch on m_nTempAction at 0x437DCD), so they overrode the brain;
//  - bit 1 of CAutoPilot+0x4C (0x437D68): a 2 s manoeuvre (0x16) and the current and next nodes swapped, a U-turn;
//  - after the mission, the pedals and the wheel are written straight to the vehicle (0x438282..: brake +0x4A0, wheel
//    +0x494, gas +0x49C, handbrake bit 0x20 of +0x428): nothing smooths or changes what FollowPathHook gives.
// The game's own manoeuvres and U-turns are cancelled for the brain's cars; the mod's (crash recovery, crashout) set
// theirs before the brain plans, and then it is not driving the car
static void BeforeSteer(CVehicle* veh) {
    CAutoPilot& ap = veh->m_autoPilot;
    if (ap.m_nTempAction != 0) {
        ap.m_nTempAction = 0;
        ap.m_nTempActionTime = 0;
        statGameTempActions++;
    }
    unsigned char& flags = *(reinterpret_cast<unsigned char*>(&ap) + 0x4C);
    if (flags & 2) {
        flags &= ~2;
        statTurnarounds++;
    }
}

static void StartChange(ExtendedData& x, int from, int to, float fromF, float v, bool route) {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    x.laneState = LANE_CHANGING;
    x.changeOrigin = from;
    x.changeTarget = to;
    x.changeFromF = fromF;
    x.changeStart = now;
    x.changeDuration = std::clamp(Lerp(3.6f, 2.6f, x.aggression) + v * 0.01f, 2.4f, 4.2f);
    x.changeAfter = LANE_KEEP;
    x.changeArrived = false;
    x.pendingLane = -1;
    x.lastLaneChange = now; // (an abort and a new try right after it zig-zagged)
    x.laneAction = route ? 4 : (to > from ? 2 : 1);
    statLaneChanges++;
    if (route) statRouteChanges++;
}

// The plan of one car this frame (from ProcessVehicle): its intent, lane, acceleration
static void Plan(CVehicle* veh, ExtendedData& x, float desired, float accel, float decel, float grip) {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    const DriverProfile& prof = profiles[x.profile];
    CAutoPilot& ap = veh->m_autoPilot;
    auto ai = agentOf.find(veh);
    if (ai == agentOf.end()) return;
    const Agent& me = world[ai->second];
    statPlans++;

    EgoCtx e{ veh, &x, &me };
    e.v = me.speed;
    e.halfL = me.halfL;
    e.halfW = me.halfW;
    e.aggr = x.aggression;
    e.a = std::clamp(accel, 1.0f, FULL_THROTTLE_ACCEL);
    e.b = std::max(decel, 2.5f);
    e.bMax = std::clamp(GetModelLimits(veh).decel * 0.9f, 5.0f, 9.0f);
    e.T = Lerp(cfgHeadwayCalm, cfgHeadwayAggressive, e.aggr) * ((x.roadType == ROAD_HIGHWAY || x.roadType == ROAD_FAST) ? 0.85f : 1.0f);
    e.s0 = prof.minGap + 1.0f;
    e.vdes = std::max(desired, 1.0f);

    // Lanes here, and the lane it is in (from where it really is)
    const int lanes = x.pathCount > 2 && x.pathLinkOk[1] ? std::max<int>(x.pathLanes[1], 1) : 1;
    float off0 = 0.0f;
    CVector2D tmp[kPts];
    const int n0 = SampleLane(x, veh, 0.0f, tmp, off0);
    const float laneGeo = n0 >= 3 ? off0 / LANE_WIDTH : static_cast<float>(ap.m_nNextLane);
    const int laneNow = std::clamp(static_cast<int>(std::floor(laneGeo + 0.5f)), 0, lanes - 1);
    if (!x.brainOn) x.brainSince = now;
    if (x.brainLane < 0 || !x.brainOn) x.brainLane = laneNow;
    if (x.laneState != LANE_CHANGING) {
        x.brainLane = std::clamp(x.brainLane, 0, lanes - 1);
        // the junction put it in another lane than it thinks (off by most of a lane for 1 s): that one. In its first 2 s
        // right away (just created, its road data came a frame or two later: it took the game's lane 0 and threw the car
        // across at 0.9 g)
        if (std::abs(laneGeo - x.brainLane) > 0.7f) {
            if (!x.brainLaneOffSince) x.brainLaneOffSince = now;
            // (two lanes off at once: the line's lanes moved, not the car: out of a U-turn into the outer lane)
            if (now - x.brainLaneOffSince > 1000 || now - x.brainSince < 2000 || std::abs(laneGeo - x.brainLane) > 1.5f) {
                x.brainLane = laneNow;
                x.brainLaneOffSince = 0;
            }
        }
        else x.brainLaneOffSince = 0;
        if (x.laneState != LANE_KEEP) x.laneState = LANE_KEEP;
    }

    // Its intent: the lane's centre, or the S of a lane change onto the target lane
    float offTmp = 0.0f;
    if (x.laneState == LANE_CHANGING) {
        const float T = std::max(x.changeDuration, 0.5f);
        const float p0 = (now - x.changeStart) / (T * 1000.0f);
        const float span = (x.changeFromF - x.changeTarget) * LANE_WIDTH; // > 0: it starts right of the target
        const float vv = std::max(e.v, 3.0f);
        x.intentN = SampleLane(x, veh, static_cast<float>(x.changeTarget), x.intent, offTmp, [&](float s) {
            const float tau = std::clamp(p0 + s / vv / T, 0.0f, 1.0f);
            return span * (1.0f - tau * tau * (3.0f - 2.0f * tau));
        });
        const float progress = p0;
        const float lateralLeft = offTmp; // right of the target lane's centre
        if (progress >= 1.0f && (std::abs(lateralLeft) < 0.6f || progress > 1.5f)) {
            x.laneState = LANE_KEEP;
            x.brainLeftLane = x.changeOrigin;
            x.brainLeftAt = now;
            x.brainLane = x.changeTarget;
            x.lastLaneChange = now;
        }
    }
    else x.intentN = SampleLane(x, veh, static_cast<float>(x.brainLane), x.intent, offTmp);
    if (x.intentN < 3) {
        // no road data: straight on along its heading (the game steers)
        for (int k = 0; k < kPts; k++) x.intent[k] = me.pos + me.fwd * (kDs * k);
        x.intentN = kPts;
        x.brainLineOk = false;
    }
    else x.brainLineOk = true;
    if (x.laneState != LANE_CHANGING || ap.m_nNextLane != x.changeTarget) {
        const int gameLane = x.laneState == LANE_CHANGING ? x.changeTarget : x.brainLane;
        ap.m_nCurrentLane = ap.m_nNextLane = static_cast<char>(std::clamp(gameLane, 0, 15));
    }
    const CVector2D* P = x.intent;
    const int N = x.intentN;

    // Speed limits along its path: curves (backward pass at its comfortable braking), the route's curves and junction turns
    float vAllowed = std::min(e.vdes, x.curveSpeed);
    eSpeedLimiter lim = vAllowed < e.vdes ? (x.curveIsJunction ? LIMIT_JUNCTION : LIMIT_CURVE) : LIMIT_DESIRED;
    if (x.brainLineOk) {
        const float g = std::max(grip * cfgCornerUse, 0.2f) * GRAVITY;
        for (int k = 2; k + 2 < N; k++) {
            const CVector2D a = P[k - 2], b = P[k], c = P[k + 2];
            const float ab = (b - a).Magnitude(), bc = (c - b).Magnitude(), ac = (c - a).Magnitude();
            if (ab < 1.0f || bc < 1.0f) continue;
            const float kap = std::abs(2.0f * CVector2D::Cross(b - a, c - b) / (ab * bc * ac));
            if (kap < 1e-3f) continue;
            // tight turns (junctions, under 40 m): no more than 0.4-0.6 g, with traffic all round (at the tyres' limit
            // they slid wide into the cars waiting on the other road)
            const float gHere = kap > 1.0f / 40.0f ? std::min(g, Lerp(0.4f, 0.6f, e.aggr) * GRAVITY) : g;
            const float vc = std::sqrt(gHere / kap);
            const float dist = std::max(k * kDs - e.halfL, 0.0f);
            const float va = std::sqrt(vc * vc + 2.0f * e.b * dist);
            if (va < vAllowed) { vAllowed = va; lim = LIMIT_CURVE; }
        }
    }
    float aCmd = std::min(e.a * (1.0f - std::pow(std::min(e.v / e.vdes, 2.0f), 4.0f)), (vAllowed - e.v) * 1.5f);
    // Still turning hard (out of a junction): no gas until the turn opens (on the gas at 0.8 g sideways the car ran wide
    // into the queue on the road it turned into)
    const float latNow = std::abs(veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS) * e.v;
    if (latNow > Lerp(0.4f, 0.6f, e.aggr) * GRAVITY && aCmd > 0.0f) { aCmd = 0.0f; lim = LIMIT_HEADING; }
    // Turning much harder than it planned for (0.8 g, above 8 m/s): its path then, in the log (the first 40)
    {
        static int dumps = 0;
        static std::unordered_map<CVehicle*, unsigned int> dumpedAt;
        if (latNow > 0.8f * GRAVITY && e.v > 8.0f && dumps < 40 && now - dumpedAt[veh] > 5000) {
            dumpedAt[veh] = now;
            dumps++;
            lg << Format("Brain hard turn: veh %d at (%.1f, %.1f) %.1f m/s, lateral %.1f m/s2, allowed %.1f, route curve %.1f, lane %d/%d, seen %d (%.0f, %.0f), path %d: (%.0f, %.0f) (%.0f, %.0f) (%.0f, %.0f) ok %d%d, intent:",
                CPools::GetVehicleRef(veh), me.pos.x, me.pos.y, e.v, latNow, vAllowed, x.curveSpeed, x.brainLane, lanes, x.seenCount,
                0.0f, 0.0f, x.pathCount, x.path[0].x, x.path[0].y, x.path[1].x, x.path[1].y, x.path[2].x, x.path[2].y,
                x.pathLinkOk[0] ? 1 : 0, x.pathLinkOk[1] ? 1 : 0);
            for (int k = 0; k < std::min(N, 16); k++) lg << Format(" (%.1f,%.1f)", P[k].x, P[k].y);
            lg << "\n";
        }
    }

    // Red light (or a yellow it can stop for): it stops at the line.
    // A yellow it can't stop for at 3-4 m/s2 commits it: it goes on through, also when it turns red before the line (the
    // dilemma zone: at 100 km/h 3 s of yellow cover 83 m and a comfortable stop needs 130; the red came 50 m out and it
    // stood on the brakes at 8 m/s2 - the all-red is there for the car that went on). The stop itself: the constant
    // braking the line needs, from when that is 60% of its comfortable braking (IDM's stop line left the braking for the
    // end: 11 m/s2 in the last 4 m)
    x.brainMustStop = false;
    const bool obeys = DrivingStyleObeysLights(ap.m_nCarDrivingStyle) && !x.runsRedLights && now >= x.ignoreLightsUntil;
    if (obeys && (x.lightColor == LIGHT_RED || x.lightColor == LIGHT_YELLOW)) {
        const float gap = x.lightDist - e.halfL + 0.5f;
        const float need = e.v * e.v / (2.0f * std::max(gap - 0.5f, 0.1f));
        const float yellowDecel = Lerp(4.0f, 3.0f, e.aggr);
        if (x.lightColor == LIGHT_YELLOW && need > yellowDecel && gap > -1.0f) { x.lightCommitAt = now; x.lightCommitGap = gap; }
        const bool committed = now - x.lightCommitAt < 3000 && gap < x.lightCommitGap + 1.0f;
        const bool stop = x.lightColor == LIGHT_RED ? !committed && e.v * e.v / (2.0f * e.bMax) < gap + 2.0f : need <= yellowDecel;
        if (stop && gap > -1.0f) {
            x.brainMustStop = true;
            float aL;
            if (e.v < 2.0f && gap > 2.0f) aL = Idm(e.v, 0.0f, gap, e.a, e.b, 0.3f, 0.5f, e.vdes); // (creeping up to it)
            else aL = need > 0.6f * e.b ? -std::min(need * 1.1f, e.bMax) : aCmd;
            if (aL < aCmd) { aCmd = aL; lim = LIMIT_LIGHT; }
        }
    }

    // Don't block the box: the next junction on its path (its junction nodes one after another, J8's median included, 6 m
    // round them) with cars standing on its way out so that it would stop inside: it waits at the entry. With 50 cars
    // and the player in J8 the cars went in behind the queue, stood across the other roads' ways and nobody moved (29 of
    // 38 collisions there, squeezed by the old unsticking logic). Not on freeways (a slow merge queue there is the flow)
    if (x.brainLineOk && x.roadType != ROAD_HIGHWAY && x.roadType != ROAD_FAST && e.v < 20.0f) {
        float boxLo = 1e9f, boxHi = -1e9f;
        for (int i = 1; i < x.pathCount; i++) {
            if (!x.pathJunction[i]) { if (boxLo < 1e8f) break; continue; }
            float s, d;
            CVector2D dir;
            if (Project(P, N, x.path[i].To2D(), s, d, dir) > 12.0f) { if (boxLo < 1e8f) break; continue; }
            boxLo = std::min(boxLo, s - 6.0f);
            boxHi = std::max(boxHi, s + 6.0f);
        }
        const float entry = boxLo - e.halfL - 1.0f; // gap from our front to the box
        if (boxLo < 1e8f && entry > 0.5f && entry < 60.0f) {
            bool jammed = false;
            for (const Agent& o : world) {
                if (o.veh == veh || o.speed > 1.0f || std::abs(o.z - me.z) > 4.0f || (o.pos - me.pos).MagnitudeSqr() > 120.0f * 120.0f) continue;
                float s, d;
                CVector2D dir;
                if (Project(P, N, o.pos, s, d, dir) > 2.5f || CVector2D::Dot(o.fwd, dir) < 0.5f) continue;
                if (s - o.halfL > boxLo && s - o.halfL < boxHi + 2.0f * e.halfL + 3.0f) { jammed = true; break; }
            }
            if (jammed) {
                const float need = e.v * e.v / (2.0f * std::max(entry, 0.1f));
                if (need <= e.bMax) {
                    const float aJ = e.v < 2.0f && entry > 2.0f ? Idm(e.v, 0.0f, entry, e.a, e.b, 0.3f, 0.5f, e.vdes)
                                                                : (need > 0.4f * e.b ? -std::min(need * 1.1f, e.bMax) : aCmd);
                    if (aJ < aCmd) { aCmd = aJ; lim = LIMIT_JUNCTION; }
                    statBoxHolds++;
                }
            }
        }
    }

    // Everyone near: leaders (IDM) and the conflicts it yields at (space-time windows)
    const float range = std::clamp(30.0f + e.v * cfgHorizon, 40.0f, 220.0f);
    const Agent* leader = nullptr;
    float leaderGap = 1000.0f, leaderV = 0.0f;
    std::vector<Window> windows;
    bool emergency = false, giveUpChange = false;
    float nudgeR = 0.0f, nudgeL = 0.0f; // room wanted on each side (m)
    for (const Agent& o : world) {
        if (o.veh == veh || std::abs(o.z - me.z) > 4.0f) continue;
        const CVector2D rel = o.pos - me.pos;
        if (rel.MagnitudeSqr() > range * range) continue;
        // where it is now, along/across our path
        float s0, d0;
        CVector2D dir0;
        Project(P, N, o.pos, s0, d0, dir0);
        const float cosH0 = CVector2D::Dot(o.fwd, dir0), sinH0 = std::sqrt(std::max(1.0f - cosH0 * cosH0, 0.0f));
        const float extD0 = o.halfL * sinH0 + o.halfW * std::abs(cosH0), extS0 = o.halfL * std::abs(cosH0) + o.halfW * sinH0;
        // beside us: keep away inside the lane
        if (s0 + extS0 > -e.halfL - 1.0f && s0 - extS0 < e.halfL + 1.0f && std::abs(d0) < 5.0f) {
            const float clear = std::abs(d0) - extD0 - e.halfW;
            if (clear < cfgSideClearance && clear > -0.5f) {
                if (d0 > 0.0f) nudgeL = std::max(nudgeL, cfgSideClearance - clear); // it is on our right: go left
                else nudgeR = std::max(nudgeR, cfgSideClearance - clear);
            }
        }
        // its future, against our corridor
        const float margin = 0.3f + 0.01f * e.v;
        int first = -1;
        float firstLo = 0.0f, firstHi = 0.0f, firstCos = 1.0f;
        float sLo[kSamples];
        bool in[kSamples];
        for (int k = 0; k < kSamples; k++) {
            const float t = k * kDt;
            CVector2D od;
            const float travel = Travel(o.speed, o.accel, t);
            // from where it really is (off its lane's centre, waiting askew), easing onto its path
            const CVector2D p = PointAt(o.pts, o.n, travel, &od) + o.off * std::max(1.0f - travel / (8.0f + 1.5f * o.speed), 0.0f);
            if (o.speed < 0.5f) od = o.fwd;
            float s, d;
            CVector2D dir;
            const float dist = Project(P, N, p, s, d, dir);
            const float c = CVector2D::Dot(od, dir), sn = std::sqrt(std::max(1.0f - c * c, 0.0f));
            const float extD = o.halfL * sn + o.halfW * std::abs(c), extS = o.halfL * std::abs(c) + o.halfW * sn;
            in[k] = std::abs(d) < e.halfW + extD + margin && dist < 15.0f && s > -e.halfL - extS - 1.0f;
            sLo[k] = s - extS;
            if (in[k] && first < 0) { first = k; firstLo = s - extS; firstHi = s + extS; firstCos = c; }
        }
        if (first < 0) continue;
        const float tFirst = first * kDt;
        // behind us when it gets to our path: its job (its brain yields, or it's the car following us)
        if (firstHi < -e.halfL + Travel(e.v, 0.0f, tFirst)) continue;
        // Going our way (cutting in, merging, a lane change, the car ahead): where it is when it comes in decides.
        // Ahead of us then: the car ahead. Beside us: the one keeping its lane goes first, the one changing lanes gives
        // up its change (or falls back). (Both used to go: the one changing ignored the car behind as "its job", the one
        // keeping its lane took the way as its own)
        if (firstCos > 0.5f) {
            const float meFrontAt = e.halfL + Travel(e.v, 0.0f, tFirst);
            // a car standing in the lane for good is something in the way ahead, never "the one keeping its lane" a
            // change out from behind it gives up for (they gave up every try and stayed stuck behind it)
            if (firstLo > meFrontAt + 1.0f || (first <= 2 && firstLo > e.halfL - 0.5f) || (IsBlocker(o) && firstLo > -e.halfL)) {
                const float gap = std::max(firstLo - e.halfL, 0.1f);
                float vl = o.speed * firstCos;
                if (o.brain && o.accel < -0.5f) vl = std::max(vl + o.accel * 0.6f, 0.0f);
                // (a car standing there for good: stopped further back, room to steer round it)
                const float s0 = IsBlocker(o) ? e.s0 + 4.0f : e.s0; // (also while changing out: it crept up to 2 m and was stuck)
                const float aL = Idm(e.v, vl, gap, e.a, e.b, e.T, s0, e.vdes);
                if (gap < leaderGap) { leaderGap = gap; leader = &o; leaderV = vl; }
                if (aL < aCmd) { aCmd = aL; lim = first <= 2 ? LIMIT_LEADER : LIMIT_YIELD; }
                continue;
            }
            const bool meChanging = x.laneState == LANE_CHANGING;
            const bool iGo = meChanging != o.changing ? !meChanging : (o.brain ? me.idx < o.idx : false);
            if (iGo) continue;
            if (meChanging) giveUpChange = true;
            // (and at a crawl: no creeping into its side)
            if (e.v > 2.0f && aCmd > -1.5f) { aCmd = -1.5f; lim = LIMIT_YIELD; }
            else if (e.v <= 2.0f && aCmd > 0.0f) { aCmd = 0.0f; lim = LIMIT_YIELD; }
            continue;
        }
        // beside us, overlapping, across our way: the nudge's job
        if (first == 0 && firstLo < e.halfL && firstHi > -e.halfL) continue;
        // crossing, cutting across: who goes first
        const float distToIt = std::max(firstLo - e.halfL, 0.0f);
        const float vEst = std::max(e.v, 3.0f);
        const float tMe = distToIt / vEst, tMeClear = tMe + (firstHi - firstLo + 2.0f * e.halfL) / vEst;
        // about to hit (constant speeds, within 1 s): brake whoever has the way
        if (tFirst <= 1.0f && tMe <= 1.0f && distToIt < 2.0f + e.v * 0.8f) emergency = true;
        if (!OtherGoesFirst(e, o, tMe, tMeClear, tFirst, first == 0)) continue;
        statYields++;
        for (int k = 0; k < kSamples; k++) {
            if (!in[k]) continue;
            // half a second either side of its time there
            float lo = sLo[k];
            for (int j = std::max(k - 2, 0); j <= std::min(k + 2, kSamples - 1); j++) if (in[j]) lo = std::min(lo, sLo[j]);
            windows.push_back({ k * kDt, lo - 1.5f });
        }
    }
    // A car standing in the lane for good ahead that the body still overlaps sideways (0.4 m to spare): in the way until
    // the car itself is clear of it, whatever the path says (changing out round it, the path had already moved over and a
    // car at 26 km/h clipped its corner). (Any car within 12 m: in J8's U-turn the cars half way round saw each other
    // straight ahead and stood there; the box guard below does it along the path)
    for (const Agent& o : world) {
        if (o.veh == veh || !IsBlocker(o) || std::abs(o.z - me.z) > 4.0f) continue;
        const CVector2D rel = o.pos - me.pos;
        const float along = CVector2D::Dot(rel, me.fwd), across = std::abs(CVector2D::Cross(me.fwd, rel));
        if (along <= 0.0f || along > 60.0f || across > e.halfW + o.halfW + 0.4f) continue;
        const float gap = std::max(along - e.halfL - o.halfL, 0.1f);
        const float vl = std::max(o.speed * CVector2D::Dot(o.fwd, me.fwd), 0.0f);
        const float aB = Idm(e.v, vl, gap, e.a, e.b, e.T, 1.0f, e.vdes);
        if (aB < aCmd) { aCmd = aB; lim = LIMIT_LEADER; }
    }
    // Last guard, by the bodies themselves: its own box moved on 0.3 / 0.6 / 1 s at the planned acceleration against every
    // car's box where it is now (and where it'll be, moving). Touching then: no gas, or braking hard if it's 0.6 s off. (A
    // car waiting in J8's median went on its green and ran into the one in front of it, both of them half way round the
    // U-turn: at an angle, out of each other's paths and out of the straight-ahead check above)
    {
        auto overlap = [](const CVector2D& pa, const CVector2D& fa, float la, float wa, const CVector2D& pb, const CVector2D& fb,
                          float lb, float wb) {
            const CVector2D axes[4] = { fa, CVector2D(-fa.y, fa.x), fb, CVector2D(-fb.y, fb.x) };
            const CVector2D d = pb - pa;
            for (const CVector2D& ax : axes) {
                const float ra = la * std::abs(CVector2D::Dot(fa, ax)) + wa * std::abs(CVector2D::Cross(fa, ax));
                const float rb = lb * std::abs(CVector2D::Dot(fb, ax)) + wb * std::abs(CVector2D::Cross(fb, ax));
                if (std::abs(CVector2D::Dot(d, ax)) > ra + rb) return false;
            }
            return true;
        };
        const float aPlan = std::max(aCmd, 0.0f);
        for (const Agent& o : world) {
            if (o.veh == veh || !o.veh || std::abs(o.z - me.z) > 4.0f || (o.pos - me.pos).MagnitudeSqr() > 30.0f * 30.0f) continue;
            for (float t : { 0.3f, 0.6f, 1.0f }) {
                // along its own path (straight ahead, a bend braked it for the cars in the next lane), from where it is
                const float d = Travel(e.v, aPlan, t);
                CVector2D myDir = me.fwd, myAt = me.pos + me.fwd * d;
                if (N >= 3 && d > 3.0f) {
                    myAt = PointAt(P, N, d, &myDir) + (me.pos - P[0]) * std::max(1.0f - d / 10.0f, 0.0f);
                }
                const CVector2D itAt = o.pos + o.fwd * (o.speed * t);
                // (not one already touching now: the nudge and the others' brakes; only the one we'd drive into)
                if (overlap(me.pos, me.fwd, e.halfL, e.halfW, o.pos, o.fwd, o.halfL, o.halfW)) break;
                if (!overlap(myAt, myDir, e.halfL + 0.3f, e.halfW + 0.1f, itAt, o.fwd, o.halfL, o.halfW)) continue;
                if (CVector2D::Dot(o.pos - me.pos, me.fwd) <= 0.0f) break; // behind us: its job
                if (t <= 0.6f && e.v > 1.0f) { aCmd = std::min(aCmd, -e.bMax); statEmergency++; }
                else aCmd = std::min(aCmd, e.v > 0.5f ? -e.b : 0.0f);
                lim = LIMIT_GUARD;
                break;
            }
        }
    }
    // Zipper: a car ahead in the next lane whose lane ends, signalling into ours: let it in (follow it as the car ahead,
    // a shorter headway). Only seen once it changed lanes, at 112 km/h the one behind ran into it as it came over at 59
    for (const Agent& o : world) {
        if (!o.brain || o.veh == veh || !(o.x->brainMustMerge || o.x->brainBlocked) || now >= o.x->indicatorUntil) continue;
        const CVector2D rel = o.pos - me.pos;
        const float along = CVector2D::Dot(rel, me.fwd), across = CVector2D::Cross(me.fwd, rel); // across > 0: on our left
        if (along < 0.0f || along > 80.0f || std::abs(across) < 2.5f || std::abs(across) > 8.5f || CVector2D::Dot(o.fwd, me.fwd) < 0.9f) continue;
        if (o.x->indicator != (across < 0.0f ? -1 : 1)) continue; // (signalling our way: on our right, to its left)
        const float gap = along - e.halfL - o.halfL;
        if (gap < 0.5f) continue;                                // beside us: it waits for the gap behind
        const float aZ = Idm(e.v, o.speed, gap, e.a, e.b, e.T * 0.6f, e.s0, e.vdes);
        // (one stuck behind a car standing in its lane: let in only if that takes no more than comfortable braking; stopped
        // behind the player on the freeway, every gap closed before it was out and it gave up, 45 s)
        if (o.x->brainBlocked && !o.x->brainMustMerge && aZ < -e.b) continue;
        if (aZ < aCmd) { aCmd = aZ; lim = LIMIT_YIELD; }
    }
    if (lanes < 2) x.brainMustMerge = false;
    bool yielding = false;
    if (!windows.empty()) {
        float best = -e.bMax;
        bool found = false;
        for (float fb : { e.b * 1.2f, e.bMax }) {
            for (float a = aCmd; a >= -e.bMax - 0.01f; a -= 0.5f) {
                if (Feasible(e.v, a, fb, e.halfL, windows)) { best = a; found = true; break; }
            }
            if (found) break;
        }
        if (best < aCmd - 0.05f) { aCmd = best; lim = LIMIT_YIELD; yielding = true; }
    }
    if (emergency && aCmd > -e.bMax * 0.6f && e.v > 2.0f) { aCmd = std::min(aCmd, -e.bMax * 0.6f); lim = LIMIT_EMERGENCY; statEmergency++; }
    aCmd = std::clamp(aCmd, -e.bMax * 1.2f, e.a);

    // Its sensors (who is beside, behind and ahead of it, by the bodies): the last word on moving sideways
    const Surround sur = Sensors(me);
    // Its lane ends ahead and it isn't out of it yet: the end of the lane is something standing in the way (it stops
    // there if no gap comes; it drove up to the end at 77 km/h and swerved into the car beside it)
    // Only as late as it must: holding its speed until stopping there takes 1.5 m/s2 (an IDM stop line braked from 200 m
    // out: every car merging arrived at a crawl and the next lane stopped for each one, 15 of 36 through a work zone in a
    // minute). Meanwhile it lines up with a gap: someone level with it on that side, it drops back behind them (zipper)
    if (x.brainMustMerge && x.laneState == LANE_KEEP && x.dropDist < 400.0f) {
        const float gap = std::max(x.dropDist - e.halfL - 2.0f, 0.1f);
        const float need = e.v * e.v / (2.0f * gap);
        if (need > 1.5f || gap < 2.0f) {
            const float aE = gap < 2.0f ? -e.bMax : -std::min(need, e.bMax);
            if (aE < aCmd) { aCmd = aE; lim = LIMIT_LANE_END; }
        }
        const bool mergeLeft = x.dropLanes <= x.brainLane; // (the lanes that go on are the left ones)
        const Sense& level = sur.z[mergeLeft ? Z_LEFT : Z_RIGHT];
        if (level.car && e.v > 3.0f && aCmd > -1.0f) { aCmd = -1.0f; lim = LIMIT_YIELD; }
    }

    // Lane choice: every 0.5 s, not while changing; only on 2+ lanes our way
    const LaneNeighbours keepNb = FindInLane(e, P, N);
    const float aKeep = std::min(aCmd, IdmBehind(e, keepNb));
    // stuck behind a car standing in the lane for good: out of it at any speed, junction near or not (stopped behind a
    // parked car, the change was never looked at again: under 4 m/s)
    const bool blocked = keepNb.lead && keepNb.leadGap < 40.0f && IsBlocker(*keepNb.lead);
    x.brainBlocked = blocked && e.v < 3.0f && lanes >= 2;
    if (lanes >= 2 && x.laneState == LANE_KEEP && now - x.brainLaneTick > 500 && (e.v > 4.0f || blocked || x.brainMustMerge) && x.brainLineOk) {
        x.brainLaneTick = now;
        const float interval = std::max(cfgMinChangeInterval, prof.laneChangeInterval) * 1000.0f;
        const float prepDist = std::max(cfgLanePrepareTime * e.v, 80.0f);
        // only for a real turn there (going straight on at a T, "the rightmost exit" sent every car to the right lane)
        const bool routeNeed = x.requiredSide != 0 && x.requiredDist < prepDist && x.turnSide == x.requiredSide &&
            std::abs(x.turnDist - x.requiredDist) < 1.0f;
        const int need = routeNeed ? (x.requiredSide < 0 ? 0 : lanes - 1) : -1;
        const bool laneEnds = x.dropLanes > 0 && x.dropDist < prepDist && x.brainLane >= x.dropLanes;
        x.brainMustMerge = laneEnds;
        const bool mandatory = (need >= 0 && need != x.brainLane) || laneEnds;
        const bool nearJunction = x.distToJunctionAhead < 30.0f || x.turnDist < 30.0f;
        if (((mandatory || blocked) && now - x.lastLaneChange > 3000) ||
            (now - x.lastLaneChange > interval && !nearJunction && !x.brainMustStop)) {
            float bestGain = -1e9f;
            int bestLane = -1;
            const float bSafe = Lerp(2.0f, 4.0f, e.aggr) * (mandatory ? 1.5f : 1.0f);
            std::string why; // (blocked: logged)
            for (int L : { x.brainLane - 1, x.brainLane + 1 }) {
                if (L < 0 || L >= lanes) continue;
                why += Format(" L%d:", L);
                if (mandatory && need >= 0 && std::abs(L - need) >= std::abs(x.brainLane - need)) continue;
                if (laneEnds && L >= x.dropLanes) continue;
                if (!mandatory && need >= 0 && std::abs(L - need) > std::abs(x.brainLane - need)) continue; // away from the route's lane
                // (not when stuck behind a car standing there: a change given up counted as leaving that lane, 12 s more)
                if (!mandatory && !blocked && L == x.brainLeftLane && now - x.brainLeftAt < cfgReturnBlock * 1000.0f) continue;
                // the sensors on that side first: nobody beside, nobody coming up fast behind, room ahead
                const char* sensorWhy = "";
                if (!SideFree(sur, L < x.brainLane, e.v, &sensorWhy)) { why += Format("sensor: %s", sensorWhy); statSensorVeto++; continue; }
                CVector2D lp[kPts];
                float o2;
                const int ln = SampleLane(x, veh, static_cast<float>(L), lp, o2);
                if (ln < 3) continue;
                const LaneNeighbours nb = FindInLane(e, lp, ln);
                // safe: room ahead and behind, and the one behind needs no more than bSafe
                if (nb.leadGap < 2.0f + 0.3f * e.v) { why += Format("lead %.1f", nb.leadGap); continue; }
                float followerNew = 0.0f, followerOld = 0.0f;
                if (nb.back) {
                    if (nb.backGap < 2.5f + 0.4f * nb.back->speed) { why += Format("back %.1f", nb.backGap); continue; }
                    followerNew = FollowerAccel(*nb.back, nb.backGap, e.v);
                    if (followerNew < -bSafe) { why += Format("follower %.1f", followerNew); continue; }
                    followerOld = nb.back->brain ? nb.back->accel : 0.0f;
                }
                const float aNew = IdmBehind(e, nb);
                // safe for itself too: no harder than its comfortable braking behind the one it gets in that lane (a
                // route change at 47 km/h into a lane with a car standing 16 m on: the route's bonus outweighed it)
                if (aNew < -std::max(e.b, 3.0f)) { why += Format("own brake %.1f", aNew); continue; }
                float gain = aNew - aKeep + cfgPoliteness * std::min(followerNew - followerOld, 0.0f);
                if (prof.keepRight > 0) gain += (L > x.brainLane ? 0.25f : -0.25f) * prof.keepRight;
                else if (prof.keepRight < 0) gain += L < x.brainLane ? 0.2f : -0.2f;
                if (mandatory) gain += 5.0f;
                why += Format("gain %.2f", gain);
                if (gain > bestGain) { bestGain = gain; bestLane = L; }
            }
            if (blocked) {
                static int blockedLogs = 0;
                if (blockedLogs < 80 && now - x.brainLaneTick < 600 && (now / 500) % 4 == 0) {
                    blockedLogs++;
                    lg << Format("Brain blocked: veh %d v %.1f gap %.1f aCmd %.2f lane %d/%d%s\n", CPools::GetVehicleRef(veh), e.v,
                        keepNb.leadGap, aCmd, x.brainLane, lanes, why.c_str());
                }
            }
            const float threshold = cfgChangeThreshold * Lerp(1.6f, 0.8f, e.aggr);
            if (bestLane >= 0 && bestGain > threshold) {
                // signal first, then go if it is still the choice (the next ticks)
                if (x.pendingLane != bestLane) {
                    x.pendingLane = bestLane;
                    x.signalUntil = now + static_cast<unsigned int>(Lerp(1200.0f, 600.0f, e.aggr));
                }
                else if (now >= x.signalUntil) {
                    // (the sensors again at the moment it goes: things change while it signals)
                    const char* sensorWhy = "";
                    if (SideFree(sur, bestLane < x.brainLane, e.v, &sensorWhy)) StartChange(x, x.brainLane, bestLane, laneGeo, e.v, mandatory);
                    else statSensorVeto++;
                }
            }
            else x.pendingLane = -1;
        }
        else x.pendingLane = -1;
    }
    // A change going wrong (the one behind in the new lane would need hard braking, or the gap ahead closed) in its first
    // 40%: back to where it came from. And by the sensors, in its first 70%: someone came up beside on that side (less than
    // 0.6 m off), or will be there within a second from behind
    if (x.laneState == LANE_CHANGING && x.laneAction != 5) {
        const float progress = (now - x.changeStart) / (x.changeDuration * 1000.0f);
        const bool toLeft = x.changeTarget < x.changeOrigin;
        const Sense& beside = sur.z[toLeft ? Z_LEFT : Z_RIGHT];
        const Sense& back = sur.z[toLeft ? Z_REAR_LEFT : Z_REAR_RIGHT];
        if (progress < 0.7f && ((beside.car && beside.gap < 0.6f) ||
                                (back.car && back.closing > 0.5f && back.gap / back.closing < 1.0f))) {
            StartChange(x, x.changeTarget, x.changeOrigin, laneGeo, e.v, false);
            x.laneAction = 5;
            statLaneChanges--;
            statLaneAborts++;
            statSensorAbort++;
        }
    }
    if (x.laneState == LANE_CHANGING && x.laneAction != 5) {
        const float progress = (now - x.changeStart) / (x.changeDuration * 1000.0f);
        if (progress < (giveUpChange ? 0.6f : 0.4f)) {
            CVector2D lp[kPts];
            float o2;
            const int ln = SampleLane(x, veh, static_cast<float>(x.changeTarget), lp, o2);
            if (ln >= 3) {
                const LaneNeighbours nb = FindInLane(e, lp, ln);
                const bool bad = nb.leadGap < 1.0f + 0.15f * e.v ||
                    (nb.back && nb.backGap < 1.5f + 0.2f * nb.back->speed && FollowerAccel(*nb.back, nb.backGap, e.v) < -Lerp(4.0f, 6.0f, e.aggr));
                if (bad || giveUpChange) {
                    if (blocked || e.v < 3.0f) lg << Format("Brain change aborted: veh %d v %.1f %s lead %.1f back %.1f\n", CPools::GetVehicleRef(veh),
                        e.v, giveUpChange ? "gave up (beside)" : "bad", nb.leadGap, nb.backGap);
                    const int back = x.changeOrigin;
                    StartChange(x, x.changeTarget, back, laneGeo, e.v, false);
                    x.laneAction = 5;
                    statLaneChanges--;
                    statLaneAborts++;
                }
            }
        }
    }
    // indicators
    const int sigLane = x.laneState == LANE_CHANGING ? x.changeTarget : x.pendingLane;
    if (sigLane >= 0 && sigLane != x.brainLane) {
        x.indicator = sigLane > x.brainLane ? 1 : -1;
        x.indicatorUntil = now + 400;
    }
    else if (x.brainBlocked && x.laneState == LANE_KEEP) { // (asking the next lane to let it out: left if there is one)
        x.indicator = x.brainLane > 0 ? -1 : 1;
        x.indicatorUntil = now + 400;
    }
    else if (x.turnSide != 0 && x.turnDist < std::max(40.0f, e.v * 4.0f)) {
        x.indicator = x.turnSide;
        x.indicatorUntil = now + 400;
    }

    // Sideways nudge inside the lane (> 0: right), eased at 0.6 m/s
    {
        const float room = std::max(0.5f * LANE_WIDTH - e.halfW - 0.2f, 0.0f);
        float want = std::clamp(nudgeR - nudgeL, -room, room);
        // never towards a side the sensors find taken (under 1 m)
        if (sur.z[Z_LEFT].car && sur.z[Z_LEFT].gap < 1.0f) want = std::max(want, 0.0f);
        if (sur.z[Z_RIGHT].car && sur.z[Z_RIGHT].gap < 1.0f) want = std::min(want, 0.0f);
        const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
        x.brainNudge += std::clamp(want - x.brainNudge, -0.6f * dt, 0.6f * dt);
        if (std::abs(want) > 0.05f) statNudge++;
    }

    // what the rest of the mod and AutoTest read
    x.brainLeadGap = std::min(leaderGap, keepNb.leadGap);
    x.brainAccel = aCmd;
    if (aCmd < -3.0f && (aCmd < x.brakePeakA || now - x.brakePeakAt > 600)) { x.brakePeakA = aCmd; x.brakePeakLim = lim; x.brakePeakAt = now; }
    x.brainOn = true;
    x.brainFrame = frameCounter;
    x.valid = true;
    x.desiredSpeed = e.vdes;
    x.limiter = lim;
    x.targetSpeed = std::max(e.v + aCmd, 0.0f);
    x.obstacle = leader ? OBSTACLE_VEHICLE : OBSTACLE_NONE;
    if (leader && !leader->veh) x.obstacle = OBSTACLE_PED;
    x.gap = leader ? leaderGap : 1000.0f;
    x.leaderSpeed = leaderV;
    x.leaderVeh = leader ? leader->veh : nullptr;
    x.lkMode = x.laneState == LANE_CHANGING ? 2 : 1;
    const bool stopping = x.targetSpeed < 0.5f;
    x.waitState = stopping ? (lim == LIMIT_LIGHT ? 1 : 2) : 0;
    if (e.v < 0.5f) x.stillTime += CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
    else if (e.v > 1.0f) x.stillTime = 0.0f;
    (void)yielding;
    // the game: cruise 0 while held (with cruise > 0, pressed against a car for 1 s it reverses it), its stuck timers fresh
    ap.m_nCruiseSpeed = static_cast<char>(std::clamp(std::ceil(x.targetSpeed * MPS_TO_CRUISE), 0.0f, 127.0f));
    if (stopping) {
        ap.m_nTimeToStartMission = now;
        ap.m_nTimeSwitchedToRealPhysics = now;
    }
    // Stopped 30 s with no light to wait for: the old logic (bypass, crashout) gets it out, 10 s
    if (x.stillTime > 30.0f && lim != LIMIT_LIGHT) {
        x.brainOffUntil = now + 10000;
        x.brainOn = false;
        x.stillTime = 25.0f;
        statOff++;
    }
}

// FollowPathHook: the wheel and the pedals for the plan
static bool Apply(CVehicle* veh, ExtendedData& x, float* steer, float* gas, float* brake, bool* handbrake) {
    if (!x.brainOn || x.brainFrame + 1 < frameCounter || !Eligible(veh, x)) return false;
    const float dt = std::max(CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS, 0.001f);
    const float vF = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    const float speed = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;

    // The wheel: pure pursuit from the rear axle on the intent (and the nudge), with the yaw damping of the GA's driver.
    // Sharp turns (under 25 m within the next 1.5 s): the game's wheel, on its own nodes (the pursuit's look-ahead cut
    // them and swung wide out of them)
    bool sharp = false;
    if (x.brainLineOk && x.intentN >= 5) {
        const int kMax = std::min(x.intentN - 3, static_cast<int>(std::max(12.0f, 1.5f * vF) / kDs) + 1);
        for (int k = 2; k <= kMax && !sharp; k++) {
            const CVector2D a = x.intent[k - 2], b = x.intent[k], c = x.intent[k + 2];
            const float ab = (b - a).Magnitude(), bc = (c - b).Magnitude(), ac = (c - a).Magnitude();
            if (ab > 1.0f && bc > 1.0f && std::abs(2.0f * CVector2D::Cross(b - a, c - b) / (ab * bc * ac)) > 1.0f / 25.0f) sharp = true;
        }
    }
    if (sharp) statSharp++;
    if (x.brainLineOk && x.intentN >= 3) {
        CVector mn, mx;
        GetEntityDimensions(veh, mn, mx);
        const float L = GetWheelBase(veh, mn, mx);
        const CVector2D fwd = veh->GetForward().To2D(), left(-fwd.y, fwd.x);
        const CVector2D rear = veh->GetPosition().To2D() - fwd * (0.5f * L);
        const float ld = std::clamp(3.0f + 0.55f * std::max(vF, 0.0f), 4.5f, 45.0f);
        CVector2D dir;
        const CVector2D aimLine = PointAt(x.intent, x.intentN, ld - 0.5f * L, &dir);
        const CVector2D aim = aimLine + CVector2D(dir.y, -dir.x) * x.brainNudge;
        const CVector2D rel = aim - rear;
        const float dist = std::max(rel.Magnitude(), 1.0f);
        const float alpha = std::atan2(CVector2D::Dot(rel, left), CVector2D::Dot(rel, fwd));
        float wheel = std::atan2(2.0f * L * std::sin(alpha), dist);
        if (vF > 5.0f) {
            // the yaw past what the path asks for, taken off
            CVector2D d1, d2;
            PointAt(x.intent, x.intentN, 0.0f, &d1);
            PointAt(x.intent, x.intentN, 6.0f, &d2);
            const float kap = CVector2D::Cross(d1, d2) / 6.0f;
            float yawEx = veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS - vF * kap;
            yawEx = yawEx > 0.0f ? std::max(yawEx - 0.05f, 0.0f) : std::min(yawEx + 0.05f, 0.0f);
            wheel += 0.36f * (-yawEx * L / vF);
        }
        const float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh);
        wheel = std::clamp(wheel, -maxSteer, maxSteer);
        // reversing (the game's manoeuvres are not ours): its wheel
        if (vF > -0.5f) {
            const float tau = Lerp(0.0f, 0.06f, std::clamp((speed - 8.0f) / 20.0f, 0.0f, 1.0f));
            *steer = x.lastSteerFrame + 1 >= frameCounter ? x.lastSteerOut + (wheel - x.lastSteerOut) * (dt / (tau + dt)) : wheel;
        }
    }

    // The pedals: feedforward from the acceleration this car gives at full gas (learned) and the drag, an integral on the
    // measured acceleration
    const float aCmd = x.brainAccel;
    if (vF < 0.4f && aCmd < 0.3f) {
        *gas = 0.0f;
        *brake = 1.0f;
        x.pedalI = 0.0f;
        statHold++;
    }
    else {
        const float drag = 0.15f + 0.0006f * vF * vF;
        const float err = aCmd - x.measAccel;
        x.pedalI = std::clamp(x.pedalI + 0.08f * err * dt, -0.4f, 0.4f);
        if (aCmd > -drag - 0.3f) {
            const float g = (aCmd + drag) / std::max(x.aFull, 1.0f) + x.pedalI;
            *gas = std::clamp(g, 0.0f, 1.0f);
            *brake = 0.0f;
            // full gas: what it really gives (traction control and the gearbox included)
            if (*gas > 0.9f && x.tcCut < 0.05f && vF > 3.0f) x.aFull += (std::max(x.measAccel, 0.5f) / *gas - x.aFull) * std::min(0.5f * dt, 1.0f);
        }
        else {
            const float bFull = std::clamp(GetModelLimits(veh).decel, 5.0f, 11.0f);
            *gas = 0.0f;
            *brake = std::clamp((-aCmd - drag) / bFull - x.pedalI, 0.05f, 1.0f);
        }
    }
    *handbrake = false;
    x.aidFlags = AID_PEDALS;
    if (cfgAiAbs) ApplyAiAbs(veh, *brake);
    ApplyDriverAids(veh, x, speed, *steer, gas, brake);
    x.lastSteerOut = *steer;
    x.lastSteerFrame = frameCounter;
    x.dbgGas = *gas;
    x.dbgBrake = *brake;
    return true;
}

static std::string Stats() {
    char buf[640];
    snprintf(buf, sizeof(buf), "brain: lane changes %d (route %d, aborted %d), yields %d, emergency %d, deadlock flips %d, handed back %d, "
        "steer hook %d, game manoeuvres cancelled %d, U-turns cancelled %d, sensor vetoes %d, sensor aborts %d, box holds %d",
        statLaneChanges, statRouteChanges, statLaneAborts, statYields, statEmergency, statFlips, statOff, statSteerHook, statGameTempActions, statTurnarounds, statSensorVeto, statSensorAbort, statBoxHolds);
    return buf;
}

} // namespace Brain
