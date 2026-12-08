/*
    Scenario = human: the player drives in the test town among the brain's traffic. HumanCars cars (ours, placed on the
    lanes out of the player's sight, 110-400 m off) drive from one town node to another, a new destination when they get
    there; a car left more than 420 m behind (520 m ahead), or stuck 45 s with no light to wait for (logged), is taken away and another one
    put in. The player's car: CarModel, on Av. A eastbound; F7 puts it back on the nearest lane (also on its own after 3 s
    on its roof or wrecked), F8 ends the session (or HumanMinutes). Measured: collisions brain-brain and with the player
    (collisions.csv tags those "player ..."), close calls, hard brakes, lane changes, the traffic's mean speed and stuck
    cars; a [human] line every 10 s, the summary at the end.
    Included by AutoTest.h after Scenarios.h, inside namespace AutoTest.
*/
#pragma once

static int humanCarsWanted = 50;
static float humanMinutes = 20.0f;
struct HuCar {
    int handle = -1, driver = -1;
    CVehicle* veh = nullptr;
    unsigned int lastSpeedAt = 0, lastHardBrake = 0, lastChangeStart = 0, stillSince = 0;
    float lastSpeed = 0.0f;
};
static std::vector<HuCar> huCars;
static std::vector<CVector> huNodes;    // the town's road nodes
struct HuState {
    enum { START, LOAD, RUN } phase = START;
    unsigned int phaseAt = 0, runStart = 0, lastLive = 0, lastSpawnTry = 0, badSince = 0;
    int playerHandle = -1;
    CVehicle* playerVeh = nullptr;
    int collAtStart = 0, spawned = 0, removedFar = 0, stuck = 0, trips = 0, laneChanges = 0, hardBrakes = 0;
    int closeAi = 0, closePlayer = 0;
    std::map<std::pair<CVehicle*, CVehicle*>, unsigned int> close;
    double speedSum = 0.0, speedN = 0.0;   // the traffic's speed, every frame per car
    double carSeconds = 0.0;
    float playerDist = 0.0f;
    CVector playerLast;
    bool f7 = false, f8 = false, endAsked = false;
};
static HuState hu;

static void InitHuman(CIniReader& ini) {
    humanMode = ini.ReadString("AutoTest", "Scenario", "") == "human";
    if (!humanMode) return;
    humanCarsWanted = std::clamp(ini.ReadInteger("AutoTest", "HumanCars", humanCarsWanted), 0, 90);
    humanMinutes = std::clamp(ini.ReadFloat("AutoTest", "HumanMinutes", humanMinutes), 1.0f, 240.0f);
    stopOnOscillation = false;
    noTraffic = true;
    cfgAmbientSpawn = false;
}

static unsigned int huSeed = 12345u;
static float HuRandom() {
    huSeed = huSeed * 1103515245u + 12345u;
    return ((huSeed >> 8) & 0xFFFF) / 65535.0f;
}

static void HuCollectNodes() {
    huNodes.clear();
    for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) {
        if (!ThePaths.m_pPathNodes[a]) continue;
        for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[a]; i++) {
            CNodeAddress addr(static_cast<short>(a), static_cast<short>(i));
            CPathNode* node = GetNode(addr);
            if (node && GetNodePos(node).z > 2000.0f && node->NumberAdjNodes >= 2 && IsUsableCarNode(addr, node)) huNodes.push_back(GetNodePos(node));
        }
    }
}

// A spot on a lane along one of the links of the node at 'at' (away from the junctions), the link chosen at random
static bool HuSpotNear(const CVector& at, CVector& pos, CVector2D& dir, int lane) {
    for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) {
        if (!ThePaths.m_pPathNodes[a]) continue;
        for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[a]; i++) {
            CNodeAddress addr(static_cast<short>(a), static_cast<short>(i));
            CPathNode* node = GetNode(addr);
            if (!node || (GetNodePos(node) - at).Magnitude() > 0.5f) continue;
            const int k0 = static_cast<int>(HuRandom() * node->NumberAdjNodes);
            for (int j = 0; j < node->NumberAdjNodes; j++) {
                const int k = (k0 + j) % node->NumberAdjNodes;
                CNodeAddress toAddr = GetAdjacentNode(node, addr, k);
                CPathNode* to = GetNode(toAddr);
                CCarPathLink* link = to ? GetLinkBetween(addr, node, toAddr) : nullptr;
                if (!link || LanesToward(link, toAddr) < 1 || (GetNodePos(to) - at).Magnitude2D() < 12.0f) continue;
                const CVector2D d = (GetNodePos(to) - at).To2D();
                const float len = d.Magnitude();
                const CVector2D p = at.To2D() + d * (0.3f + 0.4f * HuRandom());
                ScCar c{ p.x, p.y, d.x / len, d.y / len, std::min(lane, LanesToward(link, toAddr) - 1), 0.0f, 0.0f, 0.0f };
                return ScPlace(c, pos, dir);
            }
            return false;
        }
    }
    return false;
}

// The player's car on the nearest lane (at the start: Av. A eastbound)
static void HuPlacePlayer(const CVector* around) {
    CVector pos;
    CVector2D dir;
    bool ok;
    if (around) {
        float best = 1e9f;
        CVector bestNode;
        for (const CVector& n : huNodes) {
            const float d = (n - *around).Magnitude();
            if (d < best) { best = d; bestNode = n; }
        }
        ok = best < 1e8f && HuSpotNear(bestNode, pos, dir, 0);
    }
    else {
        ScCar c{ 700.0f, -2156.0f, 1.0f, 0.0f, 1, 0.0f, 0.0f, 0.0f };
        ok = ScPlace(c, pos, dir);
    }
    if (!ok) { out << "  human: no lane for the player's car\n"; return; }
    const int ph = PlayerHandle();
    if (FindPlayerPed()->m_pVehicle) Command<COMMAND_WARP_CHAR_FROM_CAR_TO_COORD>(ph, pos.x, pos.y, pos.z + 3.0f);
    if (hu.playerVeh && CPools::GetVehicle(hu.playerHandle) == hu.playerVeh) Command<COMMAND_DELETE_CAR>(hu.playerHandle);
    bool ground = false;
    const float gz = FindGroundZ({ pos.x, pos.y, pos.z + 3.0f }, &ground);
    Command<COMMAND_CLEAR_AREA>(pos.x, pos.y, pos.z, 4.0f, 0);
    Command<COMMAND_CREATE_CAR>(carModel, pos.x, pos.y, (ground ? gz : pos.z) + 1.0f, &hu.playerHandle);
    hu.playerVeh = CPools::GetVehicle(hu.playerHandle);
    if (!hu.playerVeh) { out << "  human: the player's car was not created\n"; return; }
    Command<COMMAND_SET_CAR_HEADING>(hu.playerHandle, CGeneral::GetATanOfXY(dir.x, dir.y) * 57.2957795f - 90.0f);
    static_cast<CAutomobile*>(hu.playerVeh)->PlaceOnRoadProperly();
    Command<COMMAND_SET_CAR_PROOFS>(hu.playerHandle, 1, 1, 1, 1, 1);
    Command<COMMAND_FREEZE_CHAR_POSITION>(ph, 0);
    Command<COMMAND_WARP_CHAR_INTO_CAR>(ph, hu.playerHandle);
    Command<COMMAND_SET_PLAYER_CONTROL>(0, 1);
    Command<COMMAND_RESTORE_CAMERA_JUMPCUT>();
    hu.playerLast = hu.playerVeh->GetPosition();
    hu.badSince = 0;
}

static void HuRemove(HuCar& c) {
    if (c.veh && CPools::GetVehicle(c.handle) == c.veh) {
        if (c.driver >= 0 && CPools::GetPed(c.driver)) Command<COMMAND_DELETE_CHAR>(c.driver);
        Command<COMMAND_DELETE_CAR>(c.handle);
    }
    c = HuCar();
}

static CVector2D HuDestination(const CVector2D& from) {
    for (int tries = 0; tries < 30; tries++) {
        const CVector& n = huNodes[static_cast<size_t>(HuRandom() * (huNodes.size() - 1))];
        if ((n.To2D() - from).Magnitude() > 350.0f) return n.To2D();
    }
    return huNodes[0].To2D();
}

// One new car out of the player's sight: 110-380 m off, not ahead of the player within 220 m, no car within 12 m; at the
// speed of the cars going that way near it
static void HuSpawnOne(const CVector& player, const CVector2D& playerFwd) {
    for (int tries = 0; tries < 12; tries++) {
        const CVector& n = huNodes[static_cast<size_t>(HuRandom() * (huNodes.size() - 1))];
        const CVector2D rel = (n - player).To2D();
        const float dist = rel.Magnitude();
        if (dist < 110.0f || dist > 400.0f || std::abs(n.z - player.z) > 60.0f) continue;
        if (dist < 220.0f && CVector2D::Dot(rel * (1.0f / dist), playerFwd) > 0.5f) continue;
        CVector pos;
        CVector2D dir;
        if (!HuSpotNear(n, pos, dir, static_cast<int>(HuRandom() * 3.0f))) continue;
        bool free = true;
        float vSum = 0.0f;
        int vN = 0;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize && free; i++) {
            CVehicle* o = CPools::ms_pVehiclePool->GetAt(i);
            if (!o) continue;
            const float d = (o->GetPosition() - pos).Magnitude2D();
            if (d < 12.0f && std::abs(o->GetPosition().z - pos.z) < 5.0f) free = false;
            const CVector2D ov = o->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
            if (d < 100.0f && CVector2D::Dot(ov, dir) > 2.0f) { vSum += CVector2D::Dot(ov, dir); vN++; }
        }
        if (!free) continue;
        const int nm = (int)std::size(scModels);
        int model = -1;
        for (int k = 0, m0 = static_cast<int>(HuRandom() * nm); k < nm && model < 0; k++) {
            if (Command<COMMAND_HAS_MODEL_LOADED>(scModels[(m0 + k) % nm])) model = scModels[(m0 + k) % nm];
        }
        if (model < 0 || !Command<COMMAND_HAS_MODEL_LOADED>(7)) return;
        HuCar c;
        const int np = (int)std::size(scProfiles);
        const eDriverProfile prof = scProfiles[std::min(static_cast<int>(HuRandom() * np), np - 1)];
        const float speed = vN ? vSum / vN : 10.0f;
        if (!ScCreateCar(model, pos, dir, speed, false, prof, HuDestination(pos.To2D()), c.handle, c.driver, c.veh)) return;
        c.lastSpeed = speed;
        c.lastSpeedAt = Now();
        huCars.push_back(c);
        hu.spawned++;
        return;
    }
}

static void HuCloseCall(CVehicle* a, CVehicle* b, bool player, unsigned int now) {
    if ((a->GetPosition() - b->GetPosition()).Magnitude2D() > 14.0f) return;
    if (!BoxesTouch(a, b, 0.5f) || BoxesTouch(a, b, 0.05f)) return;
    const CVector2D rel = (b->GetPosition() - a->GetPosition()).To2D();
    const CVector2D vrel = (b->m_vecMoveSpeed - a->m_vecMoveSpeed).To2D() * GAME_SPEED_TO_MPS;
    if (-CVector2D::Dot(vrel, rel) / std::max(rel.Magnitude(), 0.1f) < 2.0f) return;
    auto key = std::make_pair(a, b);
    auto it = hu.close.find(key);
    if (it == hu.close.end() || now - it->second > 3000) (player ? hu.closePlayer : hu.closeAi)++;
    hu.close[key] = now;
}

static double HuMeanKmh() { return hu.speedN > 0 ? hu.speedSum / hu.speedN * MPS_TO_KMH : 0.0; }
static double HuPerCarMin(int n) { return n / std::max(hu.carSeconds / 60.0, 0.01); }

static void WriteHumanSummary(unsigned int now) {
    const float min = std::max((now - hu.runStart) / 60000.0f, 0.01f);
    const int ai = collisionCount - hu.collAtStart - humanPlayerHits;
    out << "\n===== HUMAN DRIVE =====\n";
    out << Format("HUMAN %.1f min, %d brain cars wanted, %d put in, %d trips done, %d taken away far, %d stuck\n", min, humanCarsWanted,
        hu.spawned, hu.trips, hu.removedFar, hu.stuck);
    out << Format("HUMAN collisions: brain-brain %d (%.2f/min), with the player %d; close calls brain-brain %d, with the player %d\n",
        ai, ai / min, humanPlayerHits, hu.closeAi, hu.closePlayer);
    out << Format("HUMAN traffic: mean speed %.1f km/h, hard brakes %.2f/car-min, lane changes %.2f/car-min\n", HuMeanKmh(),
        HuPerCarMin(hu.hardBrakes), HuPerCarMin(hu.laneChanges));
    out << Format("HUMAN player: %.2f km driven\n", hu.playerDist / 1000.0f);
    out << "hard brakes by limiter:";
    for (const auto& [why, n] : hardBrakeWhy) out << Format(" %s %d;", why.c_str(), n);
    out << "\n" << Brain::Stats() << "\n";
    out.flush();
}

// Every frame (instead of the trip). true: finished
static bool UpdateHuman(CPlayerPed* player, unsigned int now) {
    Command<COMMAND_SET_CAR_DENSITY_MULTIPLIER>(0.0f);
    CCarCtrl::MaxNumberOfCarsInUse = 0;
    cfgAmbientSpawn = false;
    Command<COMMAND_SET_TIME_OF_DAY>(13, 0);
    switch (hu.phase) {
    case HuState::START: {
        WdStage("human: start");
        const float z = 2260.0f;
        Command<COMMAND_SET_CHAR_COORDINATES>(PlayerHandle(), 700.0f, -2156.0f, z + 30.0f);
        Command<COMMAND_FREEZE_CHAR_POSITION>(PlayerHandle(), 1);
        Command<COMMAND_LOAD_SCENE>(700.0f, -2156.0f, z);
        for (int m : scModels) Command<COMMAND_REQUEST_MODEL>(m);
        Command<COMMAND_REQUEST_MODEL>(7);
        Command<COMMAND_REQUEST_MODEL>(carModel);
        out << Format("\n--- Human drive: %d brain cars, %.0f min (F7: car back on the road, F8: end)\n", humanCarsWanted, humanMinutes);
        out.flush();
        suiteLabel = "VOCE DIRIGINDO";
        hu.phase = HuState::LOAD;
        hu.phaseAt = now;
        return false;
    }
    case HuState::LOAD:
        if (now - hu.phaseAt < 3000) return false;
        Command<COMMAND_LOAD_ALL_MODELS_NOW>();
        HuCollectNodes();
        if (huNodes.size() < 10) {
            if (now - hu.phaseAt > 15000) { out << "  human: no town roads loaded\n"; return true; }
            return false;
        }
        HuPlacePlayer(nullptr);
        if (!hu.playerVeh) return true;
        out << Format("  town nodes %d; driving from %.2f min\n", (int)huNodes.size(), Minutes());
        out.flush();
        hu.phase = HuState::RUN;
        hu.runStart = hu.lastLive = now;
        hu.collAtStart = collisionCount;
        humanPlayerHits = 0;
        return false;
    case HuState::RUN: {
        WdStage("human: run");
        const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
        const bool f7 = KeyPressed(VK_F7) != 0, f8 = KeyPressed(VK_F8) != 0;
        const bool lost = !hu.playerVeh || CPools::GetVehicle(hu.playerHandle) != hu.playerVeh;
        if (!lost) {
            const bool bad = hu.playerVeh->m_nStatus == STATUS_WRECKED || hu.playerVeh->GetUp().z < 0.3f;
            if (!bad) hu.badSince = 0;
            else if (!hu.badSince) hu.badSince = now;
            hu.playerVeh->m_fHealth = 1000.0f;
        }
        if ((f7 && !hu.f7) || lost || (hu.badSince && now - hu.badSince > 3000)) {
            const CVector at = lost ? player->GetPosition() : hu.playerVeh->GetPosition();
            out << Format("  human: the player's car back on the road at (%.0f, %.0f)\n", at.x, at.y);
            HuPlacePlayer(&at);
        }
        if (f8 && !hu.f8) hu.endAsked = true;
        hu.f7 = f7;
        hu.f8 = f8;
        CVehicle* pv = hu.playerVeh && CPools::GetVehicle(hu.playerHandle) == hu.playerVeh ? hu.playerVeh : nullptr;
        const CVector pp = pv ? pv->GetPosition() : player->GetPosition();
        CVector2D pf = (pv ? pv->GetForward() : player->GetForward()).To2D();
        pf = pf * (1.0f / std::max(pf.Magnitude(), 0.01f));
        if (pv) {
            hu.playerDist += std::min((pp - hu.playerLast).Magnitude2D(), 50.0f);
            hu.playerLast = pp;
        }

        // The traffic: hard brakes, lane changes, speed; arrived -> a new destination; far or stuck -> away
        for (HuCar& c : huCars) {
            if (!c.veh || CPools::GetVehicle(c.handle) != c.veh || c.veh->m_nStatus == STATUS_WRECKED) { HuRemove(c); continue; }
            c.veh->m_fHealth = 1000.0f;
            ExtendedData& x = vehExData.Get(c.veh);
            const CVector p = c.veh->GetPosition();
            const float speed = c.veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
            hu.speedSum += speed;
            hu.speedN += 1.0;
            hu.carSeconds += dt;
            if (x.laneState != LANE_KEEP && x.changeStart != c.lastChangeStart) { c.lastChangeStart = x.changeStart; hu.laneChanges++; }
            if (now - c.lastSpeedAt >= 300) {
                const float decel = (c.lastSpeed - speed) / ((now - c.lastSpeedAt) / 1000.0f);
                if (decel > 6.0f && now - c.lastHardBrake > 1500) { hu.hardBrakes++; c.lastHardBrake = now; LogHardBrake(c.veh, x, decel, c.lastSpeed); }
                c.lastSpeed = speed;
                c.lastSpeedAt = now;
            }
            if ((p.To2D() - x.destination).Magnitude() < 25.0f) { SetFixedDestination(c.veh, HuDestination(p.To2D())); hu.trips++; }
            if (speed > 0.5f || x.limiter == LIMIT_LIGHT) c.stillSince = 0;
            else if (!c.stillSince) c.stillSince = now;
            if (c.stillSince && now - c.stillSince > 45000) {
                hu.stuck++;
                out << Format("  human: car %d stuck 45 s at (%.0f, %.0f), lead gap %.1f, limiter %s, %.0f m from the player\n", c.handle, p.x, p.y,
                    x.brainLeadGap, limiterNames[x.limiter], (p - pp).Magnitude());
                HuRemove(c);
                continue;
            }
            // (behind the player: gone at 420 m; ahead of a fast player it is still to come, 520)
            const float farAt = CVector2D::Dot((p - pp).To2D(), pf) > 0.0f ? 520.0f : 420.0f;
            if ((p - pp).Magnitude() > farAt) { hu.removedFar++; HuRemove(c); }
        }
        huCars.erase(std::remove_if(huCars.begin(), huCars.end(), [](const HuCar& c) { return !c.veh; }), huCars.end());
        if ((int)huCars.size() < humanCarsWanted && now - hu.lastSpawnTry > 50) {
            hu.lastSpawnTry = now;
            HuSpawnOne(pp, pf);
        }

        // Close calls (within 0.5 m, not touching, closing at 2+ m/s; once per pair in 3 s)
        for (size_t i = 0; i < huCars.size(); i++) {
            for (size_t j = i + 1; j < huCars.size(); j++) HuCloseCall(huCars[i].veh, huCars[j].veh, false, now);
            if (pv) HuCloseCall(pv, huCars[i].veh, true, now);
        }

        const float min = (now - hu.runStart) / 60000.0f;
        const int ai = collisionCount - hu.collAtStart - humanPlayerHits;
        humanHud = Format("carros %d | batidas IA-IA %d (%.2f/min), com voce %d | quase-batidas %d / com voce %d | freadas fortes %.2f/carro-min | "
            "trocas %.2f/carro-min | media %.0f km/h | travados %d | F7 carro de volta, F8 fim",
            (int)huCars.size(), ai, ai / std::max(min, 0.05f), humanPlayerHits, hu.closeAi, hu.closePlayer, HuPerCarMin(hu.hardBrakes),
            HuPerCarMin(hu.laneChanges), HuMeanKmh(), hu.stuck);
        if (now - hu.lastLive > 10000) {
            hu.lastLive = now;
            out << Format("[human] t %.1f min | cars %d | collisions brain-brain %d, player %d | close %d/%d | hard brakes %d, lane changes %d | "
                "mean %.1f km/h | stuck %d, far %d, trips %d | player at (%.0f, %.0f) %.0f km/h\n",
                min, (int)huCars.size(), ai, humanPlayerHits, hu.closeAi, hu.closePlayer, hu.hardBrakes, hu.laneChanges, HuMeanKmh(),
                hu.stuck, hu.removedFar, hu.trips, pp.x, pp.y, pv ? pv->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * MPS_TO_KMH : 0.0f);
            out.flush();
        }
        if (hu.endAsked || min > humanMinutes) {
            WriteHumanSummary(now);
            for (HuCar& c : huCars) HuRemove(c);
            huCars.clear();
            humanHud.clear();
            return true;
        }
        return false;
    }
    }
    return false;
}
