/*
    Scenario suite (Scenario = suite in the autotest ini): short, repeatable traffic situations in the test town
    (tools/make_town.py) instead of a long trip through random traffic. No other traffic; every car is placed by the
    scenario (where, which lane, how fast, where it goes, which driver), the camera fixed over the place. Each scenario
    runs Repeats times with small seeded variations (start a few metres off, speed +-10%), so the same code gives the same
    numbers and a change can be measured. Per run: collisions, close calls, lane changes, hard brakes, cars that got
    through and the time it took; scenarios.csv has one row per run, the log a table per scenario.

    Scenarios = retorno_j8,parado,fila   (keys below; empty: all of them)
    Repeats = 3
    Included by AutoTest.h, inside namespace AutoTest.
*/
#pragma once

// One car of a scenario. dir: its way (a road direction, it is put on the nearest lane going that way); lane 0 is the
// leftmost one; parked: no driver, a car standing in the lane
struct ScCar {
    float x, y, dx, dy;
    int lane;
    float speed;           // m/s at the start
    float destX, destY;
    float delay = 0.0f;    // s after the start
    bool parked = false;
};
struct Scenario {
    const char* key;
    const char* name;
    float cx, cy;          // the place (camera, clearing)
    int seconds;           // time limit
    const ScCar* cars;
    int numCars;
};

// Av. B (3+3) ends at J8 (500, -2340/-2360): westbound traffic turns north or south onto Rua x=500 (1+1), west onto the
// rural road, or U-turns into Av. B eastbound; Rua x=500 crosses it both ways and turns into Av. B
static const ScCar scJ8[] = {
    { 760.0f, -2340.0f, -1.0f,  0.0f, 0, 14.0f, 1000.0f, -2360.0f },          // U-turn
    { 730.0f, -2340.0f, -1.0f,  0.0f, 1, 14.0f,  500.0f, -2520.0f },          // left, south
    { 700.0f, -2340.0f, -1.0f,  0.0f, 2, 13.0f,  500.0f, -2200.0f },          // right, north
    { 670.0f, -2340.0f, -1.0f,  0.0f, 0, 14.0f,  270.0f, -2328.0f },          // the rural road
    { 640.0f, -2340.0f, -1.0f,  0.0f, 1, 15.0f, 1000.0f, -2360.0f },          // U-turn
    { 500.0f, -2480.0f,  0.0f,  1.0f, 0, 11.0f, 1000.0f, -2360.0f },          // north, right into Av. B
    { 500.0f, -2440.0f,  0.0f,  1.0f, 0, 11.0f,  500.0f, -2200.0f, 2.0f },    // north, across both carriageways
    { 420.0f, -2381.0f,  0.97f, 0.24f, 0, 10.0f, 1000.0f, -2360.0f },         // from the rural road into Av. B
    { 500.0f, -2250.0f,  0.0f, -1.0f, 0, 11.0f,  270.0f, -2328.0f, 1.0f },    // south, across, to the rural road
};
// Av. A eastbound (2 lanes) between J2 and J3: a car standing in the right lane; the cars coming in both lanes have to
// get round it or wait for a gap in the left one
static const ScCar scParked[] = {
    { 1010.0f, -2156.0f, 1.0f, 0.0f, 1,  0.0f,    0.0f,     0.0f, 0.0f, true },
    {  900.0f, -2156.0f, 1.0f, 0.0f, 1, 14.0f, 1350.0f, -2156.0f },
    {  880.0f, -2156.0f, 1.0f, 0.0f, 0, 14.0f, 1350.0f, -2156.0f },
    {  860.0f, -2156.0f, 1.0f, 0.0f, 1, 13.0f, 1350.0f, -2156.0f },
    {  840.0f, -2156.0f, 1.0f, 0.0f, 0, 13.0f, 1350.0f, -2156.0f },
    {  820.0f, -2156.0f, 1.0f, 0.0f, 1, 12.0f, 1350.0f, -2156.0f },
    {  820.0f, -2156.0f, 1.0f, 0.0f, 1, 14.0f, 1350.0f, -2156.0f, 6.0f },
    {  820.0f, -2156.0f, 1.0f, 0.0f, 0, 14.0f, 1350.0f, -2156.0f, 9.0f },
};
// Av. A westbound (2 lanes) at the light of J3 (Rua x=1100, one way south): cars waiting at the line and more arriving;
// two of them turn left into Rua x=1100
static const ScCar scQueue[] = {
    { 1135.0f, -2144.0f, -1.0f, 0.0f, 0,  0.0f, 1100.0f, -2300.0f },          // left
    { 1135.0f, -2144.0f, -1.0f, 0.0f, 1,  0.0f,  850.0f, -2144.0f },
    { 1150.0f, -2144.0f, -1.0f, 0.0f, 1,  0.0f,  850.0f, -2144.0f },
    { 1290.0f, -2144.0f, -1.0f, 0.0f, 0, 14.0f, 1100.0f, -2300.0f },          // left
    { 1300.0f, -2144.0f, -1.0f, 0.0f, 1, 14.0f,  850.0f, -2144.0f },
    { 1330.0f, -2144.0f, -1.0f, 0.0f, 0, 15.0f,  850.0f, -2144.0f },
    { 1360.0f, -2144.0f, -1.0f, 0.0f, 1, 13.0f,  850.0f, -2144.0f },
    { 1370.0f, -2144.0f, -1.0f, 0.0f, 0, 14.0f,  850.0f, -2144.0f, 5.0f },
};
// The ring freeway's south side, westbound, busy: 24 cars in its 3 lanes and 12 more coming, into the work zone (x 1100
// -> 600: the right lane closed): the cars in the right lane merge into the gaps the middle lane leaves them (zipper)
static const ScCar scZipper[] = {
    { 1420.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f },
    { 1384.0f, -2850.0f, -1.00f, 0.00f, 0, 21.0f, 350.0f, -2850.0f },
    { 1348.0f, -2850.0f, -1.00f, 0.00f, 0, 23.0f, 350.0f, -2850.0f },
    { 1312.0f, -2850.0f, -1.00f, 0.00f, 0, 20.0f, 350.0f, -2850.0f },
    { 1276.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f },
    { 1240.0f, -2850.0f, -1.00f, 0.00f, 0, 21.0f, 350.0f, -2850.0f },
    { 1204.0f, -2850.0f, -1.00f, 0.00f, 0, 23.0f, 350.0f, -2850.0f },
    { 1168.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f },
    { 1408.0f, -2850.0f, -1.00f, 0.00f, 1, 21.0f, 350.0f, -2850.0f },
    { 1372.0f, -2850.0f, -1.00f, 0.00f, 1, 23.0f, 350.0f, -2850.0f },
    { 1336.0f, -2850.0f, -1.00f, 0.00f, 1, 20.0f, 350.0f, -2850.0f },
    { 1300.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f },
    { 1264.0f, -2850.0f, -1.00f, 0.00f, 1, 21.0f, 350.0f, -2850.0f },
    { 1228.0f, -2850.0f, -1.00f, 0.00f, 1, 23.0f, 350.0f, -2850.0f },
    { 1192.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f },
    { 1156.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f },
    { 1396.0f, -2850.0f, -1.00f, 0.00f, 2, 23.0f, 350.0f, -2850.0f },
    { 1360.0f, -2850.0f, -1.00f, 0.00f, 2, 20.0f, 350.0f, -2850.0f },
    { 1324.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f },
    { 1288.0f, -2850.0f, -1.00f, 0.00f, 2, 21.0f, 350.0f, -2850.0f },
    { 1252.0f, -2850.0f, -1.00f, 0.00f, 2, 23.0f, 350.0f, -2850.0f },
    { 1216.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f },
    { 1180.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f },
    { 1144.0f, -2850.0f, -1.00f, 0.00f, 2, 21.0f, 350.0f, -2850.0f },
    { 1420.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1380.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1408.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1368.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1396.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1356.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f, 6.0f },
    { 1420.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f, 12.0f },
    { 1380.0f, -2850.0f, -1.00f, 0.00f, 0, 22.0f, 350.0f, -2850.0f, 12.0f },
    { 1408.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f, 12.0f },
    { 1368.0f, -2850.0f, -1.00f, 0.00f, 1, 22.0f, 350.0f, -2850.0f, 12.0f },
    { 1396.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f, 12.0f },
    { 1356.0f, -2850.0f, -1.00f, 0.00f, 2, 22.0f, 350.0f, -2850.0f, 12.0f },
};
// The east entry, busy: 12 cars coming down the ring (southbound, 3 lanes) and 6 from the roundabout onto it, one
// after another, on the acceleration lane, which ends 150 m on (a zipper on the bend)
static const ScCar scRamp[] = {
    { 2700.0f, -2290.0f, 0.00f, -1.00f, 0, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2340.0f, 0.00f, -1.00f, 0, 23.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2390.0f, 0.00f, -1.00f, 0, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2440.0f, 0.00f, -1.00f, 0, 23.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2300.0f, 0.00f, -1.00f, 1, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2350.0f, 0.00f, -1.00f, 1, 23.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2400.0f, 0.00f, -1.00f, 1, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2450.0f, 0.00f, -1.00f, 1, 23.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2310.0f, 0.00f, -1.00f, 2, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2360.0f, 0.00f, -1.00f, 2, 23.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2410.0f, 0.00f, -1.00f, 2, 24.0f, 2400.0f, -2850.0f },
    { 2700.0f, -2460.0f, 0.00f, -1.00f, 2, 23.0f, 2400.0f, -2850.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f, 2.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f, 4.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f, 6.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f, 8.0f },
    { 2600.0f, -2497.0f, 0.99f, -0.14f, 0, 14.0f, 2400.0f, -2850.0f, 10.0f },
};
// Av. B busy both ways between its lights (12 cars each way in its 3 lanes) and the cross streets (Rua x=1100 south,
// Rua x=800 and x=1700 north) feeding its junctions
static const ScCar scAvenue[] = {
    { 760.0f, -2359.6f, 1.00f, 0.00f, 0, 13.0f, 1650.0f, -2359.6f },
    { 700.0f, -2359.6f, 1.00f, 0.00f, 0, 12.0f, 1650.0f, -2359.6f },
    { 640.0f, -2359.6f, 1.00f, 0.00f, 0, 13.0f, 1650.0f, -2359.6f },
    { 580.0f, -2359.6f, 1.00f, 0.00f, 0, 12.0f, 1650.0f, -2359.6f },
    { 745.0f, -2359.6f, 1.00f, 0.00f, 1, 13.0f, 1650.0f, -2359.6f },
    { 685.0f, -2359.6f, 1.00f, 0.00f, 1, 12.0f, 1650.0f, -2359.6f },
    { 625.0f, -2359.6f, 1.00f, 0.00f, 1, 13.0f, 1650.0f, -2359.6f },
    { 565.0f, -2359.6f, 1.00f, 0.00f, 1, 12.0f, 1650.0f, -2359.6f },
    { 730.0f, -2359.6f, 1.00f, 0.00f, 2, 13.0f, 1650.0f, -2359.6f },
    { 670.0f, -2359.6f, 1.00f, 0.00f, 2, 12.0f, 1650.0f, -2359.6f },
    { 610.0f, -2359.6f, 1.00f, 0.00f, 2, 13.0f, 1650.0f, -2359.6f },
    { 550.0f, -2359.6f, 1.00f, 0.00f, 2, 12.0f, 1650.0f, -2359.6f },
    { 1740.0f, -2340.4f, -1.00f, 0.00f, 0, 13.0f, 850.0f, -2340.4f },
    { 1800.0f, -2340.4f, -1.00f, 0.00f, 0, 12.0f, 850.0f, -2340.4f },
    { 1860.0f, -2340.4f, -1.00f, 0.00f, 0, 13.0f, 850.0f, -2340.4f },
    { 1920.0f, -2340.4f, -1.00f, 0.00f, 0, 12.0f, 850.0f, -2340.4f },
    { 1755.0f, -2340.4f, -1.00f, 0.00f, 1, 13.0f, 850.0f, -2340.4f },
    { 1815.0f, -2340.4f, -1.00f, 0.00f, 1, 12.0f, 850.0f, -2340.4f },
    { 1875.0f, -2340.4f, -1.00f, 0.00f, 1, 13.0f, 850.0f, -2340.4f },
    { 1935.0f, -2340.4f, -1.00f, 0.00f, 1, 12.0f, 850.0f, -2340.4f },
    { 1770.0f, -2340.4f, -1.00f, 0.00f, 2, 13.0f, 850.0f, -2340.4f },
    { 1830.0f, -2340.4f, -1.00f, 0.00f, 2, 12.0f, 850.0f, -2340.4f },
    { 1890.0f, -2340.4f, -1.00f, 0.00f, 2, 13.0f, 850.0f, -2340.4f },
    { 1950.0f, -2340.4f, -1.00f, 0.00f, 2, 12.0f, 850.0f, -2340.4f },
    { 1100.0f, -2200.0f, 0.00f, -1.00f, 0, 11.0f, 1100.0f, -2530.0f },
    { 800.0f, -2520.0f, 0.00f, 1.00f, 0, 11.0f, 800.0f, -2175.0f },
    { 1100.0f, -2250.0f, 0.00f, -1.00f, 0, 11.0f, 1100.0f, -2530.0f },
    { 800.0f, -2470.0f, 0.00f, 1.00f, 0, 11.0f, 800.0f, -2175.0f },
    { 1100.0f, -2210.0f, 0.00f, -1.00f, 1, 11.0f, 1100.0f, -2530.0f },
    { 800.0f, -2510.0f, 0.00f, 1.00f, 1, 11.0f, 800.0f, -2175.0f },
    { 1100.0f, -2260.0f, 0.00f, -1.00f, 1, 11.0f, 1100.0f, -2530.0f },
    { 800.0f, -2460.0f, 0.00f, 1.00f, 1, 11.0f, 800.0f, -2175.0f },
    { 1700.0f, -2500.0f, 0.00f, 1.00f, 0, 11.0f, 1700.0f, -2175.0f },
    { 1700.0f, -2450.0f, 0.00f, 1.00f, 0, 11.0f, 1700.0f, -2175.0f },
};
static const Scenario scenarios[] = {
    { "retorno_j8", "J8: fim da Av. B (retorno, conversoes, cruzamento)", 560.0f, -2350.0f, 60, scJ8, (int)std::size(scJ8) },
    { "parado", "Carro parado na faixa (Av. A)", 980.0f, -2156.0f, 45, scParked, (int)std::size(scParked) },
    { "fila", "Fila no semaforo (Av. A x Rua 1100)", 1180.0f, -2144.0f, 55, scQueue, (int)std::size(scQueue) },
    { "ziper", "Obras na rodovia: 3 -> 2 faixas (ziper)", 950.0f, -2850.0f, 90, scZipper, (int)std::size(scZipper) },
    { "avenida", "Av. B cheia nos dois sentidos, com as ruas transversais", 1200.0f, -2350.0f, 70, scAvenue, (int)std::size(scAvenue) },
    { "rampa", "Entrada leste na rodovia (faixa de aceleracao)", 2680.0f, -2600.0f, 55, scRamp, (int)std::size(scRamp) },
};
static constexpr int NUM_SCENARIOS = (int)std::size(scenarios);
static const int scModels[] = { 426, 405, 400, 445, 410, 421, 439, 466, 492, 540, 547, 551, 560, 579, 402, 415, 413, 482 };
static const eDriverProfile scProfiles[] = { PROFILE_NORMAL, PROFILE_FAST, PROFILE_CALM, PROFILE_AGGRESSIVE, PROFILE_NORMAL, PROFILE_SAFE };


static std::vector<int> suiteList;   // scenario indices to run
static int suiteRepeats = 3;
static std::ofstream suiteCsv;

struct ScRunCar {
    int handle = -1, driver = -1;
    CVehicle* veh = nullptr;
    bool spawned = false, arrived = false, failed = false;
    float arriveTime = 0.0f;
    unsigned int lastChangeStart = 0;
    float lastSpeed = 0.0f;
    unsigned int lastSpeedAt = 0, lastHardBrake = 0;
    int laneChanges = 0, hardBrakes = 0;
};
struct ScState {
    int listPos = -1, rep = 0;
    enum { NEXT, LOAD, RUN, END } phase = NEXT;
    unsigned int phaseAt = 0, runStart = 0;
    ScRunCar cars[48];
    unsigned int seed = 1;
    int collisionsAtStart = 0, closeCalls = 0;
    std::map<std::pair<CVehicle*, CVehicle*>, unsigned int> close; // pairs within 0.5 m, last seen
    CVector camLook, camDir;            // the following camera: where it looks, the cars' way (eased)
    float camBack = 55.0f;              // how far back (and up) it is: further out the more the cars spread
    unsigned int playerMovedAt = 0;
};
static ScState sc;
struct ScTotals { int runs = 0, passed = 0, collisions = 0, closeCalls = 0, laneChanges = 0, hardBrakes = 0, cars = 0, arrived = 0; float clearSum = 0.0f; };
static ScTotals scTotals[NUM_SCENARIOS];

static float ScRandom() { // the variations: the same every test
    sc.seed = sc.seed * 1103515245u + 12345u;
    return ((sc.seed >> 8) & 0xFFFF) / 65535.0f;
}

static void InitSuite(CIniReader& ini) {
    suiteMode = ini.ReadString("AutoTest", "Scenario", "") == "suite";
    if (!suiteMode) return;
    suiteRepeats = std::clamp(ini.ReadInteger("AutoTest", "Repeats", suiteRepeats), 1, 20);
    std::string want = ini.ReadString("AutoTest", "Scenarios", "");
    for (int i = 0; i < NUM_SCENARIOS; i++) {
        if (want.empty() || ("," + want + ",").find(std::string(",") + scenarios[i].key + ",") != std::string::npos) suiteList.push_back(i);
    }
    stopOnOscillation = false; // a jam is one of the results here
    noTraffic = true;
    cfgAmbientSpawn = false;
}

// On the lane 'lane' (0: the leftmost) of the road going (dx, dy) nearest to (x, y): where and which heading
static bool ScPlace(const ScCar& c, CVector& pos, CVector2D& dir) {
    const CVector2D want(c.dx, c.dy), at(c.x, c.y);
    float best = 40.0f;
    for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) {
        if (!ThePaths.m_pPathNodes[a]) continue;
        for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[a]; i++) {
            CNodeAddress addr(static_cast<short>(a), static_cast<short>(i));
            CPathNode* node = GetNode(addr);
            if (!node || GetNodePos(node).z < 2000.0f || (GetNodePos(node).To2D() - at).Magnitude() > 400.0f) continue;
            for (int k = 0; k < node->NumberAdjNodes; k++) {
                CNodeAddress toAddr = GetAdjacentNode(node, addr, k);
                CPathNode* to = GetNode(toAddr);
                CCarPathLink* link = to ? GetLinkBetween(addr, node, toAddr) : nullptr;
                if (!link || LanesToward(link, toAddr) <= c.lane) continue;
                CVector2D d = (GetNodePos(to) - GetNodePos(node)).To2D();
                const float len = d.Magnitude();
                if (len < 1.0f) continue;
                d *= 1.0f / len;
                if (CVector2D::Dot(d, want) < 0.9f) continue;
                const float t = CVector2D::Dot(at - GetNodePos(node).To2D(), d);
                if (t < -1.0f || t > len + 1.0f) continue;
                const CVector2D rel = at - GetNodePos(node).To2D();
                const float across = std::abs(d.x * rel.y - d.y * rel.x);
                if (across >= best) continue;
                best = across;
                const CVector2D r(d.y, -d.x);
                const CVector2D lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
                const float along = CVector2D::Dot(at - lp, d);
                const CVector2D p2 = lp + d * along + r * ((link->OneWayLaneOffset() + c.lane) * LANE_WIDTH);
                pos = CVector(p2.x, p2.y, GetNodePos(node).z);
                dir = d;
            }
        }
    }
    return best < 40.0f;
}

// A car on the road at pos going dir at speed m/s, ours (the game never removes it), with a driver of that profile going
// to dest (parked: no driver)
static bool ScCreateCar(int model, const CVector& pos, const CVector2D& dir, float speed, bool parked, eDriverProfile prof,
    const CVector2D& dest, int& handle, int& driver, CVehicle*& veh) {
    bool ground = false;
    const float gz = FindGroundZ({ pos.x, pos.y, pos.z + 3.0f }, &ground);
    Command<COMMAND_CLEAR_AREA>(pos.x, pos.y, pos.z, 3.0f, 0);
    Command<COMMAND_CREATE_CAR>(model, pos.x, pos.y, (ground ? gz : pos.z) + 1.0f, &handle);
    veh = CPools::GetVehicle(handle);
    if (!veh) return false;
    Command<COMMAND_SET_CAR_HEADING>(handle, CGeneral::GetATanOfXY(dir.x, dir.y) * 57.2957795f - 90.0f);
    static_cast<CAutomobile*>(veh)->PlaceOnRoadProperly();
    Command<COMMAND_SET_CAR_PROOFS>(handle, 1, 1, 1, 1, 1);
    veh->m_nCreatedBy = MISSION_VEHICLE;
    if (parked) return true;
    Command<COMMAND_CREATE_RANDOM_CHAR_AS_DRIVER>(handle, &driver);
    if (!veh->m_pDriver) Command<COMMAND_CREATE_CHAR_INSIDE_CAR>(handle, 4, 7, &driver); // (male01)
    Command<COMMAND_CAR_WANDER_RANDOMLY>(handle);
    Command<COMMAND_SET_CAR_DRIVING_STYLE>(handle, 0);
    Command<COMMAND_SET_CAR_CRUISE_SPEED>(handle, 20.0f);
    veh->m_vecMoveSpeed = CVector(dir.x, dir.y, 0.0f) * (speed / GAME_SPEED_TO_MPS);
    ExtendedData& x = vehExData.Get(veh);
    x.forceDrive = true;
    x.bInitialized = true;
    x.profile = prof;
    x.bRacer = profiles[prof].racingLogic;
    x.aggression = profiles[prof].aggression;
    x.speedVariation = 1.0f;
    SetFixedDestination(veh, dest);
    return true;
}

static void ScSpawn(ScRunCar& rc, const ScCar& c, int index) {
    WdStage("suite: spawn", index);
    // Its model, or the next one of the list that is loaded, and the spare driver's (a car or ped can't be created with
    // a model not loaded): else tried again next frame
    const int n = (int)std::size(scModels);
    int model = -1;
    for (int k = 0; k < n && model < 0; k++) {
        const int m = scModels[(index * 7 + sc.rep * 3 + k) % n];
        if (Command<COMMAND_HAS_MODEL_LOADED>(m)) model = m;
        else if (k == 0) Command<COMMAND_REQUEST_MODEL>(m);
    }
    if (model < 0 || !Command<COMMAND_HAS_MODEL_LOADED>(7)) { Command<COMMAND_REQUEST_MODEL>(7); return; }
    CVector pos;
    CVector2D dir;
    ScCar v = c;
    const unsigned int seedBefore = sc.seed;
    if (sc.rep > 0) { // the variations (run 1 as written)
        const float shift = (ScRandom() - 0.5f) * 8.0f;
        v.x += c.dx * shift;
        v.y += c.dy * shift;
        v.speed *= 0.9f + 0.2f * ScRandom();
    }
    if (!ScPlace(v, pos, dir)) { rc.spawned = rc.failed = true; out << Format("    car %d: no lane there\n", index); return; }
    // a car coming later: only on a free spot (one made on the ramp on top of the one before it)
    if (c.delay > 0.0f) {
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
            CVehicle* o = CPools::ms_pVehiclePool->GetAt(i);
            if (o && (o->GetPosition() - pos).Magnitude2D() < 8.0f && std::abs(o->GetPosition().z - pos.z) < 5.0f) {
                sc.seed = seedBefore; // (the same variation on the next try)
                return;
            }
        }
    }
    rc.spawned = true;
    if (!ScCreateCar(model, pos, dir, v.speed, c.parked, scProfiles[index % (int)std::size(scProfiles)], CVector2D(c.destX, c.destY),
            rc.handle, rc.driver, rc.veh)) {
        rc.failed = true;
        out << Format("    car %d: not created\n", index);
        return;
    }
    if (c.parked) { rc.arrived = true; return; } // (not counted: it stays)
    rc.lastSpeed = v.speed;
    rc.lastSpeedAt = Now();
}

// A hard brake: what was in charge of its speed then (counted by limiter in the summary, the first 150 in the log)
static std::map<std::string, int> hardBrakeWhy;
static void LogHardBrake(CVehicle* veh, const ExtendedData& x, float decel, float fromSpeed) {
    // what asked for the hardest braking in the last 0.9 s (none: not planned, a knock or a bump)
    const bool planned = Now() - x.brakePeakAt < 900;
    std::string why = planned ? limiterNames[x.brakePeakLim] : "not planned";
    if (planned && x.brakePeakLim == LIMIT_LIGHT) why += x.lightColor == LIGHT_RED ? " red" : " yellow";
    hardBrakeWhy[why]++;
    static int logged = 0;
    if (logged++ >= 150) return;
    const CVector p = veh->GetPosition();
    out << Format("    hard brake: car %d at (%.0f, %.0f) %.0f km/h, %.1f m/s2 (planned %.1f), %s, lead gap %.1f %.0f km/h, light %d at %.0f m, lane %s\n",
        CPools::GetVehicleRef(veh), p.x, p.y, fromSpeed * MPS_TO_KMH, decel, planned ? x.brakePeakA : 0.0f, why.c_str(), x.gap, x.leaderSpeed * MPS_TO_KMH, (int)x.lightColor,
        x.lightDist, x.laneState == LANE_CHANGING ? "changing" : "keep");
}

static void ScRemove(ScRunCar& rc) {
    WdStage("suite: remove");
    if (rc.veh && CPools::GetVehicle(rc.handle) == rc.veh) {
        if (rc.driver >= 0 && CPools::GetPed(rc.driver)) Command<COMMAND_DELETE_CHAR>(rc.driver);
        Command<COMMAND_DELETE_CAR>(rc.handle);
    }
    rc.veh = nullptr;
    rc.handle = rc.driver = -1;
}

// Everything that isn't the scenario's within 400 m of it
static void ScClear(const Scenario& s) {
    WdStage("suite: clear");
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v || (v->GetPosition().To2D() - CVector2D(s.cx, s.cy)).Magnitude() > 400.0f) continue;
        bool ours = false;
        for (const ScRunCar& rc : sc.cars) ours |= rc.veh == v;
        if (ours || v == FindPlayerVehicle(-1, false)) continue;
        if (v->m_nCreatedBy == RANDOM_VEHICLE) spawnRemovals.push_back(v);
        else {
            const int h = CPools::GetVehicleRef(v);
            if (v->m_pDriver) Command<COMMAND_DELETE_CHAR>(CPools::GetPedRef(v->m_pDriver));
            Command<COMMAND_DELETE_CAR>(h);
        }
    }
}


static void ScFinishRun(const Scenario& s, int si, float seconds) {
    int cars = 0, arrived = 0, laneChanges = 0, hardBrakes = 0;
    float clear = 0.0f;
    for (int i = 0; i < s.numCars; i++) {
        const ScRunCar& rc = sc.cars[i];
        if (s.cars[i].parked) continue;
        cars++;
        if (rc.arrived && !rc.failed) { arrived++; clear = std::max(clear, rc.arriveTime); }
        laneChanges += rc.laneChanges;
        hardBrakes += rc.hardBrakes;
    }
    const int collisions = collisionCount - sc.collisionsAtStart;
    const bool pass = collisions == 0 && arrived == cars;
    if (arrived < cars) clear = seconds;
    out << Format("SCENARIO %s run %d/%d: %s | collisions %d, close calls %d, through %d/%d in %.1f s, lane changes %d, hard brakes %d\n",
        s.key, sc.rep + 1, suiteRepeats, pass ? "PASS" : "FAIL", collisions, sc.closeCalls, arrived, cars, clear, laneChanges, hardBrakes);
    for (int i = 0; i < s.numCars; i++) {
        const ScRunCar& rc = sc.cars[i];
        if (s.cars[i].parked || (rc.arrived && !rc.failed)) continue;
        out << Format("    car %d did not get through", i);
        if (rc.veh && CPools::GetVehicle(rc.handle) == rc.veh) {
            const CVector p = rc.veh->GetPosition();
            out << Format(": at (%.0f, %.0f), %.0f km/h, %.0f m from its goal", p.x, p.y,
                rc.veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * MPS_TO_KMH, (p.To2D() - CVector2D(s.cars[i].destX, s.cars[i].destY)).Magnitude());
        }
        out << "\n";
    }
    out.flush();
    suiteCsv << Format("%s;%d;%s;%d;%d;%d;%d;%.1f;%d;%d\n", s.key, sc.rep + 1, pass ? "pass" : "fail", collisions, sc.closeCalls,
        arrived, cars, clear, laneChanges, hardBrakes);
    suiteCsv.flush();
    ScTotals& t = scTotals[si];
    t.runs++;
    t.passed += pass;
    t.collisions += collisions;
    t.closeCalls += sc.closeCalls;
    t.laneChanges += laneChanges;
    t.hardBrakes += hardBrakes;
    t.cars += cars;
    t.arrived += arrived;
    t.clearSum += clear;
}

static void WriteSuiteSummary() {
    out << "\n===== SCENARIOS =====\n";
    out << "scenario     | pass | collisions | close calls | through | time to clear | lane changes/car | hard brakes\n";
    int runs = 0, passed = 0, collisions = 0;
    for (int si : suiteList) {
        const ScTotals& t = scTotals[si];
        if (!t.runs) continue;
        out << Format("SUITE %-12s %d/%d | %d | %d | %d/%d | %.1f s | %.2f | %d   (%s)\n", scenarios[si].key, t.passed, t.runs, t.collisions,
            t.closeCalls, t.arrived, t.cars, t.clearSum / t.runs, t.laneChanges / (float)std::max(t.cars, 1), t.hardBrakes, scenarios[si].name);
        runs += t.runs;
        passed += t.passed;
        collisions += t.collisions;
    }
    out << Format("SUITE total: %d/%d runs passed, %d collisions\n", passed, runs, collisions);
    out << "hard brakes by limiter:";
    for (const auto& [why, n] : hardBrakeWhy) out << Format(" %s %d;", why.c_str(), n);
    out << "\n";
    out.flush();
}

// The suite, every frame (instead of the trip). true: finished
static bool UpdateSuite(CPlayerPed* player, unsigned int now) {
    Command<COMMAND_SET_CAR_DENSITY_MULTIPLIER>(0.0f);
    CCarCtrl::MaxNumberOfCarsInUse = 0;
    cfgAmbientSpawn = false;
    Command<COMMAND_SET_TIME_OF_DAY>(13, 0);
    switch (sc.phase) {
    case ScState::NEXT: {
        WdStage("suite: next");
        if (sc.listPos >= 0 && ++sc.rep < suiteRepeats) {} // the same scenario again
        else { sc.listPos++; sc.rep = 0; }
        if (sc.listPos >= (int)suiteList.size()) return true;
        const Scenario& s = scenarios[suiteList[sc.listPos]];
        if (sc.listPos == 0 && sc.rep == 0) {
            suiteCsv.open(shotDir + "scenarios.csv", std::ios::trunc);
            suiteCsv << "scenario;run;result;collisions;close_calls;through;cars;clear_s;lane_changes;hard_brakes\n";
        }
        // The player over the place, held in the air (the map and the roads load around them), the camera looking at it
        const float z = 2260.0f;
        if (player->m_pVehicle) Command<COMMAND_WARP_CHAR_FROM_CAR_TO_COORD>(PlayerHandle(), s.cx, s.cy, z + 35.0f);
        else Command<COMMAND_SET_CHAR_COORDINATES>(PlayerHandle(), s.cx, s.cy, z + 35.0f);
        Command<COMMAND_FREEZE_CHAR_POSITION>(PlayerHandle(), 1);
        Command<COMMAND_SET_PLAYER_CONTROL>(0, 0);
        Command<COMMAND_SET_FIXED_CAMERA_POSITION>(s.cx, s.cy - 95.0f, z + 75.0f, 0.0f, 0.0f, 0.0f);
        Command<COMMAND_POINT_CAMERA_AT_POINT>(s.cx, s.cy, z, 2);
        Command<COMMAND_LOAD_SCENE>(s.cx, s.cy, z);
        // only this run's models, let go at its end (not all 18 held as the script's for the whole suite)
        for (int i = 0; i < s.numCars; i++) Command<COMMAND_REQUEST_MODEL>(scModels[(i * 7 + sc.rep * 3) % (int)std::size(scModels)]);
        Command<COMMAND_REQUEST_MODEL>(7);
        sc.seed = 1000u * (suiteList[sc.listPos] + 1) + sc.rep;
        for (ScRunCar& rc : sc.cars) rc = ScRunCar();
        out << Format("\n--- Scenario %s (%s), run %d/%d at %.2f min\n", s.key, s.name, sc.rep + 1, suiteRepeats, Minutes());
        out.flush();
        suiteLabel = Format("%s  run %d/%d", s.key, sc.rep + 1, suiteRepeats);
        sc.phase = ScState::LOAD;
        sc.phaseAt = now;
        return false;
    }
    case ScState::LOAD: {
        const Scenario& s = scenarios[suiteList[sc.listPos]];
        ScClear(s);
        if (now - sc.phaseAt < 2500) return false;
        Command<COMMAND_LOAD_ALL_MODELS_NOW>();
        sc.phase = ScState::RUN;
        sc.runStart = now;
        sc.camLook = CVector(s.cx, s.cy, 2260.0f);
        sc.camDir = CVector(0.0f, 1.0f, 0.0f);
        sc.camBack = 55.0f;
        sc.playerMovedAt = now;
        sc.collisionsAtStart = collisionCount;
        sc.closeCalls = 0;
        sc.close.clear();
        return false;
    }
    case ScState::RUN: {
        WdStage("suite: run");
        const Scenario& s = scenarios[suiteList[sc.listPos]];
        const float t = (now - sc.runStart) / 1000.0f;
        if (now - sc.phaseAt > 2000) { sc.phaseAt = now; ScClear(s); }
        bool allDone = true;
        for (int i = 0; i < s.numCars; i++) {
            ScRunCar& rc = sc.cars[i];
            const ScCar& c = s.cars[i];
            if (!rc.spawned) {
                if (t >= c.delay) ScSpawn(rc, c, i);
                if (!rc.spawned || !c.parked) allDone = false;
                continue;
            }
            if (rc.failed || (rc.arrived && !c.parked)) continue;
            if (c.parked) continue;
            if (!rc.veh || CPools::GetVehicle(rc.handle) != rc.veh || rc.veh->m_nStatus == STATUS_WRECKED) {
                rc.failed = true;
                out << Format("    car %d lost (removed or wrecked)\n", i);
                continue;
            }
            allDone = false;
            rc.veh->m_fHealth = 1000.0f;
            ExtendedData& x = vehExData.Get(rc.veh);
            if (x.laneState != LANE_KEEP && x.changeStart != rc.lastChangeStart) { rc.lastChangeStart = x.changeStart; rc.laneChanges++; }
            // Hard brake: losing 6+ m/s2 over 0.3 s
            const float speed = rc.veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
            if (now - rc.lastSpeedAt >= 300) {
                const float decel = (rc.lastSpeed - speed) / ((now - rc.lastSpeedAt) / 1000.0f);
                if (decel > 6.0f && now - rc.lastHardBrake > 1500) { rc.hardBrakes++; rc.lastHardBrake = now; LogHardBrake(rc.veh, x, decel, rc.lastSpeed); }
                rc.lastSpeed = speed;
                rc.lastSpeedAt = now;
            }
            if ((rc.veh->GetPosition().To2D() - CVector2D(c.destX, c.destY)).Magnitude() < 20.0f) {
                rc.arrived = true;
                rc.arriveTime = t;
                ScRemove(rc);
            }
        }
        // The camera follows them: the middle of the cars still on their way, from behind and above along their way, eased
        // (a fixed camera lost them: on the freeway they drive a kilometre). The player, held in the air, goes along over
        // them every second: the map and its collision load around the player
        {
            CVector sum(0.0f, 0.0f, 0.0f), dir(0.0f, 0.0f, 0.0f);
            int n = 0;
            for (int i = 0; i < s.numCars; i++) {
                const ScRunCar& rc = sc.cars[i];
                if (s.cars[i].parked || !rc.veh || CPools::GetVehicle(rc.handle) != rc.veh) continue;
                sum += rc.veh->GetPosition();
                dir += rc.veh->m_vecMoveSpeed.Magnitude() > 0.05f ? rc.veh->m_vecMoveSpeed * (1.0f / rc.veh->m_vecMoveSpeed.Magnitude())
                                                                  : rc.veh->GetForward();
                n++;
            }
            if (n > 0) {
                const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
                const CVector mid = sum * (1.0f / n);
                // far enough to have most of them in view (a busy scenario spreads over a kilometre)
                float spread = 0.0f;
                for (int i = 0; i < s.numCars; i++) {
                    const ScRunCar& rc = sc.cars[i];
                    if (s.cars[i].parked || !rc.veh || CPools::GetVehicle(rc.handle) != rc.veh) continue;
                    spread = std::max(spread, (rc.veh->GetPosition() - mid).Magnitude2D());
                }
                const float back = std::clamp(spread * 0.7f, 55.0f, 260.0f);
                sc.camBack += (back - sc.camBack) * std::min(0.5f * dt, 1.0f);
                sc.camLook += (mid - sc.camLook) * std::min(1.5f * dt, 1.0f);
                dir.z = 0.0f;
                if (dir.Magnitude() > 0.1f) {
                    dir.Normalize();
                    sc.camDir += (dir - sc.camDir) * std::min(0.8f * dt, 1.0f);
                    sc.camDir.z = 0.0f;
                    sc.camDir.Normalize();
                }
                const CVector cam = sc.camLook - sc.camDir * sc.camBack + CVector(0.0f, 0.0f, sc.camBack * 0.75f);
                Command<COMMAND_SET_FIXED_CAMERA_POSITION>(cam.x, cam.y, cam.z, 0.0f, 0.0f, 0.0f);
                Command<COMMAND_POINT_CAMERA_AT_POINT>(sc.camLook.x, sc.camLook.y, sc.camLook.z, 2);
                if (now - sc.playerMovedAt > 1000) {
                    sc.playerMovedAt = now;
                    Command<COMMAND_SET_CHAR_COORDINATES>(PlayerHandle(), sc.camLook.x, sc.camLook.y, 2260.0f + 35.0f);
                }
            }
        }
        // Close calls: two of them within 0.5 m (not touching), closing at 2+ m/s; once per pair in 3 s
        for (int i = 0; i < s.numCars; i++) {
            CVehicle* a = sc.cars[i].veh;
            if (!a || CPools::GetVehicle(sc.cars[i].handle) != a) continue;
            for (int j = i + 1; j < s.numCars; j++) {
                CVehicle* b = sc.cars[j].veh;
                if (!b || CPools::GetVehicle(sc.cars[j].handle) != b) continue;
                if ((a->GetPosition() - b->GetPosition()).Magnitude2D() > 14.0f) continue;
                if (!BoxesTouch(a, b, 0.5f) || BoxesTouch(a, b, 0.05f)) continue;
                const CVector2D rel = (b->GetPosition() - a->GetPosition()).To2D();
                const CVector2D vrel = (b->m_vecMoveSpeed - a->m_vecMoveSpeed).To2D() * GAME_SPEED_TO_MPS;
                if (-CVector2D::Dot(vrel, rel) / std::max(rel.Magnitude(), 0.1f) < 2.0f) continue;
                auto key = std::make_pair(a, b);
                auto it = sc.close.find(key);
                if (it == sc.close.end() || now - it->second > 3000) sc.closeCalls++;
                sc.close[key] = now;
            }
        }
        if (allDone || t > s.seconds) {
            ScFinishRun(s, suiteList[sc.listPos], t);
            for (ScRunCar& rc : sc.cars) ScRemove(rc);
            sc.phase = ScState::END;
            sc.phaseAt = now;
        }
        return false;
    }
    case ScState::END:
        if (now - sc.phaseAt > 1500) {
            for (int m : scModels) Command<COMMAND_MARK_MODEL_AS_NO_LONGER_NEEDED>(m);
            Command<COMMAND_MARK_MODEL_AS_NO_LONGER_NEEDED>(7);
            sc.phase = ScState::NEXT;
        }
        return false;
    }
    return false;
}
