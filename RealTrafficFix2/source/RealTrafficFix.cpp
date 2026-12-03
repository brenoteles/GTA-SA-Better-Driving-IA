/*
    Real Traffic Fix (by Junior_Djjr / MixMods)
    https://www.mixmods.com.br/2019/12/Real-Traffic-Fix.html

    Port for the current Plugin-SDK (GTA SA 1.0 US only).

    The mod never touches physics or handling: it only changes what the game's own AI wants to do
    (cruise speed, driving style and lanes). Engine, brakes and tyres are 100% vanilla.
*/
#include "plugin.h"
#include "CAutomobile.h"
#include "CBike.h"
#include "CCamera.h"
#include "CCarCtrl.h"
#include "CCoronas.h"
#include "CFont.h"
#include "CGeneral.h"
#include "CModelInfo.h"
#include "CPathFind.h"
#include "CPools.h"
#include "CSprite.h"
#include "CStreaming.h"
#include "CTimer.h"
#include "CWeather.h"
#include "CWorld.h"
#include "SurfaceInfos_c.h"
#include "CColStore.h"
#include "CIplStore.h"
#include "CGame.h"
#include "CCutsceneMgr.h"
#include "CVehicleModelInfo.h"
#include "extensions/ScriptCommands.h"
#include "GameVersion.h"
#include "extender/VehicleExtender.h"
#include "IniReader/IniReader.h"

#include <algorithm>
#include <iomanip>
#include <cmath>
#include <fstream>
#include <functional>
#include <queue>
#include <sstream>
#include <cstring>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace plugin;

static constexpr const char* MOD_VERSION = "v4.0.0 (Plugin-SDK port)";

// Unit conversions. Game speed is in units per 1/50 s; CAutoPilot cruise speed is game speed * 60
static constexpr float GAME_SPEED_TO_MPS = 50.0f;
static constexpr float MPS_TO_CRUISE = 60.0f / 50.0f;
static constexpr float MPS_TO_KMH = 3.6f;
static constexpr float GRAVITY = 9.81f;
static constexpr float MAGIC = 50.0f / 30.0f;
static constexpr int MAX_LOOKAHEAD_NODES = 80; // the denser road data (densify_paths.py) has ~2x the nodes
static constexpr float MAX_LOOKAHEAD_DIST = 450.0f;
static constexpr float LANE_WIDTH = 5.4f;  // CCarCtrl lane width @ 0x858C50
static constexpr int MAX_RAYS = 10;
static constexpr int MAX_LINE_POINTS = 2 * MAX_LOOKAHEAD_NODES + 2;
static constexpr int MAX_ROUTE_PLANS = 16; // junctions ahead with a chosen exit (the route is read ~400 m ahead)

enum eSpeedLimiter : unsigned char {
    LIMIT_NONE, LIMIT_DESIRED, LIMIT_LEADER, LIMIT_CURVE, LIMIT_JUNCTION, LIMIT_BUMP, LIMIT_BICYCLE, LIMIT_HEADING, LIMIT_LIGHT,
    LIMIT_CREST, LIMIT_CROSS_TRAFFIC, LIMIT_DAMAGE, LIMIT_ROAD, LIMIT_CAR_TOP, LIMIT_BYPASS, LIMIT_YIELD, LIMIT_OVERTAKE,
    NUM_LIMITERS
};
static const char* limiterNames[] = { "-", "desired", "leader", "curve", "junction", "bump", "bicycle", "heading", "light",
    "crest", "cross traffic", "damage", "road", "car top", "bypass", "yield", "overtaking" };

enum eRoadType : unsigned char { ROAD_UNKNOWN, ROAD_DIRT, ROAD_NARROW, ROAD_STREET, ROAD_RURAL, ROAD_AVENUE, ROAD_FAST, ROAD_HIGHWAY };
static const char* roadNames[] = { "?", "dirt", "narrow", "street", "rural", "avenue", "fast road", "highway" };

// Driver profiles. Each driver gets one when the vehicle is created (weights in the ini, biased by vehicle type and driver)
enum eDriverProfile : unsigned char {
    PROFILE_CALM, PROFILE_SAFE, PROFILE_NORMAL, PROFILE_FAST, PROFILE_AGGRESSIVE, PROFILE_FLEEING, PROFILE_MAX_PERFORMANCE,
    PROFILE_WHEELSPIN, PROFILE_ALONE, NUM_PROFILES
};
static const char* profileNames[NUM_PROFILES] = { "calm", "safe", "normal", "fast", "aggressive", "fleeing", "max perf", "wheelspin", "alone" };
static const char* profileSections[NUM_PROFILES] = { "Profile.Calm", "Profile.Safe", "Profile.Normal", "Profile.Fast",
    "Profile.Aggressive", "Profile.Fleeing", "Profile.MaxPerformance", "Profile.Wheelspin", "Profile.Alone" };

struct DriverProfile {
    int chance;                 // relative weight
    float speedMult;            // x the road's speed
    float accel;                // m/s2 the driver accelerates with. >= FULL_THROTTLE_ACCEL: no limit (pedal to the metal)
    float decel;                // m/s2 comfortable braking (curves, lights, car ahead)
    float timeGap;              // s to the vehicle ahead
    float minGap;               // m standing still
    float cornerGrip;           // lateral g in corners (x tyre traction); racing logic: fraction of the learned grip
    float topSpeedUse;          // fraction of the car's top speed it will use
    float overtakeRatio;        // overtakes vehicles slower than this fraction of the speed it wants. 0 = never
    float laneChangeInterval;   // s at least between two lane changes of its own
    float aggression;           // 0..1: yellow lights, how hard it uses the pedals, safety margins of lane changes
    int keepRight;              // 2 = always on the right (left only for the route), 1 = goes back to the right (slow) lanes,
                                // 0 = stays, -1 = prefers the fast lane
    float lightApproach;        // km/h max through a green light
    bool racingLogic;           // route planning, racing line, learned limits
    bool ignoreRoadLimit;       // only curves and the car limit its speed
    bool runRedLights;          // doesn't stop at lights (still slows down for cross traffic)
};
static constexpr float FULL_THROTTLE_ACCEL = 6.0f;
static constexpr float MIN_LANE_CHANGE_SPEED = 8.0f;  // m/s (29 km/h)
static constexpr float MIN_PREPARE_SPEED = 4.0f;      // m/s, changing to the lane the route needs
static constexpr float RED_LIGHT_RUN_SPEED = 35.0f / 3.6f; // m/s, drivers that run red lights, through them
static DriverProfile profiles[NUM_PROFILES] = {
    //  chance speed accel decel gap  min  grip  top   overtake  interval aggr keepR light  racing ignoreRoad redLights
    {   10,   0.85f, 1.2f, 2.0f, 0.78f, 1.5f, 0.36f, 0.78f, 0.65f, 25.0f, 0.00f,  2, 40.0f, false, false, false }, // calm
    {   25,   0.95f, 1.6f, 2.5f, 0.63f, 1.2f, 0.44f, 0.86f, 0.80f, 15.0f, 0.25f,  2, 45.0f, false, false, false }, // safe
    {   35,   1.00f, 2.0f, 3.0f, 0.53f, 1.0f, 0.52f, 0.94f, 0.85f, 10.0f, 0.50f,  1, 50.0f, false, false, false }, // normal
    {   15,   1.15f, 2.8f, 3.5f, 0.4f, 0.9f, 0.62f, 0.98f, 0.92f,  8.0f, 0.70f,  1, 60.0f, false, false, false }, // fast
    {   10,   1.30f, 3.5f, 4.5f, 0.3f, 0.8f, 0.72f, 1.00f, 0.97f,  6.0f, 0.95f,  1, 70.0f, false, false, false }, // aggressive
    {    0,   1.70f, 9.0f, 6.0f, 0.3f, 2.0f, 0.88f, 1.00f, 0.98f,  4.0f, 1.00f,  1, 90.0f, true,  false, true  }, // fleeing
    {    0,   1.00f, 9.0f, 7.0f, 0.3f, 3.0f, 0.95f, 1.00f, 0.95f,  6.0f, 0.80f,  1, 75.0f, true,  true,  false }, // max performance
    {    0,   1.25f, 3.5f, 4.0f, 0.3f, 1.0f, 0.62f, 1.00f, 0.95f,  6.0f, 0.85f,  1, 65.0f, false, false, false }, // wheelspin (see ApplyWheelspin)
    {    0,   2.00f, 2.8f, 3.5f, 0.4f, 0.9f, 0.62f, 0.98f, 0.92f,  8.0f, 0.70f,  1, 60.0f, false, false, false }, // alone: fast at 2x the road (tests)
};

// Lane changes of the mod (overtaking, keeping right)
enum eLaneState : unsigned char { LANE_KEEP, LANE_SIGNAL_OVERTAKE, LANE_OVERTAKING, LANE_SIGNAL_MOVE, LANE_CHANGING };
static const char* laneStateNames[] = { "", "signal (overtake)", "OVERTAKING", "signal", "CHANGING LANE" };

// CAutoPilot::m_nTempAction values handled by CCarCtrl::SteerAICarWithPhysics (jump table @ 0x438310)
static constexpr char TEMPACT_REVERSE_LEFT = 13;  // reverse with full left lock, gas -0.75
static constexpr char TEMPACT_REVERSE_RIGHT = 14; // reverse with full right lock
static constexpr char TEMPACT_REVERSE = 3;        // straight back (CCarAI after 1 s pressed against a car)

enum eAidFlags : unsigned char { AID_ABS = 1, AID_TC = 2, AID_ESC = 4, AID_COUNTERSTEER = 8, AID_PEDALS = 16, AID_ACCEL = 32 };

enum eLightColor : unsigned char { LIGHT_GREEN, LIGHT_YELLOW, LIGHT_RED, LIGHT_NONE };
static const char* lightNames[] = { "GREEN", "YELLOW", "RED", "-" };

enum eObstacleType : unsigned char {
    OBSTACLE_NONE, OBSTACLE_VEHICLE, OBSTACLE_PED, OBSTACLE_OBJECT, OBSTACLE_BUILDING, OBSTACLE_FORCED
};
static const char* obstacleNames[] = { "free", "vehicle", "ped", "object", "building", "FORCED" };

class ExtendedData {
public:
    bool bInitialized = false;
    bool forceDrive = false;        // driven by the mod although it's a mission vehicle (AutoTest's trip cars: the game never removes those)
    bool bRacer = false;            // profile with the racing logic (route planning, racing line, learned limits)
    eDriverProfile profile = PROFILE_NORMAL;
    float speedVariation = 1.0f;    // this driver's own spread around the profile's speed
    bool bPhysics = false;
    bool bRunGroundStuckFix = true;
    bool bFoundBump = false;
    int framesDelayCountSearchBump = 0;

    // Speed control, all in m/s
    float targetSpeed = 0.0f;
    float desiredSpeed = 0.0f;
    eSpeedLimiter limiter = LIMIT_NONE;

    // Cached sensing (refreshed every few frames)
    eObstacleType obstacle = OBSTACLE_NONE;
    float gap = 0.0f;           // m, front bumper to obstacle
    float leaderSpeed = 0.0f;   // m/s, along our forward
    // Last real vehicle/ped seen ahead: one sensor reading that misses it (ray grazing a bumper) doesn't make it vanish
    CVehicle* leaderVeh = nullptr;      // vehicle seen ahead (check it's still in the pool before using it)
    CVehicle* memLeaderVeh = nullptr;
    CNodeAddress forcedExit;           // the route's exit at the junction being decided (see ForceRouteExit)
    CVehicle* deadlockIgnore = nullptr; // the vehicle it waits for in a circle of waiting cars: not seen for a while
    unsigned int deadlockUntil = 0;
    unsigned char noseReverses = 0;     // nose-to-nose standoffs it backed out of
    unsigned int crashoutUntil = 0;     // crashout: stopped too long, pushing its way out (until then)
    unsigned char crashoutTries = 0;    // pushes in this stop (every other one backs out first)
    unsigned int ignoreLightsUntil = 0; // a light that never turns green (or the game holding it for no reason): ignored
    eObstacleType memObstacle = OBSTACLE_NONE;
    float memGap = 0.0f, memLeaderSpeed = 0.0f;
    unsigned int memTime = 0;
    float curveSpeed = 1000.0f; // m/s, max speed allowed now because of curves/junctions ahead
    float curveDist = 0.0f;     // m, distance to the limiting point
    bool curveIsJunction = false;
    bool curveIsCrest = false;
    float lightSpeed = 1000.0f; // m/s, max speed allowed now because of the next traffic light
    float lightDist = 0.0f;     // m, distance to the stop line
    eLightColor lightColor = LIGHT_NONE;
    CVector lightPos;
    float headingSpeed = 1000.0f; // m/s, max speed for the turn the vehicle is doing right now
    bool valid = false;

    // Destination: every driver is going somewhere, chosen when it appears, and its route there is calculated (A* on
    // the game's road graph). The route decides the exit of every junction and the lane to be in before it
    CVector2D destination;
    float destZ = 0.0f;               // the height it was set from: the destination's node on that level (the test town is
                                      // 2 km over the LS airport's roads)
    CNodeAddress destNode;
    bool hasDestination = false;
    bool fixedDestination = false;    // given from outside (AutoTest): kept until it gets there, even far beyond the loaded roads
    float goalRadius = 0.0f;          // > 0: any node this close to the destination is the end of the route (a waypoint)
    bool goalFreeway = false;         // ...and it must be a freeway node
    unsigned int destinationTime = 0;
    std::vector<CNodeAddress> route;  // from the node it came from to the destination (or as close as the loaded roads go)
    std::vector<CNodeAddress> oldRoute; // what was left of the route when it went off it (to get back onto it)
    int routePos = 0;                 // index of the current node in the route
    bool routeComplete = false;       // the route reaches the destination
    unsigned int routeTime = 0;       // when it was calculated

    // Route planning: exit chosen for each junction ahead
    struct RoutePlan { CNodeAddress junction, from, exit; };
    RoutePlan plans[MAX_ROUTE_PLANS];
    int planCount = 0;

    // Racing line: taut string inside our own lanes
    CVector line[MAX_LINE_POINTS];
    int lineCount = 0;
    float lineCurveSpeed = 1000.0f;
    float lineCurveDist = 0.0f;
    bool inCorridor = false;
    float lineBlend = 0.0f;       // 0 = game steering, 1 = racing line steering

    // Adaptive limits / driver aids
    float prevSpeed = 0.0f;
    CVector2D prevVel;
    unsigned int prevSampleFrame = 0;
    float filtLat = 0.0f;   // m/s2, smoothed
    float filtLong = 0.0f;  // m/s2, smoothed
    float filtYawRate = 0.0f; // rad/s, smoothed (heading limiter)
    float prevSteerSample = 0.0f; // steering of the last turn sample (the turn model learns only on steady steering)
    float prevYawSample = 0.0f;
    unsigned int steadySince = 0;   // steering and yaw rate steady since (ms)
    float lastSteerOut = 0.0f;      // the steering given last frame (rate limit)
    unsigned int lastSteerFrame = 0;
    unsigned int lastImpactMs = 0;  // last frame something damaged it (a real hit, not the body touching the ground)
    unsigned int laneKeepFrame = 0;
    float lkLaneF = 0.0f;           // lane controller: the lane it steers to (eased towards the game's lane)
    float lkWeight = 0.0f;          // its share of the steering (eased in and out, never a jump)
    float lkLastSteer = 0.0f;
    int weaveSign = 0;              // weaving measurement: the side of the last clear yaw, and when it last reversed
    unsigned int weaveFlips[3] = {};
    unsigned int weaveSeen = 0;
    int lkMode = 0;                 // lane controller: 0 off, 1 keeping, 2 changing
    float lkRoadCurv = 0.0f;        // the road's curvature over the next ~0.5 s (lane controller's line), 1/m
    unsigned int lkCurvFrame = 0;
    bool lkUndersteer = false;      // wheel at full lock and turning well under what the road asks
    int ghostIdx = -1;              // the player's line (ghost): nearest point, on it, the speed it allows
    bool onGhost = false;
    float ghostSpeed = 1000.0f;
    float lkGain = 1.0f;            // lane controller: the yaw the car really makes over what its turn model says
    float nnLook = 0.0f, nnPedal = 0.0f; // the proving ground's driver (NeuralDriver.h): its net's look-ahead and pedal outputs
    unsigned int nnFrame = 0;
    float absScale = 1.0f;          // AI ABS: eased off while a wheel still locks
    float lkPrevYaw = 0.0f, lkPrevSteer = 0.0f;
    unsigned int lkSteadySince = 0;
    float tcCut = 0.0f;       // traction control: share of the gas taken away (0..0.8)
    unsigned char aidFlags = 0;   // eAidFlags

    // Acceleration limit of the profile (pedal control)
    float accelLimit = 0.0f;      // m/s2, 0 = no limit
    float closeUpTarget = -1.0f;  // m/s, creeping up to a stopped vehicle in a queue (< 0: not)
    float measAccel = 0.0f;       // m/s2 along the forward, smoothed
    float jerkAccel = 0.0f;       // acceleration allowed now, growing at the jerk limit (openpilot D)
    bool queueStopped = false;    // stopped in a queue: waits for the one ahead to really go (openpilot E)
    bool lastSearchFailed = false; // the last route search didn't reach the destination
    unsigned int leaderMovingSince = 0;
    // The leader's acceleration (openpilot radard): its speed along ours, differentiated and smoothed
    CVehicle* accLeader = nullptr;
    float accLeaderSpeed = 0.0f, leaderAccel = 0.0f;
    unsigned int accLeaderTime = 0;
    unsigned char fcwTicks = 0;
    float prevFwdSpeed = 0.0f;
    unsigned int prevFwdFrame = 0;
    float gasTrim = 0.0f;         // gas above the cruise gas that gives accelLimit
    float speedTrim = 0.0f;       // speed control: gas the cruise estimate is off by (integral term)
    float pedalGas = 0.0f;        // speed control: last gas given (moved gradually)
    bool pedalBraking = false;    // speed control: braking for being too fast (hysteresis)
    signed char pedalSide = 0;    // speed control: last pedal really pressed (1 gas, -1 brake), to count switches
    bool accelLimiting = false;   // the limiter was running last frame

    // Personality: 0 = calm, 1 = very aggressive
    // Waiting, and getting around a vehicle that blocks the lane (crashed, broken down, abandoned)
    unsigned char waitState = 0;        // 0 not waiting, 1 red light/cross traffic, 2 queued behind a vehicle
    float queuedTime = 0.0f;            // s queued behind a stopped vehicle
    float stillTime = 0.0f;             // s stopped
    unsigned int lastProcessed = 0;     // last frame this mod drove it
    unsigned int bypassUntil = 0;       // != 0: getting around 'bypassBlocker' with the bike logic (driving style 6)
    unsigned int noBypassUntil = 0;     // gave up a bypass (rubbing against someone): not again before this
    CVehicle* bypassBlocker = nullptr;
    unsigned char savedStyle = 0;

    float aggression = 0.5f;      // 0 = calm, 1 = very aggressive (from the profile)
    bool runsRedLights = false;

    // Grip/speed modifiers this frame
    float surfaceFactor = 1.0f;   // surface + rain
    float damageFactor = 1.0f;    // < 1 when damaged/burst tyre
    float groundGrip = 1.0f;      // surface only (no rain), smoothed: < 1 off tarmac

    // Road being driven on (refreshed with the sensors)
    bool bRoadChecked = false;
    eRoadType roadType = ROAD_UNKNOWN;
    float roadLimit = 1000.0f;    // m/s, speed this road allows for this vehicle/driver
    float carTopSpeed = 1000.0f;  // m/s, speed this vehicle can keep

    // Pedals of the last FollowPath call: what the game asked and what was applied after the mod (AutoTest telemetry)
    float dbgGameGas = 0.0f, dbgGameBrake = 0.0f, dbgGas = 0.0f, dbgBrake = 0.0f;
    unsigned int dbgPedalTime = 0;

    // Cross traffic at the junction ahead
    float crossSpeed = 1000.0f;
    float crossDist = 0.0f;
    CVector crossPos;

    // Lane changes: overtaking and keeping right
    eLaneState laneState = LANE_KEEP;
    int pendingLane = -1;             // lane it's signalling to go to
    unsigned char pendingAction = 0;  // laneAction of the pending move
    unsigned int signalUntil = 0;     // earliest moment to change (the indicator has been on long enough)
    unsigned int signalStart = 0;
    // Lane change in progress (LANE_CHANGING): the mod steers it smoothly from where it was to the target lane
    int changeTarget = -1, changeOrigin = -1;
    float changeFromF = 0.0f;         // lane position (in lanes) when it started
    unsigned int changeStart = 0;
    float changeDuration = 4.0f;      // s
    bool spawnChecked = false;        // MatchSpawnSpeed done
    float speedCap = 0.0f;            // m/s, > 0: never faster (AutoTest's road scan)
    unsigned int lastPassRequest = 0; // asked the one ahead for the way
    unsigned int newLinkTime = 0;     // when it went onto the current road segment
    CVehicle* passRequester = nullptr; // the faster one behind that asked us for the way
    unsigned int lastPassRefusal = 0;
    unsigned int laneMismatchSince = 0;
    unsigned int bikeHoldUntil = 0;   // bike weaving towards a vehicle beside it: held parallel to the road until then
    CVector2D bikeRoadDir;
    eLaneState changeAfter = LANE_KEEP;
    float blockedTime = 0.0f;         // s behind a vehicle slower than it wants
    unsigned int overtakePrepUntil = 0; // held up with a lane to pass in: closes up on the one ahead (slipstream, momentum)
    unsigned int lastBoardDenied = 0;
    unsigned int lastLaneTick = 0;
    // Side sensors (debug)
    CVector sideRayA[3], sideRayB[3];
    CRGBA sideRayColor[3];
    int numSideRays = 0;
    unsigned int sideRayTime = 0;
    int returnLane = -1;              // lane to go back to after passing
    CVehicle* overtakeTarget = nullptr;
    unsigned int overtakeStart = 0;
    unsigned int lastLaneChange = 0;
    bool trafficAround = false;       // any vehicle beside/close: racing line off
    unsigned char laneAction = 0;     // debug: 1 = overtaking, 2 = back to the right, 3 = to the fast lane
    // Lane change measurement: when it really got there, the widest angle to the road and the most sideways g
    bool changeArrived = false;
    unsigned int changeArriveMs = 0;
    float changePeakAngle = 0.0f, changePeakLat = 0.0f;
    int lanesHere = 0;
    float distToJunctionAhead = 1000.0f; // m along the road (for rural roads)
    // Lane needed for the next turn/exit of the route: -1 = leftmost lane, 1 = rightmost, 0 = any
    int requiredSide = 0;
    float requiredDist = 1000.0f;     // m to the junction where it's needed
    int turnSide = 0;                 // the next planned turn (> 30 degrees): -1 left, 1 right
    float turnDist = 1000.0f;
    float turnAngle = 0.0f;           // rad, of that turn
    CVector2D turnExitDir;            // direction of the road it turns into
    bool handbrakeCapable = false;    // fast and aggressive drivers of ordinary cars: handbrake turns
    unsigned int handbrakeUntil = 0;  // handbrake turn in progress until then
    unsigned int handbrakeLast = 0;
    unsigned int turnGuardTime = 0;   // last time the turn side guard acted
    unsigned int boxWaitTime = 0;     // last time it waited before a junction blocked beyond it
    unsigned int firstComeWaitTime = 0; // last time it waited its turn at a junction without lights
    unsigned int lowBrakeTime = 0;    // last time the low-speed brake acted
    int dropLanes = 0;                // the road ahead loses lanes: lanes left, and where
    float dropDist = 1000.0f;
    UInt16 lastNextLink = 0xFFFF;     // to see when it starts a new road segment
    // Turn signals: -1 left, 1 right
    int indicator = 0;
    unsigned int indicatorUntil = 0;
    // Letting a vehicle that signals into our lane in (cooperative drivers)
    CVehicle* yieldTo = nullptr;
    float yieldGap = 1000.0f, yieldSpeed = 0.0f;
    unsigned int yieldTime = 0;

    // Crash recovery
    float stuckTime = 0.0f;
    float flippedTime = 0.0f;
    int recoveries = 0;
    unsigned int lastRecoveryTime = 0;

    // Debug
    CVector rayA[MAX_RAYS], rayB[MAX_RAYS];
    CRGBA rayColor[MAX_RAYS];
    int numRays = 0;
    CVector path[MAX_LOOKAHEAD_NODES + 1];
    int pathCount = 0;
    // Car path link of each segment path[i] -> path[i+1] of the route ahead: lanes are measured from it
    CVector2D pathLinkPos[MAX_LOOKAHEAD_NODES];
    float pathLaneOffset[MAX_LOOKAHEAD_NODES];
    bool pathLinkOk[MAX_LOOKAHEAD_NODES];
    CCarPathLink* pathLink[MAX_LOOKAHEAD_NODES];
    CVector2D pathLinkDir[MAX_LOOKAHEAD_NODES];      // the link's own direction, along the travel (lanes are across it)
    unsigned char pathLanes[MAX_LOOKAHEAD_NODES];    // lanes in the travel direction
    // The links it came along (the last 6 seen on its path): the game moves on to the next node before the car gets
    // there, two at a time near junctions, and the lane line started past the car (going into a U-turn: on its way back)
    struct SeenLink { CVector2D start, end, pos, dir; float laneOffset; unsigned char lanes; };
    SeenLink seenLinks[6];
    int seenCount = 0, seenHead = 0;
    int limitingNode = -1;

    // Brain.h (the traffic AI redone): its plan, published for the others
    bool brainOn = false;             // driven by the brain this frame
    unsigned int brainFrame = 0;
    float brainAccel = 0.0f;          // m/s2 it plans now
    int brainLane = -1;               // the lane it keeps (0 = leftmost of its direction)
    unsigned int brainSince = 0, brainLaneOffSince = 0, brainLaneTick = 0, brainLeftAt = 0, brainOffUntil = 0;
    int brainLeftLane = -1;           // the lane it last left (not back into it for a while)
    bool brainMustStop = false;       // a red light (or a yellow it stops for) ahead
    bool brainLineOk = false;         // its intent is the road's lane (else straight on, the game steering)
    float brainNudge = 0.0f;          // m right of the lane centre, away from a car too close beside
    CVector2D intent[48];             // the path it will drive, every 3 m from where it is
    int intentN = 0;
    float pedalI = 0.0f;              // pedal integral (m/s2 of error)
    float aFull = 4.0f;               // m/s2 at full gas (learned while driving)

    ExtendedData(CVehicle*) {}
};
static VehicleExtendedData<ExtendedData> vehExData;

////////////////////////
static bool cfgTestMode = true;
static int cfgDebugLevel = 1;   // 1 = compact (one line per vehicle, details for the one closest to the camera), 2 = everything
static int cfgDebugToggleKey = VK_F9;
static float cfgDebugDistance = 40.0f;
static bool cfgOnlyInNormal = false;
static bool cfgFixGroundStuck = true;
static int cfgGroundStuckAttempts = 6;
static bool cfgUseBikeLogicOnCars = false;
static bool cfgUseBikeLogicOnBicycles = true;
static bool cfgBicyclesDontStopForRed = false;
static bool cfgNoBicycleHorns = true;
static bool cfgCheckObjects = false;
static bool cfgSlowVehiclesSlowLane = true;
static bool cfgAvoidVehiclesChangingLane = true;
static float cfgTurningSpeedDecrease = 15.0f;
static float cfgCruiseMinSpeed = 3.0f;
static float cfgCruiseMaxSpeed = 30.0f; // only without RoadSpeedLimits
static float cfgFrontMultDist = 50.0f;
static float cfgSidesSpeedOffsetDiv = 70.0f;
static float cfgCheckGroundHeight = 0.5f;
static float cfgFinalGroundHeight = 0.5f;
static float cfgHeightDiffLimit = 3.0f;
static float cfgBicycleSpeedMult = 0.5f;
static float cfgBicycleCruiseMaxSpeed = 10.0f;
static int cfgHornsThreshold = 100;
static int cfgBumpModelStart = 0;
static int cfgBumpModelEnd = 0;
static int cfgSearchBumpFramesDelay = 30;
static float cfgBumpSearchRadius = 6.0f;
static float cfgBumpSearchDistMult = 0.3f;
static float cfgBumpSpeedDiv = 1.5f;
// Game AI replacement
static bool cfgReplaceGameCurveBraking = true;
static bool cfgHeadingLimiter = true;
// Traffic lights
static bool cfgTrafficLightDetection = true;
static float cfgLightStopMargin = 1.5f;          // m
static float cfgHeadingGripMargin = 1.35f;       // heading limiter grip = curve grip x this
// Ambient traffic: cars created on the roads all around the player, out of sight (behind, beside, in the side streets),
// not only in front of the camera at the end of the draw distance like the game does
static bool cfgAmbientSpawn = true;
static float cfgAmbientMinDist = 80.0f;      // m from the player
static float cfgAmbientMaxDist = 220.0f;
static int cfgAmbientInterval = 100;         // ms between two
static float cfgAmbientFill = 1.0f;          // (old: share of the game's random car limit, unused)
static int cfgAmbientTarget = 70;            // cars with a driver within 250 m of the player (at most)
static float cfgAmbientLaneSpacing = 45.0f;  // m of lane per car: the target is also what the roads within 250 m hold
static int ambientNear = 0, ambientCapacity = 0;
static bool cfgHandbrakeTurns = true;            // fast/aggressive drivers use the handbrake in tight turns
static float cfgHandbrakeEntryBoost = 1.0f;     // x the speed into tight junction turns for them
static float cfgJunctionGripFactor = 0.75f;      // x the curve grip in junction turns
static bool cfgV2VOvertakes = true;              // overtakes planned with every car's position/speed/intent
static bool cfgTurnSideGuard = true;             // turning: watch the outside of the turn for vehicles there
static int turnGuardCount = 0, boxWaitCount = 0, firstComeWaitCount = 0, lowSpeedBrakeCount = 0, bypassScrapeCount = 0;
// From openpilot: the leader's acceleration (radard's aLeadK, extrapolated with aLeadTau) in the following and a forward
// collision warning; the acceleration ceiling falling with speed (A_CRUISE_MAX)
static bool cfgLeadAccel = true;
static bool cfgAccelBySpeed = true;
static int fcwCount = 0, boxWaitRouteCount = 0;
static int bypassLaneCount = 0, brokenRemovedCount = 0, deadlockBreakCount = 0, noOncomingBypassCount = 0, brokenLightCount = 0;
// Crashout: a driver stopped too long (a jam that never clears, wedged after a crash) goes for it, hitting what's in the way
static bool cfgCrashout = true;
static float cfgCrashoutTime = 15.0f;       // s stopped behind something / for no reason
static float cfgCrashoutLightTime = 50.0f;  // s stopped at a red light (longer than any actuated red)
static float cfgCrashoutQueueTime = 40.0f;  // s queued behind another waiting car (the one at the head goes first)
static int crashoutCount = 0;
static int otherLaneHitCount = 0; // sensor hits on a car in another lane, not taken as the one ahead
// Route leader (like CARLA's traffic manager: other vehicles judged along the route we'll drive, not by where a ray
// happens to hit): 0 off, 1 the rays decide and the route's verdict is only logged, 2 the route decides for vehicles
// following the roads (the rays still decide for buildings, peds, objects and cars off the road network)
static int cfgRouteLeader = 2;
enum eRouteVerdict { ROUTE_UNKNOWN, ROUTE_IN_LANE, ROUTE_OTHER_LANE };
static int routeAgreeCount = 0, routeUnknownCount = 0, routeOtherLaneRaysWouldBrake = 0, routeInLaneRaysWouldIgnore = 0, routeLogged = 0;
// Why the route couldn't judge: no route ahead, the other off the road network, us off our route, it not on our route's
// links, it behind us, it across the road
static int routeUnknownWhy[6] = {};
static bool cfgJunctionFirstCome = true;          // junctions without lights: first come, first served
// One list for all junctions: a big intersection is several junction nodes close together (each way across it has its
// own), the claims of all of them within 30 m count together
struct JunctionClaim { CVehicle* veh; unsigned int arrival, lastSeen, stillSince; CVector2D dir; CVector2D pos; };
static std::vector<JunctionClaim> junctionClaims;
static float cfgPassRequestMinDiff = 20.0f;      // km/h: asks the one ahead for the way only wanting this much more
static float cfgCurveUseMin = 0.55f, cfgCurveUseMax = 0.85f;          // share of the car's real grip in curves (calm..aggressive)
static float cfgCurveBrakeUseMin = 0.45f, cfgCurveBrakeUseMax = 0.65f; // share of its real braking before curves/lights
static float cfgBikeGapExtra = 1.5f;             // m, extra stop gap behind motorbikes and bicycles
// Sensors
static float cfgSensorHeight = 0.8f;   // m above the ground for the terrain-following center line
static float cfgWallNormalZ = 0.6f;    // hits on surfaces facing up more than this are ground/ramps, not walls
// Racer intelligence
static bool cfgRoutePlanning = true;
static bool cfgRacingLine = true;
static float cfgRacingLineMargin = 0.8f;   // m kept from the lane edges (besides half the vehicle width)
static bool cfgAdaptiveLimits = true;
// Proving ground results (ProvingGround.h, tools/proving.py on the proving grid):
// - below the grip GTA's tyres don't slip at all: a car turns at exactly v tan(steer) / L with no lag, so the wheel for a
//   line's curvature is known and only the error needs feeding back (kinematic steering)
// - no ABS: a wheel braked past its adhesion locks at once and loses its sideways grip (the Infernus ran wide in every
//   braked turn from ~70% pedal)
// - the AI's grip: 10 x adhesive x tractionMult m/s2 from the formula, but the front axle saturates first; racing lines
//   were followed within ~0.2-0.5 m at 42% of it (zig-zag, slalom, Z turns, chicanes, a hairpin after 385 km/h)
static bool cfgKinematicSteer = true;
static bool cfgNeuralDriver = true;      // the proving ground's best driver steers the lanes (NeuralDriver.h)
static bool cfgAmbientSpawnAhead = true; // ambient cars mostly ahead of a moving player
static float cfgSteerBandwidth = 1.5f;   // rad/s: the error comes back like a critically damped spring at every speed
static bool cfgAiAbs = true;
static float cfgRacerGripShare = 0.42f;  // racing drivers' curve speeds: this share of the formula's AI grip
static float cfgLearnedDecelUse = 0.85f;
// Driver aids
static bool cfgABS = true;
static bool cfgTractionControl = true;
static bool cfgStabilityControl = true;
static bool cfgCounterSteer = true;
// Driving model
static bool cfgPedalControl = true;
// openpilot D: the acceleration builds up at a limited rate (jerk), so from braking to full gas isn't instant (the
// accordion effect when the one ahead moves away). E: stopped in a queue it goes only when the one ahead has been moving
// for 0.25 s and the gap opened 1 m (it lurched forward when the one ahead moved half a metre and stopped)
static bool cfgJerkLimit = true;
static bool cfgStopAndGo = true;
static int jerkLimitedFrames = 0, queueHolds = 0;
static bool cfgFrictionCircle = true;
static bool cfgSlopeAware = true;
static float cfgCrestFactor = 0.85f;
static bool cfgSurfaceGrip = true;
static float cfgRainGripLoss = 0.3f;
static bool cfgDamageAware = true;
// Traffic
static bool cfgProfiles = true;            // 0 = every driver is "normal"
static float cfgPersonalitySpread = 1.0f;  // variation between drivers of the same profile (0..1)
static bool cfgJunctionProtection = true;
static bool cfgCrashRecovery = true;
static float cfgStuckTime = 3.0f;      // s trying to move without moving before reversing
static float cfgFlipResetTime = 4.0f;  // s upside down before being put back on the road (only off screen)
// Performance
static int cfgSensorInterval = 2;
static int cfgSensorIntervalFar = 5;
static float cfgSensorFarDistance = 60.0f;
// Curves
static bool cfgCurveLookahead = true;
static float cfgMaxLookaheadDist = 150.0f;
// Profiles with the racing logic (fleeing, max performance)
static float cfgRacerMaxSpeed = 320.0f; // km/h
static float cfgRacerJunctionSpeed = 80.0f; // km/h
// A junction ahead it has no plan for (off its route): not faster than its sharpest exit allows, nor slower than this.
// Without it a fast driver came into an unplanned turn at 108 km/h and hit the queue round the corner
static float cfgUnplannedJunctionSpeed = 45.0f; // km/h
static float cfgRacerSideRayLength = 12.0f;
static int cfgRacerDrivingStyle = DRIVINGSTYLE_SLOW_DOWN_FOR_CARS; // cars: no weaving, overtaking is done by changing lanes
static int cfgRacerBikeDrivingStyle = 5;                           // bikes: DRIVINGSTYLE_AVOID_CARS_OBEY_LIGHTS (weave through traffic)
static bool cfgOvertaking = true;
static float cfgOvertakeRearTime = 3.5f;    // s a faster vehicle coming from behind in the target lane needs to reach us
// Lane changes judged from the vehicle list too (like CARLA's traffic manager), not only the 3 side rays: any body in the
// strip we move into, cars straddling two lanes counted in both, and how hard the one behind would have to brake
static bool cfgListLaneChange = true;
static float cfgLaneChangeMaxBackDecel = 2.0f; // m/s2 the car behind in the target lane may need to brake for us
static int sideListOnlyCount = 0, straddleCount = 0, backDecelRefusedCount = 0;
static bool cfgKeepRight = true;            // drivers go back to the right lanes when they're free (by profile)
static bool cfgDestinations = true;         // every driver has a destination; junction exits and lanes are chosen for it
static bool cfgTurnSignals = true;          // indicators before lane changes and turns
static bool cfgYieldToSignals = true;       // cooperative drivers make room for a vehicle signalling into their lane
static float cfgLanePrepareTime = 12.0f;    // s before a turn/exit to be in its lane (at least 80 m)
static int cfgDestinationWideRoads = 80;    // % of drivers going somewhere on a road with 2+ lanes
static bool cfgLoadAllPathNodes = true;     // keep the road nodes of the whole map loaded, so routes can be long
static unsigned char allPathAreas[1024];    // "to be streamed" flags the game reads: all areas (see constructor)
static bool cfgLaneDiscipline = true;       // no random lane changes of the game AI: only the mod's (overtaking, keeping right)
static bool cfgLaneBoard = true;            // drivers reserve the road their lane change needs (no two going for the same space)
// Getting around a blocked lane
static bool cfgBypassBlocked = true;
static float cfgBypassWait = 6.0f;     // s queued behind a blocking vehicle before going around it
static float cfgBypassSpeed = 20.0f;   // km/h
static int bypassCount = 0;
// Lane change statistics (AutoTest)
static int overtakeCount = 0, overtakeDoneCount = 0, overtakeAbortCount = 0, keepRightCount = 0;
// Overtakes given up, by why: 0 lane changes stopped (lane drop, junction, disabled), 1 almost stopped or hit something while
// moving over, 2 the side check (someone beside), 3 someone fast coming in that lane, 4 timed out / the slower one sped up
static int overtakeAbortWhy[5] = {};
static int prepareLaneCount = 0, fastLaneCount = 0, signalCancelCount = 0, yieldCount = 0, junctionLaneCount = 0;
static int sideAbortCount = 0, pathLeaderCount = 0, predictedConflictCount = 0, overtakeWaitCount = 0, bikeHoldCount = 0, spawnSpeedMatchCount = 0, laneSyncCount = 0, sunkSpawnFixCount = 0;
static int spawnRemovedCount = 0;
static int handbrakeTurnCount = 0;
// Why a driver asked for the way didn't move over (once per request): no right lane, junction/light close, just changed
// lane, no room on the right, the board said no, busy (signalling/overtaking), in the lane its route needs, can't change lanes
static int passRefusals[8] = {};
static const char* passRefusalNames[8] = { "no lane on the right", "junction/light close", "just changed lane",
    "no room on the right", "lane board said no", "busy (signalling/overtaking)", "keeping the lane its route needs",
    "doesn't change lanes (big vehicle/bike)" };
static int rejoinRouteCount = 0;
static int ambientSpawnCount = 0;
static int buriedSpawnCount = 0; // ambient cars still into the ground after being put on their wheels: deleted
static float cfgRejoinRouteFactor = 0.6f;        // cost of the old route's roads when planning again after leaving it
static std::vector<CVehicle*> spawnRemovals;
// Does asking for the way work? Speed of the one that asked, when it asked / when the way was given, and 8 s later
struct PassMeasure { CVehicle* veh; float startSpeed; unsigned int start; bool given; };
static std::vector<PassMeasure> passMeasures;
static double passGainSum[2] = {}, passStartSum[2] = {}, passEndSum[2] = {};
static int passGainCount[2] = {};  // [0] every request, [1] way given

static void StartPassMeasure(CVehicle* veh, bool given) {
    if (!veh || !CPools::ms_pVehiclePool->IsObjectValid(veh)) return;
    passMeasures.push_back({ veh, veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS, CTimer::m_snTimeInMilliseconds, given });
}

static void UpdatePassMeasures() {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    for (auto it = passMeasures.begin(); it != passMeasures.end();) {
        if (now - it->start < 8000) { ++it; continue; }
        if (CPools::ms_pVehiclePool->IsObjectValid(it->veh)) {
            float end = it->veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
            int g = it->given ? 1 : 0;
            passGainSum[g] += end - it->startSpeed;
            passStartSum[g] += it->startSpeed;
            passEndSum[g] += end;
            passGainCount[g]++;
        }
        it = passMeasures.erase(it);
    }
}
static int passRequestCount = 0, passGivenCount = 0, zipperYieldCount = 0;
static int overtakeEndRoute = 0, overtakeEndTurn = 0, overtakeEndLost = 0, overtakeSkippedForRoute = 0;
// Max speed by road type (km/h) and vehicle capability
static bool cfgRoadSpeedLimits = true;
static float cfgRoadSpeedHighway = 150.0f;
static float cfgRoadSpeedFastRoad = 130.0f;
static float cfgRoadSpeedAvenue = 110.0f;
static float cfgRoadSpeedRural = 120.0f;
static float cfgRoadSpeedStreet = 70.0f;
static float cfgRoadSpeedNarrow = 50.0f;
static float cfgRoadSpeedDirt = 60.0f;
static float cfgRuralJunctionDist = 250.0f; // m without junctions ahead: a 1+1 lane road is a rural road
static float cfgRoadSpeedBigMult = 0.85f;   // buses, trucks and slow vehicles
// Acceleration by road type (x the profile's)
static float cfgAccelHighway = 1.35f, cfgAccelFastRoad = 1.25f, cfgAccelRural = 1.15f, cfgAccelAvenue = 1.1f;
static float cfgAccelNarrow = 0.85f, cfgAccelDirt = 0.9f;
// Overtaking: faster and harder while passing
static float cfgFastRoadCornerGrip = 1.2f;  // x the profile's corner grip on freeways, fast and rural roads
static bool cfgGreenLightFullSpeed = true;  // through a green light at the road's speed (yellow/red still handled)
static bool cfgOvertakeBoost = true;
static float cfgOvertakeSpeedBoost = 50.0f; // km/h above what it wants (at least 40%)
static float cfgFullGapSpeed = 15.0f;       // m/s from which the profile's full time gap is kept
static float cfgMinGapFactor = 0.4f;        // fraction of the time gap left when crawling
static bool cfgCloseUpInQueues = true;      // creep up to the minimum gap behind stopped vehicles (queues at lights)
static bool cfgOvertakeFullThrottle = true; // the car's full acceleration while passing (else the two below)
static float cfgOvertakeAccelMult = 2.0f;   // x the profile's acceleration while passing...
static float cfgOvertakeMinAccel = 4.0f;    // ...and at least this (m/s2). Fast and aggressive drivers: full throttle

static bool playerAutoDrive = false;
////////////////////////

static CPed* playerPed = nullptr;
static int checkBumps = -1; // -1 = not checked yet
static unsigned int frameCounter = 0;

// Watchdog: the game froze twice in tests with nothing in the log. The mod marks what it's doing (stage, vehicle pool
// index); a thread checks every second that frames still come, and after 5 s without one writes where it stopped to
// RealTrafficFix.watchdog.txt (also when the game is just paused: then the stage reads "game")
static volatile const char* wdStage = "start";
static volatile int wdVeh = -1;
static volatile unsigned int wdBeat = 0;
static std::string wdPath;
static inline void WdStage(const char* stage, int veh = -1) { wdStage = stage; wdVeh = veh; }
static DWORD WINAPI WatchdogThread(LPVOID) {
    unsigned int last = 0;
    int still = 0;
    for (;;) {
        Sleep(1000);
        const unsigned int beat = wdBeat;
        if (beat != last) { last = beat; still = 0; continue; }
        if (last == 0 || ++still != 5) continue;
        FILE* f = nullptr;
        if (fopen_s(&f, wdPath.c_str(), "a") == 0 && f) {
            SYSTEMTIME t;
            GetLocalTime(&t);
            fprintf(f, "%02d:%02d:%02d no frame for 5 s: stage '%s', vehicle pool index %d, frame %u\n", t.wHour, t.wMinute,
                t.wSecond, const_cast<const char*>(wdStage), static_cast<int>(wdVeh), frameCounter);
            fclose(f);
        }
    }
}
// Crash log: the game closed three times in the scenario tests with nothing in any log (CrashInfo didn't see it either).
// The first fatal exception (access violation, stack overflow, illegal instruction...) is written to
// RealTrafficFix.crash.txt: code, address, module + offset, the mod's stage, the return addresses found on the stack, and a
// minidump (RealTrafficFix.crash.dmp) for a debugger
#include <dbghelp.h>
#pragma comment(lib, "dbghelp.lib")
static std::string crashPath;
static volatile long crashWritten = 0;
static void ModuleOf(DWORD addr, char* name, size_t size, DWORD& offset) {
    HMODULE mod = nullptr;
    name[0] = 0;
    offset = addr;
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
        reinterpret_cast<LPCSTR>(addr), &mod) && mod) {
        char path[MAX_PATH];
        GetModuleFileNameA(mod, path, MAX_PATH);
        const char* base = strrchr(path, '\\');
        strncpy_s(name, size, base ? base + 1 : path, _TRUNCATE);
        offset = addr - reinterpret_cast<DWORD>(mod);
    }
}
static LONG CALLBACK CrashHandler(EXCEPTION_POINTERS* ep) {
    const DWORD code = ep->ExceptionRecord->ExceptionCode;
    // C++ exceptions (the first 10, caught or not: one not caught ends the game through abort() without a word)
    static volatile long cppLogged = 0;
    if (code == 0xE06D7363 && frameCounter > 0 && InterlockedIncrement(&cppLogged) <= 10) { // (once the game runs: skygfx throws some while loading)
        FILE* f = nullptr;
        if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
            char mod[MAX_PATH];
            DWORD off;
            const DWORD at = reinterpret_cast<DWORD>(ep->ExceptionRecord->ExceptionAddress);
            ModuleOf(at, mod, sizeof(mod), off);
            fprintf(f, "C++ exception at %s+0x%lX, stage '%s', vehicle pool index %d, frame %u; callers:", mod, off,
                const_cast<const char*>(wdStage), static_cast<int>(wdVeh), frameCounter);
            void* frames[16];
            const USHORT n = CaptureStackBackTrace(0, 16, frames, nullptr);
            for (USHORT i = 0; i < n; i++) {
                ModuleOf(reinterpret_cast<DWORD>(frames[i]), mod, sizeof(mod), off);
                fprintf(f, " %s+0x%lX", mod, off);
            }
            fprintf(f, "\n");
            fclose(f);
        }
    }
    const bool fatal = code == EXCEPTION_ACCESS_VIOLATION || code == EXCEPTION_STACK_OVERFLOW || code == EXCEPTION_ILLEGAL_INSTRUCTION ||
        code == EXCEPTION_INT_DIVIDE_BY_ZERO || code == EXCEPTION_PRIV_INSTRUCTION || code == 0xC0000409 /* stack buffer overrun */ ||
        code == 0xC0000374 /* heap corruption */;
    if (!fatal || InterlockedExchange(&crashWritten, 1)) return EXCEPTION_CONTINUE_SEARCH;
    FILE* f = nullptr;
    if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
        SYSTEMTIME t;
        GetLocalTime(&t);
        char mod[MAX_PATH];
        DWORD off;
        const DWORD eip = ep->ContextRecord->Eip;
        ModuleOf(eip, mod, sizeof(mod), off);
        fprintf(f, "%04d-%02d-%02d %02d:%02d:%02d exception 0x%08lX at 0x%08lX (%s+0x%lX), stage '%s', vehicle pool index %d, frame %u\n",
            t.wYear, t.wMonth, t.wDay, t.wHour, t.wMinute, t.wSecond, code, eip, mod, off, const_cast<const char*>(wdStage),
            static_cast<int>(wdVeh), frameCounter);
        if (code == EXCEPTION_ACCESS_VIOLATION && ep->ExceptionRecord->NumberParameters >= 2)
            fprintf(f, "  %s 0x%08lX\n", ep->ExceptionRecord->ExceptionInformation[0] ? "writing" : "reading",
                static_cast<DWORD>(ep->ExceptionRecord->ExceptionInformation[1]));
        const CONTEXT& c = *ep->ContextRecord;
        fprintf(f, "  eax %08lX ebx %08lX ecx %08lX edx %08lX esi %08lX edi %08lX ebp %08lX esp %08lX\n", c.Eax, c.Ebx, c.Ecx, c.Edx,
            c.Esi, c.Edi, c.Ebp, c.Esp);
        // return addresses on the stack (code in a module)
        const DWORD* sp = reinterpret_cast<const DWORD*>(c.Esp);
        int found = 0;
        for (int i = 0; i < 1024 && found < 24; i++) {
            DWORD v;
            if (IsBadReadPtr(sp + i, 4)) break;
            v = sp[i];
            MEMORY_BASIC_INFORMATION mbi;
            if (v < 0x401000 || !VirtualQuery(reinterpret_cast<LPCVOID>(v), &mbi, sizeof(mbi)) ||
                !(mbi.Protect & (PAGE_EXECUTE | PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE | PAGE_EXECUTE_WRITECOPY))) continue;
            ModuleOf(v, mod, sizeof(mod), off);
            fprintf(f, "  [esp+%03X] 0x%08lX %s+0x%lX\n", i * 4, v, mod, off);
            found++;
        }
        fclose(f);
    }
    HANDLE h = CreateFileA((crashPath + ".dmp").c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h != INVALID_HANDLE_VALUE) {
        MINIDUMP_EXCEPTION_INFORMATION mei{ GetCurrentThreadId(), ep, FALSE };
        MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), h, MiniDumpWithIndirectlyReferencedMemory, &mei, nullptr, nullptr);
        CloseHandle(h);
    }
    return EXCEPTION_CONTINUE_SEARCH;
}

// TerminateProcess on this process: who called it (the game ended with exit code 1 in the scenario tests: no exception, no
// exit(), nothing in any log). An inline hook on KERNELBASE's TerminateProcess (its hot-patch prologue), the caller and the
// code addresses on the stack written to RealTrafficFix.crash.txt, then on to the real one
typedef BOOL(WINAPI* TerminateProcessFn)(HANDLE, UINT);
static TerminateProcessFn terminateOriginal = nullptr;
static BOOL WINAPI TerminateProcessHook(HANDLE process, UINT code) {
    if (process == GetCurrentProcess() || GetProcessId(process) == GetCurrentProcessId()) {
        FILE* f = nullptr;
        if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
            char mod[MAX_PATH];
            DWORD off;
            SYSTEMTIME t;
            GetLocalTime(&t);
            fprintf(f, "%02d:%02d:%02d TerminateProcess(exit code %u), stage '%s', frame %u; callers:", t.wHour, t.wMinute, t.wSecond, code,
                const_cast<const char*>(wdStage), frameCounter);
            void* frames[24];
            const USHORT n = CaptureStackBackTrace(0, 24, frames, nullptr);
            for (USHORT i = 0; i < n; i++) {
                ModuleOf(reinterpret_cast<DWORD>(frames[i]), mod, sizeof(mod), off);
                fprintf(f, " %s+0x%lX", mod, off);
            }
            fprintf(f, "\n");
            fclose(f);
        }
    }
    return terminateOriginal(process, code);
}
// ntdll's NtTerminateProcess too (a crash handler can end the game through it, past KERNELBASE)
typedef LONG(NTAPI* NtTerminateProcessFn)(HANDLE, LONG);
static NtTerminateProcessFn ntTerminateOriginal = nullptr;
static LONG NTAPI NtTerminateProcessHook(HANDLE process, LONG code) {
    static volatile long logged = 0;
    if ((process == GetCurrentProcess() || process == nullptr) && InterlockedIncrement(&logged) <= 4) {
        FILE* f = nullptr;
        if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
            char mod[MAX_PATH];
            DWORD off;
            SYSTEMTIME t;
            GetLocalTime(&t);
            fprintf(f, "%02d:%02d:%02d NtTerminateProcess(%s, 0x%lX), stage '%s', frame %u; callers:", t.wHour, t.wMinute, t.wSecond,
                process ? "self" : "other threads", static_cast<unsigned long>(code), const_cast<const char*>(wdStage), frameCounter);
            void* frames[24];
            const USHORT n = CaptureStackBackTrace(0, 24, frames, nullptr);
            for (USHORT i = 0; i < n; i++) {
                ModuleOf(reinterpret_cast<DWORD>(frames[i]), mod, sizeof(mod), off);
                fprintf(f, " %s+0x%lX", mod, off);
            }
            fprintf(f, "\n");
            fclose(f);
        }
    }
    return ntTerminateOriginal(process, code);
}
static void HookNtTerminateProcess() {
    HMODULE nt = GetModuleHandleA("ntdll.dll");
    BYTE* fn = nt ? reinterpret_cast<BYTE*>(GetProcAddress(nt, "NtTerminateProcess")) : nullptr;
    if (!fn || fn[0] != 0xB8) return; // mov eax, <syscall number>
    BYTE* tramp = static_cast<BYTE*>(VirtualAlloc(nullptr, 16, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE));
    if (!tramp) return;
    memcpy(tramp, fn, 5);
    tramp[5] = 0xE9;
    *reinterpret_cast<DWORD*>(tramp + 6) = reinterpret_cast<DWORD>(fn + 5) - reinterpret_cast<DWORD>(tramp + 10);
    ntTerminateOriginal = reinterpret_cast<NtTerminateProcessFn>(tramp);
    DWORD old;
    VirtualProtect(fn, 5, PAGE_EXECUTE_READWRITE, &old);
    fn[0] = 0xE9;
    *reinterpret_cast<DWORD*>(fn + 1) = reinterpret_cast<DWORD>(&NtTerminateProcessHook) - reinterpret_cast<DWORD>(fn + 5);
    VirtualProtect(fn, 5, old, &old);
    FlushInstructionCache(GetCurrentProcess(), fn, 5);
}

static void HookTerminateProcess() {
    HookNtTerminateProcess();
    HMODULE kb = GetModuleHandleA("KERNELBASE.dll");
    BYTE* fn = kb ? reinterpret_cast<BYTE*>(GetProcAddress(kb, "TerminateProcess")) : nullptr;
    // mov edi, edi / push ebp / mov ebp, esp
    {
        FILE* f = nullptr;
        if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
            fprintf(f, "TerminateProcess at %p, first bytes %02X %02X %02X %02X %02X\n", fn, fn ? fn[0] : 0, fn ? fn[1] : 0, fn ? fn[2] : 0,
                fn ? fn[3] : 0, fn ? fn[4] : 0);
            fclose(f);
        }
    }
    if (!fn || fn[0] != 0x8B || fn[1] != 0xFF || fn[2] != 0x55 || fn[3] != 0x8B || fn[4] != 0xEC) return;
    BYTE* tramp = static_cast<BYTE*>(VirtualAlloc(nullptr, 16, MEM_COMMIT | MEM_RESERVE, PAGE_EXECUTE_READWRITE));
    if (!tramp) return;
    memcpy(tramp, fn, 5);
    tramp[5] = 0xE9;
    *reinterpret_cast<DWORD*>(tramp + 6) = reinterpret_cast<DWORD>(fn + 5) - reinterpret_cast<DWORD>(tramp + 10);
    terminateOriginal = reinterpret_cast<TerminateProcessFn>(tramp);
    DWORD old;
    VirtualProtect(fn, 5, PAGE_EXECUTE_READWRITE, &old);
    fn[0] = 0xE9;
    *reinterpret_cast<DWORD*>(fn + 1) = reinterpret_cast<DWORD>(&TerminateProcessHook) - reinterpret_cast<DWORD>(fn + 5);
    VirtualProtect(fn, 5, old, &old);
    FlushInstructionCache(GetCurrentProcess(), fn, 5);
}

static int debugVehiclesProcessed = 0;
static int debugRacers = 0;
static std::fstream lg;

static std::string GetModuleDir() {
    HMODULE module = nullptr;
    char path[MAX_PATH] = {};
    GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
        reinterpret_cast<LPCSTR>(&GetModuleDir), &module);
    GetModuleFileNameA(module, path, MAX_PATH);
    std::string dir = path;
    return dir.substr(0, dir.find_last_of("\\/") + 1);
}

static void GetEntityDimensions(CEntity* entity, CVector& outMin, CVector& outMax) {
    CColModel* colModel = entity->GetColModel();
    outMin = colModel->m_boundBox.m_vecMin;
    outMax = colModel->m_boundBox.m_vecMax;
}

static CVector GetWorldCoordWithOffset(CEntity* entity, const CVector& offset) {
    return CVector::Multiply3x3(*entity->m_matrix, offset) + entity->GetPosition();
}

static float FindGroundZ(const CVector& coord, bool* found) {
    return CWorld::FindGroundZFor3DCoord(coord.x, coord.y, coord.z, found, nullptr);
}

// Gap (m) from our front bumper to the closest part of another vehicle's body that is in front of us (within our width)
static float BodyGap(CVehicle* veh, CVehicle* other) {
    CVector mn, mx, omn, omx;
    GetEntityDimensions(veh, mn, mx);
    GetEntityDimensions(other, omn, omx);
    const CVector2D fwd = veh->GetForward().To2D(), right = veh->GetRight().To2D();
    const CVector2D front = veh->GetPosition().To2D() + fwd * mx.y;
    const CVector2D opos = other->GetPosition().To2D(), ofwd = other->GetForward().To2D(), oright = other->GetRight().To2D();
    float best = 1000.0f;
    // Corners and edge midpoints of the other body
    const float xs[3] = { omn.x, 0.0f, omx.x }, ys[3] = { omn.y, 0.0f, omx.y };
    for (float x : xs) {
        for (float y : ys) {
            if (x == 0.0f && y == 0.0f) continue;
            CVector2D p = opos + oright * ((x == 0.0f) ? (omn.x + omx.x) * 0.5f : x) + ofwd * y;
            float lat = CVector2D::Dot(p - front, right);
            float lon = CVector2D::Dot(p - front, fwd);
            if (std::abs(lat) < std::max(mx.x, -mn.x) + 0.3f && lon > -1.0f) best = std::min(best, lon);
        }
    }
    return best;
}

static bool IsBigOrSlow(CVehicle* veh) {
    return veh->bIsBig || veh->bIsBus || veh->m_pHandlingData->m_transmissionData.m_fMaxGearVelocity < 0.62f;
}

static bool IsEmergency(CVehicle* veh) {
    return veh->bIsLawEnforcer || veh->bIsAmbulanceOnDuty || veh->bIsFireTruckOnDuty || veh->IsLawEnforcementVehicle();
}

// Max speed the gearbox allows, m/s
static float GetVehicleTopSpeed(CVehicle* veh) {
    return veh->m_pHandlingData->m_transmissionData.m_fMaxGearVelocity * GAME_SPEED_TO_MPS;
}

static float Lerp(float a, float b, float t) { return a + (b - a) * t; }

static float WrapAngle(float a) {
    while (a > 3.1415927f) a -= 6.2831853f;
    while (a < -3.1415927f) a += 6.2831853f;
    return a;
}

// Picks the driver's profile by the weights of the ini, biased by what is being driven and by whom:
// buses, trucks and bicycles are never in a hurry, emergency vehicles (without siren) are driven safely,
// gangs drive harder and sports cars attract fast drivers
static eDriverProfile PickProfile(CVehicle* veh) {
    if (!cfgProfiles) return PROFILE_NORMAL;
    float weights[NUM_PROFILES];
    for (int i = 0; i < NUM_PROFILES; i++) weights[i] = static_cast<float>(std::max(profiles[i].chance, 0));

    bool bicycle = veh->m_nVehicleSubClass == VEHICLE_BMX;
    if (IsBigOrSlow(veh) || bicycle) {
        for (int i = PROFILE_FAST; i < NUM_PROFILES; i++) weights[i] = 0.0f;
    }
    else if (IsEmergency(veh)) {
        weights[PROFILE_CALM] = 0.0f;
        for (int i = PROFILE_FAST; i < NUM_PROFILES; i++) weights[i] *= 0.2f;
    }
    else {
        if (GetVehicleTopSpeed(veh) * MPS_TO_KMH > 190.0f) { // sports cars
            for (int i = PROFILE_FAST; i < NUM_PROFILES; i++) weights[i] *= 2.0f;
            weights[PROFILE_CALM] *= 0.5f;
        }
        if (veh->m_pDriver) {
            int pedType = veh->m_pDriver->m_nPedType;
            if (pedType >= PED_TYPE_GANG1 && pedType <= PED_TYPE_GANG10) {
                for (int i = PROFILE_FAST; i < NUM_PROFILES; i++) weights[i] *= 3.0f;
                weights[PROFILE_CALM] *= 0.3f;
            }
        }
    }
    float total = 0.0f;
    for (float w : weights) total += w;
    if (total <= 0.0f) return PROFILE_NORMAL;
    float r = CGeneral::GetRandomNumberInRange(0.0f, total);
    for (int i = 0; i < NUM_PROFILES; i++) {
        if (r < weights[i]) return static_cast<eDriverProfile>(i);
        r -= weights[i];
    }
    return PROFILE_NORMAL;
}

// A car the game just created standing (almost) still in a lane, with someone coming from behind too fast to stop for
// it (one appeared 8 m in front of a car at 110 km/h on the freeway): it starts already moving with the traffic
static void MatchSpawnSpeed(CVehicle* veh) {
    if (veh->m_nCreatedBy != RANDOM_VEHICLE) return;
    const float speed = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
    if (speed > 3.0f) return;
    const CVector2D pos = veh->GetPosition().To2D(), fwd = veh->GetForward().To2D();
    float need = 0.0f;
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* other = CPools::ms_pVehiclePool->GetAt(i);
        if (!other || other == veh || std::abs(other->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
        CVector2D d = other->GetPosition().To2D() - pos;
        float lon = -CVector2D::Dot(d, fwd), lat = std::abs(CVector2D::Cross(fwd, d));
        if (lon < 3.0f || lon > 120.0f || lat > 4.0f) continue;                 // behind us, in our lane
        float otherSpeed = CVector2D::Dot(other->m_vecMoveSpeed.To2D(), fwd) * GAME_SPEED_TO_MPS;
        if (otherSpeed <= 5.0f) continue;
        // Can it stop comfortably (3 m/s2, 1 s to react) before us? A car appearing still in front of one at 50-70 km/h
        // was hit even when that one could just about stop
        if (otherSpeed * 1.0f + otherSpeed * otherSpeed / 6.0f + 15.0f > lon) need = std::max(need, otherSpeed * 0.9f);
    }
    if (need <= speed) return;
    // Not into something ahead
    CColPoint colPoint;
    CEntity* entity = nullptr;
    CWorld::pIgnoreEntity = veh;
    bool blocked = CWorld::ProcessLineOfSight(veh->GetPosition(), veh->GetPosition() + veh->GetForward() * (need * 1.5f + 10.0f),
        colPoint, entity, false, true, false, false, false, false, false, false);
    CWorld::pIgnoreEntity = nullptr;
    if (!blocked) {
        veh->m_vecMoveSpeed = veh->GetForward() * (need / GAME_SPEED_TO_MPS);
        spawnSpeedMatchCount++;
        return;
    }
    // It can't go with the traffic (something ahead of it): it shouldn't be there at all. Out of sight, the game didn't
    // really create it (it's removed next frame, outside the vehicle loop)
    if (!veh->GetIsOnScreen() && (veh->GetPosition() - TheCamera.GetPosition()).Magnitude() > 30.0f &&
        std::find(spawnRemovals.begin(), spawnRemovals.end(), veh) == spawnRemovals.end())
        spawnRemovals.push_back(veh);
}

// Lane data corrections (RealTrafficFix.routefixes.txt, made by tools\route_scan.py from a road scan): lanes towards node B
// on the link A -> B. The game's road network has lanes that end for one segment and come back, lanes counted where the
// road is narrower, etc: the AI had to change lanes where the road doesn't change. Applied (again) whenever the road data
// is loaded
static CPathNode* GetNode(const CNodeAddress& addr);
static CVector GetNodePos(const CPathNode* node);
static CNodeAddress GetAdjacentNode(const CPathNode* node, const CNodeAddress& nodeAddr, int i);
static int LanesToward(const CCarPathLink* link, const CNodeAddress& towards);
static CCarPathLink* GetLinkBetween(const CNodeAddress& a, const CPathNode* nodeA, const CNodeAddress& b);
// "A B lanes": lanes towards B on the link A->B. "A B shift dx dy": the link position moved (m), from where the game had it
struct RouteFix {
    CNodeAddress a, b;
    int lanes = -1;
    float dx = 0.0f, dy = 0.0f;
    bool shift = false;
    short origX = 0, origY = 0;   // the game's position (1/8 m), kept on the first apply
    bool haveOrig = false;
};
static std::vector<RouteFix> routeFixes;
static bool cfgRouteFixes = true;
static int routeFixesApplied = 0;

static void LoadRouteFixes(const std::string& file) {
    std::ifstream in(file);
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line[0] == ';') continue;
        int ar, ai, br, bi, lanes;
        float dx, dy;
        RouteFix fix;
        if (sscanf_s(line.c_str(), "%d:%d %d:%d shift %f %f", &ar, &ai, &br, &bi, &dx, &dy) == 6) {
            fix.shift = true;
            fix.dx = std::clamp(dx, -8.0f, 8.0f);
            fix.dy = std::clamp(dy, -8.0f, 8.0f);
        }
        else if (sscanf_s(line.c_str(), "%d:%d %d:%d %d", &ar, &ai, &br, &bi, &lanes) == 5 && lanes >= 0 && lanes <= 7) fix.lanes = lanes;
        else continue;
        fix.a = CNodeAddress(static_cast<short>(ar), static_cast<short>(ai));
        fix.b = CNodeAddress(static_cast<short>(br), static_cast<short>(bi));
        routeFixes.push_back(fix);
    }
    lg << "Route fixes loaded: " << routeFixes.size() << "\n";
}

static void ApplyRouteFixes() {
    for (RouteFix& f : routeFixes) {
        CPathNode* nodeA = GetNode(f.a);
        if (!nodeA || !GetNode(f.b)) continue;
        CCarPathLink* link = GetLinkBetween(f.a, nodeA, f.b);
        if (!link) continue;
        if (f.shift) {
            // The game's own position the first time (and again if it was reloaded with it)
            short wantX = static_cast<short>(f.origX + std::lround(f.dx * 8.0f)), wantY = static_cast<short>(f.origY + std::lround(f.dy * 8.0f));
            if (!f.haveOrig || (link->m_vecPosn.x != wantX && link->m_vecPosn.x == f.origX)) {
                f.origX = link->m_vecPosn.x;
                f.origY = link->m_vecPosn.y;
                f.haveOrig = true;
            }
            wantX = static_cast<short>(f.origX + std::lround(f.dx * 8.0f));
            wantY = static_cast<short>(f.origY + std::lround(f.dy * 8.0f));
            if (link->m_vecPosn.x != wantX || link->m_vecPosn.y != wantY) {
                link->m_vecPosn.x = wantX;
                link->m_vecPosn.y = wantY;
                routeFixesApplied++;
            }
            continue;
        }
        if (link->m_address == f.b) {
            if (link->m_nNumLeftLanes != f.lanes) { link->m_nNumLeftLanes = f.lanes; routeFixesApplied++; }
        }
        else if (link->m_nNumRightLanes != f.lanes) { link->m_nNumRightLanes = f.lanes; routeFixesApplied++; }
    }
}

// Ambient traffic (see cfgAmbientSpawn). The road nodes of the 3x3 path areas around the player are cached every 2 s;
// a car is created on one of them in the ring around the player that the camera can't see, with nobody near it, in a
// random lane going a legal way, already moving; with a random driver and the model the game's population would pick.
// Then it's handed to the game as an ordinary random car (MARK_CAR_AS_NO_LONGER_NEEDED: counted, removed when far)
static std::vector<CNodeAddress> ambientNodes;
// The cars it created, kept as the mod's (mission) cars while they're near the player: the game removes random cars out
// of sight from 75 m (MixSets' VehDespawn settings weren't applied) and keeps only ~17 of them, so the ones created at
// 90-220 m were deleted right away. Far away, wrecked or without a driver they're handed back to the game as random cars
struct AmbientCar { int handle, driver; CVehicle* veh; };
static std::vector<AmbientCar> ambientCars;
// Where the created cars go (the first 60 that disappear are logged: age, distance, on screen, driver, speed)
struct AmbientTrack { int handle; CVehicle* veh; unsigned int born; CVector lastPos; bool lastOnScreen, lastDriver; float lastSpeed; };
static std::vector<AmbientTrack> ambientTracks;
static int ambientGoneLogged = 0;
static float cfgAmbientKeepDist = 0.0f;      // > 0: kept as the mod's cars within this (not needed with the despawn patch)
static float cfgDespawnOffScreen = 300.0f;     // m: random cars out of sight are removed beyond this (game: 45)
static float cfgDespawnOnScreen = 700.0f;      // x the camera generation multiplier (~0.46): ~320 m (game: 170 -> ~78 m); used out of sight too

static void ReleaseAmbientCar(const AmbientCar& a) {
    if (a.driver >= 0 && CPools::GetPed(a.driver)) Command<COMMAND_MARK_CHAR_AS_NO_LONGER_NEEDED>(a.driver);
    if (CPools::GetVehicle(a.handle) == a.veh) Command<COMMAND_MARK_CAR_AS_NO_LONGER_NEEDED>(a.handle);
}

static void UpdateAmbientCars(const CVector& center) {
    for (auto it = ambientCars.begin(); it != ambientCars.end();) {
        CVehicle* v = CPools::GetVehicle(it->handle);
        if (v != it->veh) { it = ambientCars.erase(it); continue; } // gone
        bool release = (v->GetPosition() - center).Magnitude2D() > cfgAmbientKeepDist || v->m_nStatus == STATUS_WRECKED ||
            !v->m_pDriver || v->m_fHealth < 250.0f;
        if (release) { ReleaseAmbientCar(*it); it = ambientCars.erase(it); }
        else ++it;
    }
}
static unsigned int ambientNodesTime = 0, ambientLastSpawn = 0;

// Nobody within 'radius', and nobody heading there that would arrive within 4 s (one created just past a junction was hit
// by a car turning out of it 2 s later)
static bool AmbientSpotFree(const CVector& pos, float radius) {
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v) continue;
        CVector2D toSpot = (pos - v->GetPosition()).To2D();
        float dist = toSpot.Magnitude();
        if (dist < radius) return false;
        if (dist > 120.0f) continue;
        float closing = CVector2D::Dot(v->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS, toSpot * (1.0f / std::max(dist, 0.1f)));
        if (closing > 1.0f && dist / closing < 4.0f) return false;
    }
    return true;
}

// Room on that road: within 100 m of the spot along it, fewer cars than its lanes hold at one per 25 m, and no queue (3+
// cars stopped: one more car only makes it longer). One car waiting at a light kept whole roads empty
static bool AmbientRoadHasRoom(const CVector& pos, const CVector2D& dir, CCarPathLink* link) {
    const int lanes = std::max(link->m_nNumLeftLanes + link->m_nNumRightLanes, 1);
    int count = 0, stopped = 0;
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v) continue;
        CVector2D rel = (v->GetPosition() - pos).To2D();
        float along = CVector2D::Dot(rel, dir), across = std::abs(dir.x * rel.y - dir.y * rel.x);
        if (std::abs(along) > 100.0f || across > lanes * LANE_WIDTH || std::abs(v->GetPosition().z - pos.z) > 6.0f) continue;
        if (v->m_pDriver && v->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS < 2.0f && ++stopped >= 2) return false;
        count++;
    }
    return count < lanes * 200 / 35; // one car per 35 m of lane at most (25: the streets at the start were packed)
}

// The test town (tools/make_town.py): the proving grid's top deck, and the mix of vehicles spawned there
static bool InTestTown(const CVector& p) { return p.z > 2000.0f && p.x > -150.0f && p.x < 2950.0f && p.y > -3000.0f && p.y < -1700.0f; }
static int TownModel() {
    static const short kCars[] = { 400, 401, 404, 405, 410, 412, 418, 419, 421, 422, 426, 436, 439, 445, 458, 466, 467, 474, 475,
        479, 489, 491, 492, 496, 500, 507, 516, 517, 518, 526, 529, 533, 540, 542, 543, 546, 547, 549, 550, 551, 554, 555, 558,
        560, 561, 562, 565, 566, 567, 579, 580, 585, 587, 589, 600, 602, 603 };
    static const short kFast[] = { 402, 411, 415, 429, 451, 477, 480, 506, 541, 559 };
    static const short kBig[] = { 413, 414, 440, 482, 498, 499, 456, 455, 524, 578, 431, 437 };
    static const short kTaxi[] = { 420, 438 };
    static const short kBike[] = { 461, 521, 463, 581, 586, 468 };
    const int r = CGeneral::GetRandomNumberInRange(0, 100);
    auto pick = [](const short* m, int n) { return static_cast<int>(m[CGeneral::GetRandomNumberInRange(0, n)]); };
    if (r < 62) return pick(kCars, static_cast<int>(std::size(kCars)));
    if (r < 74) return pick(kFast, static_cast<int>(std::size(kFast)));
    if (r < 86) return pick(kBig, static_cast<int>(std::size(kBig)));
    if (r < 91) return pick(kTaxi, static_cast<int>(std::size(kTaxi)));
    return pick(kBike, static_cast<int>(std::size(kBike)));
}

static void UpdateAmbientSpawn() {
    if (!cfgAmbientSpawn) return;
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    CPlayerPed* player = FindPlayerPed();
    if (!player) return;
    if (CGame::currArea != 0 || CCutsceneMgr::ms_running) {
        for (const AmbientCar& a : ambientCars) ReleaseAmbientCar(a);
        ambientCars.clear();
        return;
    }
    UpdateAmbientCars(player->GetPosition());
    for (auto it = ambientTracks.begin(); it != ambientTracks.end();) {
        CVehicle* v = CPools::GetVehicle(it->handle);
        if (v == it->veh) {
            it->lastPos = v->GetPosition();
            it->lastOnScreen = v->GetIsOnScreen();
            it->lastDriver = v->m_pDriver != nullptr;
            it->lastSpeed = v->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
            if (now - it->born > 120000) { it = ambientTracks.erase(it); continue; } // lived 2 min: fine
            ++it;
            continue;
        }
        if (ambientGoneLogged < 60) {
            ambientGoneLogged++;
            lg << "Ambient car gone after " << (now - it->born) / 1000.0f << " s, " << (it->lastPos - player->GetPosition()).Magnitude()
               << " m from the player, on screen " << it->lastOnScreen << ", driver " << it->lastDriver << ", speed " << it->lastSpeed << "\n";
        }
        it = ambientTracks.erase(it);
    }
    if (now - ambientLastSpawn < static_cast<unsigned int>(cfgAmbientInterval)) return;
    // Its own target: this many cars on the roads within 250 m of the player (the game's own limit is set by its
    // population cycle, by time and zone, and stayed low whatever MixSets asked)
    {
        const CVector c = player->GetPosition();
        int nearCount = 0;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
            CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
            if (v && v->m_pDriver && (v->GetPosition() - c).Magnitude2D() < 250.0f && std::abs(v->GetPosition().z - c.z) < 150.0f) nearCount++;
        }
        ambientNear = nearCount;
        if (nearCount >= cfgAmbientTarget) return;
    }
    if (CPools::ms_pVehiclePool->GetNoOfFreeSpaces() < 12) return;
    const CVector center = player->GetPosition();

    if (now - ambientNodesTime > 2000 || ambientNodes.empty()) {
        ambientNodesTime = now;
        ambientNodes.clear();
        float laneMetres = 0.0f; // lanes x length of the roads within 250 m (each link counted from both its ends: half)
        int ax = static_cast<int>((center.x + 3000.0f) / 750.0f), ay = static_cast<int>((center.y + 3000.0f) / 750.0f);
        for (int y = ay - 1; y <= ay + 1; y++) {
            for (int x = ax - 1; x <= ax + 1; x++) {
                if (x < 0 || y < 0 || x >= 8 || y >= 8) continue;
                int area = y * 8 + x;
                if (!ThePaths.m_pPathNodes[area]) continue;
                for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[area]; i++) {
                    CNodeAddress addr(static_cast<short>(area), static_cast<short>(i));
                    CPathNode* node = GetNode(addr);
                    if (!node || node->SwitchedOff || node->WaterNode || node->InteriorNode) continue;
                    // (another level: the test town over the airport, the airport under it)
                    if (std::abs(GetNodePos(node).z - center.z) > 150.0f) continue;
                    float dist = (GetNodePos(node) - center).Magnitude2D();
                    if (dist < 250.0f) {
                        for (int n = 0; n < node->NumberAdjNodes; n++) {
                            CNodeAddress nb = GetAdjacentNode(node, addr, n);
                            CPathNode* nbNode = GetNode(nb);
                            CCarPathLink* link = nbNode ? GetLinkBetween(addr, node, nb) : nullptr;
                            if (!link) continue;
                            int lanes = LanesToward(link, nb) + LanesToward(link, addr);
                            laneMetres += 0.5f * lanes * (GetNodePos(nbNode) - GetNodePos(node)).Magnitude2D();
                        }
                    }
                    if (node->NumberAdjNodes != 2) continue;
                    if (dist > cfgAmbientMinDist - 10.0f && dist < cfgAmbientMaxDist + 10.0f) ambientNodes.push_back(addr);
                }
            }
        }
        ambientCapacity = static_cast<int>(laneMetres / std::max(cfgAmbientLaneSpacing, 10.0f));
    }
    if (ambientNodes.empty()) return;
    // No more than the roads around hold (Bayside, a few one-lane roads, got 70 cars and locked up)
    if (ambientNear >= ambientCapacity) return;

    // Where the player is going: cars made ahead of a moving player (made behind, a player at speed never met them)
    CVector2D heading(0.0f, 0.0f);
    {
        CVehicle* pv = FindPlayerVehicle(-1, false);
        const CVector vel = pv ? pv->m_vecMoveSpeed : player->m_vecMoveSpeed;
        if (vel.Magnitude2D() * GAME_SPEED_TO_MPS > 8.0f) heading = vel.To2D() * (1.0f / vel.Magnitude2D());
    }
    // A few tries at random spots this time
    for (int attempt = 0; attempt < 8; attempt++) {
        const CNodeAddress addr = ambientNodes[CGeneral::GetRandomNumberInRange(0, static_cast<int>(ambientNodes.size()))];
        CPathNode* node = GetNode(addr);
        if (!node) continue;
        CVector nodePos = GetNodePos(node);
        float dist = (nodePos - center).Magnitude2D();
        if (dist < cfgAmbientMinDist || dist > cfgAmbientMaxDist || std::abs(nodePos.z - center.z) > 40.0f) continue;
        // behind a moving player: mostly skipped (one in four kept: the roads behind aren't left empty)
        if (cfgAmbientSpawnAhead && heading.MagnitudeSqr() > 0.5f && CVector2D::Dot((nodePos - center).To2D(), heading) < -0.3f * dist &&
            CGeneral::GetRandomNumberInRange(0, 4) != 0) continue;
        // Which way: one of the two neighbours with lanes towards it
        int k = CGeneral::GetRandomNumberInRange(0, 2);
        CNodeAddress toAddr = GetAdjacentNode(node, addr, k);
        CPathNode* to = GetNode(toAddr);
        CCarPathLink* link = to ? GetLinkBetween(addr, node, toAddr) : nullptr;
        if (!link || LanesToward(link, toAddr) == 0) {
            toAddr = GetAdjacentNode(node, addr, 1 - k);
            to = GetNode(toAddr);
            link = to ? GetLinkBetween(addr, node, toAddr) : nullptr;
            if (!link || LanesToward(link, toAddr) == 0) continue;
        }
        int lanes = LanesToward(link, toAddr);
        CVector2D d = (GetNodePos(to) - nodePos).To2D();
        float len = d.Magnitude();
        if (len < 4.0f) continue;
        d *= 1.0f / len;
        const CVector2D r(d.y, -d.x);
        const CVector2D lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        int lane = CGeneral::GetRandomNumberInRange(0, lanes);
        float along = CVector2D::Dot(nodePos.To2D() - lp, d) + std::min(4.0f, len * 0.3f);
        CVector2D p2 = lp + d * along + r * ((link->OneWayLaneOffset() + lane) * LANE_WIDTH);
        CVector pos(p2.x, p2.y, nodePos.z + 1.0f);
        // Out of sight, and nobody there
        if (TheCamera.IsSphereVisible(pos, 6.0f)) continue;
        if (!AmbientSpotFree(pos, 30.0f)) continue;
        if (!AmbientRoadHasRoom(pos, d, link)) continue;
        // Not right next to a junction (cars turn out of it onto the spot)
        if (GetNode(toAddr)->NumberAdjNodes > 2) continue;
        {
            CNodeAddress back = GetAdjacentNode(node, addr, GetAdjacentNode(node, addr, 0) == toAddr ? 1 : 0);
            CPathNode* backNode = GetNode(back);
            if (!backNode || backNode->NumberAdjNodes > 2) continue;
        }
        bool groundFound = false;
        float groundZ = FindGroundZ({ pos.x, pos.y, pos.z + 2.0f }, &groundFound);
        if (!groundFound || std::abs(groundZ - nodePos.z) > 3.0f) continue; // collision not loaded there yet
        if (!CColStore::HasCollisionLoaded(pos, 0)) continue;           // (nor its streamed part: the car would sink)
        // The model the game's population would pick here, loaded, a road vehicle
        int carClass = 0;
        int model = CCarCtrl::ChooseModel(&carClass);
        // (the test town, over the sea and the airport: the game's population there is a handful of models; a city mix
        // instead: sedans, sports cars, SUVs, vans, trucks, buses, taxis, motorbikes)
        if (InTestTown(nodePos)) model = TownModel();
        if (model <= 0) continue;
        if (CStreaming::ms_aInfoForModel[model].m_nLoadState != LOADSTATE_LOADED) {
            // Asked for (the next ones get more variety than the few models loaded) and another spot tried: one model not
            // loaded ended the whole spawn turn
            CStreaming::RequestModel(model, 0);
            continue;
        }
        CBaseModelInfo* mi = CModelInfo::GetModelInfo(model);
        if (!mi || mi->GetModelType() != MODEL_INFO_VEHICLE) continue;
        int vtype = static_cast<CVehicleModelInfo*>(mi)->m_nVehicleType;
        if (vtype != VEHICLE_AUTOMOBILE && vtype != VEHICLE_BIKE && vtype != VEHICLE_QUAD) continue;

        int handle = -1, driver = -1;
        Command<COMMAND_CREATE_CAR>(model, pos.x, pos.y, groundZ + 1.0f, &handle);
        CVehicle* veh = CPools::GetVehicle(handle);
        if (!veh) return;
        Command<COMMAND_SET_CAR_HEADING>(handle, CGeneral::GetATanOfXY(d.x, d.y) * 57.2957795f - 90.0f);
        // On its wheels, pitched with the road: created level and only then turned along the road, on the steep descent
        // into Bayside a truck came out with its uphill end inside the hill and the queue behind it never moved
        if (veh->m_nVehicleSubClass == VEHICLE_BIKE) static_cast<CBike*>(veh)->PlaceOnRoadProperly();
        else static_cast<CAutomobile*>(veh)->PlaceOnRoadProperly();
        {
            // Still into the ground at either end (a bend or a crest under a long body): not created
            CVector mn, mx;
            GetEntityDimensions(veh, mn, mx);
            bool buried = false;
            for (float y : { mn.y + 0.3f, mx.y - 0.3f }) {
                CVector end = GetWorldCoordWithOffset(veh, { 0.0f, y, mn.z });
                bool found = false;
                float gz = FindGroundZ({ end.x, end.y, end.z + 2.5f }, &found);
                if (found && end.z < gz - 0.35f) buried = true;
            }
            if (buried) {
                Command<COMMAND_DELETE_CAR>(handle);
                buriedSpawnCount++;
                ambientLastSpawn = now;
                return;
            }
        }
        Command<COMMAND_CREATE_RANDOM_CHAR_AS_DRIVER>(handle, &driver);
        // No driver (no ped model loaded for it): an empty car parked in the lane, cars ran into them. Not created then
        if (!veh->m_pDriver) {
            if (driver >= 0 && CPools::GetPed(driver)) Command<COMMAND_DELETE_CHAR>(driver);
            Command<COMMAND_DELETE_CAR>(handle);
            ambientLastSpawn = now;
            return;
        }
        Command<COMMAND_CAR_WANDER_RANDOMLY>(handle);
        Command<COMMAND_SET_CAR_CRUISE_SPEED>(handle, 20.0f);
        Command<COMMAND_SET_CAR_DRIVING_STYLE>(handle, 0);
        // Already moving with the traffic of that road: the speed of the cars going its way within 120 m, else the road's
        float speed = node->Speed >= 2 ? 22.0f : (node->Speed == 1 ? 12.0f : 7.0f);
        {
            float sum = 0.0f;
            int n = 0;
            for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
                CVehicle* o = CPools::ms_pVehiclePool->GetAt(i);
                if (!o || o == veh || !o->m_pDriver || (o->GetPosition() - pos).Magnitude2D() > 120.0f) continue;
                const CVector2D ov = o->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
                if (CVector2D::Dot(ov, d) < 3.0f || std::abs(o->GetPosition().z - pos.z) > 4.0f) continue;
                sum += CVector2D::Dot(ov, d);
                n++;
            }
            if (n >= 2) speed = std::clamp(sum / n, 5.0f, 35.0f);
        }
        veh->m_vecMoveSpeed = CVector(d.x, d.y, 0.0f) * (speed / GAME_SPEED_TO_MPS);
        if (cfgAmbientKeepDist > 0.0f) {
            vehExData.Get(veh).forceDrive = true; // a mission car while it's kept: the mod drives it anyway
            ambientCars.push_back({ handle, driver, veh });
        }
        else {
            // An ordinary random car right away (the game drives mission cars differently: U-turns, off the route)
            if (driver >= 0) Command<COMMAND_MARK_CHAR_AS_NO_LONGER_NEEDED>(driver);
            Command<COMMAND_MARK_CAR_AS_NO_LONGER_NEEDED>(handle);
        }
        ambientLastSpawn = now;
        ambientSpawnCount++;
        if (ambientTracks.size() < 200) ambientTracks.push_back({ handle, veh, now, veh->GetPosition(), false, true, speed });
        return;
    }
}

// Broken down (engine dead) and standing in the road for 20 s, out of sight: removed (a broken van on a freeway bridge
// held a queue that couldn't get round it). Random cars only
// Circles of waiting: stopped cars each waiting for the next and the last for the first (side by side squeezed at the
// Bayside junction, each side sensor on the other: both stopped for good). The one whose "leader" is the least ahead of
// it (beside or behind: it isn't really in the way) stops seeing it for 4 s and drives out
// Where a vehicle is across its road, in lanes of its own way (0 = its first lane, below -0.5: in the other way's lanes)
static float LanePosition(CVehicle* v) {
    const CAutoPilot& ap = v->m_autoPilot;
    CPathNode* curr = GetNode(ap.m_currentAddress);
    CPathNode* next = GetNode(ap.m_startingRouteNode);
    if (!curr || !next) return 0.0f;
    CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode);
    if (!link) return 0.0f;
    CVector2D d = (GetNodePos(next) - GetNodePos(curr)).To2D();
    float len = d.Magnitude();
    if (len < 0.5f) return 0.0f;
    d *= 1.0f / len;
    const CVector2D lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
    return CVector2D::Dot(v->GetPosition().To2D() - lp, CVector2D(d.y, -d.x)) / LANE_WIDTH - link->OneWayLaneOffset();
}

static void BreakDeadlocks() {
    if (frameCounter % 15 != 0) return;
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    auto waiting = [now](CVehicle* c, float minStill) -> ExtendedData* {
        if (!c || !CPools::ms_pVehiclePool->IsObjectValid(c)) return nullptr;
        ExtendedData& x = vehExData.Get(c);
        if (now - x.lastProcessed > 500 || x.stillTime < minStill || !x.leaderVeh || now < x.deadlockUntil) return nullptr;
        return &x;
    };
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!waiting(v, 4.0f)) continue;
        CVehicle* chain[8];
        int n = 0;
        bool cycle = false;
        for (CVehicle* c = v; n < 8;) {
            chain[n++] = c;
            ExtendedData* cx = waiting(c, 3.0f);
            if (!cx) break;
            c = cx->leaderVeh;
            if (c == v) { cycle = true; break; }
            if (std::find(chain, chain + n, c) != chain + n) break; // a circle without v: found from one of its members
        }
        if (!cycle || n < 2) continue;
        int victim = 0;
        float leastAhead = 1e9f;
        for (int k = 0; k < n; k++) {
            CVehicle* leader = vehExData.Get(chain[k]).leaderVeh;
            float ahead = CVector2D::Dot((leader->GetPosition() - chain[k]->GetPosition()).To2D(), chain[k]->GetForward().To2D());
            if (ahead < leastAhead) { leastAhead = ahead; victim = k; }
        }
        // Nose to nose: the one in the other way's lanes (it came the wrong way) is the one that moves, back to its own
        // lanes; the other stays where it is (going round it would take it into the oncoming lanes)
        if (n == 2 && CVector2D::Dot(chain[0]->GetForward().To2D(), chain[1]->GetForward().To2D()) < -0.5f)
            victim = LanePosition(chain[0]) < LanePosition(chain[1]) ? 0 : 1;
        ExtendedData& vx = vehExData.Get(chain[victim]);
        lg << "Deadlock: " << n << " cars waiting in a circle; veh " << CPools::GetVehicleRef(chain[victim]) << " stops waiting for veh "
            << CPools::GetVehicleRef(vx.leaderVeh) << " (" << leastAhead << " m ahead of it)\n";
        vx.deadlockIgnore = vx.leaderVeh;
        vx.deadlockUntil = now + 4000;
        // Nose to nose (one came the wrong way): the game brakes for the other car too, so it goes round it (the bypass)
        CVehicle* vv = chain[victim];
        const bool noseToNose = n == 2 && CVector2D::Dot(vv->GetForward().To2D(), vx.leaderVeh->GetForward().To2D()) < -0.5f;
        // First back out of it (2.5 s, the nose swinging away from the other one), if nobody is right behind: going round a
        // long truck turning in a junction never worked, the queue behind waited for minutes
        bool roomBehind = noseToNose && vx.noseReverses < 2;
        for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && roomBehind; k++) {
            CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
            if (!o || o == vv || o == vx.leaderVeh) continue;
            CVector2D rel = (o->GetPosition() - vv->GetPosition()).To2D();
            float lon = CVector2D::Dot(rel, vv->GetForward().To2D());
            float lat = CVector2D::Cross(vv->GetForward().To2D(), rel);
            roomBehind = !(lon < 0.0f && lon > -12.0f && std::abs(lat) < 3.0f);
        }
        if (roomBehind) {
            CVector2D rel = (vx.leaderVeh->GetPosition() - vv->GetPosition()).To2D();
            bool otherOnLeft = CVector2D::Cross(vv->GetForward().To2D(), rel) > 0.0f;
            vv->m_autoPilot.m_nTempAction = otherOnLeft ? TEMPACT_REVERSE_LEFT : TEMPACT_REVERSE_RIGHT;
            vv->m_autoPilot.m_nTempActionTime = now + 2500;
            vx.noseReverses++;
            vx.deadlockUntil = now + 6000;
            lg << "  nose to nose: backing out\n";
        }
        else if (noseToNose && !vx.bypassUntil) {
            vx.savedStyle = static_cast<unsigned char>(vv->m_autoPilot.m_nCarDrivingStyle);
            vv->m_autoPilot.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
            vx.bypassUntil = now + 12000;
            vx.bypassBlocker = vx.leaderVeh;
            vx.deadlockUntil = now + 12000;
            lg << "  nose to nose: going round it\n";
        }
        vx.memObstacle = OBSTACLE_NONE;
        vx.memLeaderVeh = nullptr;
        deadlockBreakCount++;
    }
}

static std::unordered_map<CVehicle*, unsigned int> brokenSince;
static void RemoveBrokenDown() {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    if (frameCounter % 30 != 0) return;
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v || v->m_nCreatedBy != RANDOM_VEHICLE || (v->m_pDriver && v->m_pDriver->IsPlayer())) continue;
        // Also left without a driver in the road (the driver ran off after a crash): it was driving (it has a route node,
        // parked cars don't). Cars kept hitting one at 45 km/h
        bool abandoned = !v->m_pDriver && !v->m_autoPilot.m_currentAddress.IsEmpty() && GetNode(v->m_autoPilot.m_currentAddress);
        bool broken = (v->m_fHealth < 250.0f || v->m_nStatus == STATUS_WRECKED || abandoned) &&
            v->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS < 0.5f;
        if (!broken) { brokenSince.erase(v); continue; }
        auto it = brokenSince.find(v);
        if (it == brokenSince.end()) { brokenSince[v] = now; continue; }
        bool outOfSight = !v->GetIsOnScreen() && (v->GetPosition() - TheCamera.GetPosition()).Magnitude() >= 40.0f;
        // Holding a queue for 45 s (someone stopped right behind it): removed even in sight. An abandoned car on the freeway
        // held the test car for minutes, in front of the camera
        bool holdingQueue = false;
        if (!outOfSight && now - it->second >= 45000) {
            for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && !holdingQueue; k++) {
                CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                if (!o || o == v || !o->m_pDriver || o->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS > 0.5f) continue;
                CVector2D rel = (o->GetPosition() - v->GetPosition()).To2D();
                holdingQueue = rel.Magnitude() < 15.0f && CVector2D::Dot(rel, o->GetForward().To2D()) < 0.0f; // it faces us
            }
        }
        if (now - it->second < 20000 || (!outOfSight && !holdingQueue)) continue;
        brokenSince.erase(it);
        spawnRemovals.push_back(v); // removed next frame with the bad spawns
        brokenRemovedCount++;
    }
    for (auto it = brokenSince.begin(); it != brokenSince.end();) {
        if (!CPools::ms_pVehiclePool->IsObjectValid(it->first)) it = brokenSince.erase(it);
        else ++it;
    }
}

// Cars created where they'd be hit (see MatchSpawnSpeed): removed the way the game removes distant cars
// Cars on the map's collision only (race mode, generalised): the game loads the collision, the map's objects (IPLs: an
// elevated road isn't there at all far from the player) and the road data around the player only, and a car where they
// aren't fell through the road (the race AI's car at z -56, test 174139; cars made far out sank into the road). Every
// AI vehicle with physics where the collision isn't loaded is held still (frozen) until it is, and the loading is asked
// for where one of them is (one place a frame: the game keeps one such request)
static int collisionHolds = 0;
static std::unordered_map<CVehicle*, unsigned int> heldForCollision, releasedFromHold; // since when
static bool cfgHoldUntilCollision = true;
static void HoldUntilCollision() {
    if (!cfgHoldUntilCollision) return;
    CPlayerPed* player = FindPlayerPed();
    if (!player) return;
    static int rr = 0;
    CVehicle* ask = nullptr;
    int seen = 0;
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v) continue;
        const bool held = heldForCollision.count(v) > 0;
        // (only away from the player: around the player the game loads it anyway, and the check held a car there for good
        // with the traffic queued behind it, test 235450; never more than 10 s)
        const bool candidate = v->m_pDriver && !v->m_pDriver->IsPlayer() && v->m_nStatus == STATUS_PHYSICS &&
            (v->m_nVehicleSubClass == VEHICLE_AUTOMOBILE || v->m_nVehicleSubClass == VEHICLE_BIKE || v->m_nVehicleSubClass == VEHICLE_QUAD) &&
            (v->GetPosition() - player->GetPosition()).Magnitude() > 120.0f &&
            (!held || CTimer::m_snTimeInMilliseconds - heldForCollision[v] < 10000) &&
            (!releasedFromHold.count(v) || CTimer::m_snTimeInMilliseconds - releasedFromHold[v] > 30000);
        if (!candidate && !held) continue;
        const CVector at = v->GetPosition();
        const bool loaded = CColStore::HasCollisionLoaded(at, 0);
        const int handle = CPools::GetVehicleRef(v);
        if (!loaded && candidate && !held) {
            Command<COMMAND_FREEZE_CAR_POSITION>(handle, 1);
            heldForCollision[v] = CTimer::m_snTimeInMilliseconds;
            collisionHolds++;
        }
        else if (held && (loaded || !candidate)) {
            Command<COMMAND_FREEZE_CAR_POSITION>(handle, 0);
            heldForCollision.erase(v);
            releasedFromHold[v] = CTimer::m_snTimeInMilliseconds;
            continue;
        }
        if (!loaded && candidate) {
            if (seen++ == rr % std::max(1, static_cast<int>(heldForCollision.size()))) ask = v;
        }
    }
    // (vehicles gone while held)
    for (auto it = heldForCollision.begin(); it != heldForCollision.end();)
        if (!CPools::ms_pVehiclePool->IsObjectValid(it->first)) it = heldForCollision.erase(it); else ++it;
    if (releasedFromHold.size() > 200) releasedFromHold.clear();
    rr++;
    if (ask) {
        const CVector at = ask->GetPosition();
        CIplStore::AddIplsNeededAtPosn(at);
        CColStore::AddCollisionNeededAtPosn(at);
        ThePaths.SetPathsNeededAtPosition(at);
    }
}

static void RemoveBadSpawns() {
    for (CVehicle* veh : spawnRemovals) {
        if (!CPools::ms_pVehiclePool->IsObjectValid(veh) || veh->m_nCreatedBy != RANDOM_VEHICLE || veh->GetIsOnScreen()) continue;
        if (veh->m_pDriver && veh->m_pDriver->IsPlayer()) continue;
        CCarCtrl::RemoveFromInterestingVehicleList(veh);
        CWorld::Remove(veh);
        delete veh;
        spawnRemovedCount++;
    }
    spawnRemovals.clear();
}

static void CountPassRefusal(ExtendedData& xdata, int why) {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    if (now - xdata.lastPassRefusal < 3000) return;
    xdata.lastPassRefusal = now;
    passRefusals[why]++;
}

static void InitVehicle(ExtendedData& xdata, CVehicle* veh) {
    if (xdata.bInitialized || !veh->m_pDriver) return; // the driver decides the profile
    xdata.bInitialized = true;
    xdata.profile = PickProfile(veh);
    xdata.bRacer = profiles[xdata.profile].racingLogic;
    // Drivers of the same profile aren't all the same: +-6% speed, +-0.1 aggression
    float spread = std::clamp(cfgPersonalitySpread, 0.0f, 1.0f);
    xdata.speedVariation = 1.0f + CGeneral::GetRandomNumberInRange(-0.06f, 0.06f) * spread;
    xdata.aggression = std::clamp(profiles[xdata.profile].aggression + CGeneral::GetRandomNumberInRange(-0.1f, 0.1f) * spread, 0.0f, 1.0f);
    // Drivers above normal (fast, aggressive, fleeing, max performance) in ordinary cars: handbrake turns
    xdata.handbrakeCapable = cfgHandbrakeTurns && xdata.profile >= PROFILE_FAST && veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE &&
        !IsBigOrSlow(veh);
}

///////////////////////////////////////////////////////////////////////////////////////////////////
// Adaptive limits: what each vehicle model really manages to do (lateral grip in g, braking in m/s2)

struct ModelLimits {
    float grip = 0.85f;
    float decel = 7.5f;
    int samples = 0;
};
static std::unordered_map<int, ModelLimits> learnedLimits;
static std::string learnedFile;
static bool learnedDirty = false;

// The AI's sideways grip limit (g) on tarmac from the game's formula: every wheel cancels up to adhesive x tractionMult /
// 1000 of game speed per frame step, whatever the load (CAutomobile::ProcessCarWheelPair, CVehicle::ProcessWheel): 10 x
// adhesive x tractionMult m/s2
static float TarmacAdhesive() {
    static float adh = -1.0f;
    if (adh < 0.0f) {
        CColPoint cp{};
        cp.m_nSurfaceTypeA = SURFACE_WHEELBASE;
        cp.m_nSurfaceTypeB = SURFACE_TARMAC;
        adh = reinterpret_cast<SurfaceInfos_c*>(0xB79538)->GetAdhesiveLimit(&cp);
    }
    return adh;
}
static float AiGripG(CVehicle* veh) { return 10.0f * TarmacAdhesive() * veh->m_pHandlingData->m_fTractionMultiplier / GRAVITY; }

// AI ABS (proving ground): the pedal held under the point where a wheel's brake (brakeDecel x pedal x 2 x bias) passes its
// adhesion (adhesive x tractionMult / 1000 x 2 x traction bias) and locks it, and in a curve under what the curve leaves
static void ApplyAiAbs(CVehicle* veh, float& brake) {
    if (brake <= 0.0f || veh->m_nVehicleSubClass != VEHICLE_AUTOMOBILE) return;
    const tHandlingData* h = veh->m_pHandlingData;
    const float adh = TarmacAdhesive() * h->m_fTractionMultiplier / 1000.0f;
    const float bf = 2.0f * h->m_fBrakeBias, br = 2.0f - bf, tf = 2.0f * h->m_fTractionBias, tr = 2.0f - tf;
    if (h->m_fBrakeDeceleration <= 0.0f) return;
    const float lockF = bf > 0.01f ? adh * tf / (h->m_fBrakeDeceleration * bf) : 1.0f;
    const float lockR = br > 0.01f ? adh * tr / (h->m_fBrakeDeceleration * br) : 1.0f;
    float pedalMax = 0.9f * std::min(lockF, lockR);
    const float G = AiGripG(veh) * GRAVITY;
    const float speed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    const float aLat = std::abs(speed * veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS);
    if (G > 0.1f) pedalMax *= std::sqrt(std::max(1.0f - (aLat / G) * (aLat / G), 0.04f));
    CAutomobile* a = static_cast<CAutomobile*>(veh);
    bool locked = false;
    for (int w = 0; w < 4; w++) if (a->m_wheelState[w] == WHEEL_STATE_FIXED) locked = true;
    ExtendedData& x = vehExData.Get(veh);
    x.absScale = locked ? std::max(x.absScale - 0.15f, 0.3f) : std::min(x.absScale + 0.05f, 1.0f);
    if (speed > 2.0f) brake = std::min(brake, std::max(pedalMax * x.absScale, 0.05f));
}

static ModelLimits& GetModelLimits(CVehicle* veh) {
    auto it = learnedLimits.find(veh->m_nModelIndex);
    if (it != learnedLimits.end()) {
        // Never past the AI's own grip (proving ground): the learned grip came partly from the player's laps (2.6 g in an
        // Infernus, the player's load-sensitive grip); the AI's front axle gave way at ~1.6-2 g and it ran 35 m wide in a
        // junction turn taken at 2.2 g (Grove->Bayside 233409)
        if (cfgRacerGripShare > 0.0f) it->second.grip = std::min(it->second.grip, cfgRacerGripShare * AiGripG(veh));
        return it->second;
    }
    ModelLimits limits;
    limits.grip = 0.85f * std::clamp(veh->m_pHandlingData->m_fTractionMultiplier, 0.5f, 1.5f);
    return learnedLimits[veh->m_nModelIndex] = limits;
}

static void LoadLearnedLimits() {
    std::ifstream file(learnedFile);
    int model, samples;
    float grip, decel;
    while (file >> model >> grip >> decel >> samples) {
        // (up to 3 g: a player in the Infernus held 2.2-3 g through curves, race 173316; 1.6 was the old ceiling)
        learnedLimits[model] = { std::clamp(grip, 0.4f, 3.0f), std::clamp(decel, 3.0f, 12.0f), samples };
    }
    lg << "Learned limits loaded for " << learnedLimits.size() << " models\n";
}

static void SaveLearnedLimits() {
    if (!learnedDirty) return;
    std::ofstream file(learnedFile, std::ios::trunc);
    for (auto& [model, limits] : learnedLimits) {
        if (limits.samples > 0) file << model << " " << limits.grip << " " << limits.decel << " " << limits.samples << "\n";
    }
    learnedDirty = false;
}

static float GetSlipAngle(CVehicle* veh) {
    CVector2D vel = veh->m_vecMoveSpeed.To2D();
    CVector2D fwd = veh->GetForward().To2D();
    float lv = vel.Magnitude(), lf = fwd.Magnitude();
    if (lv < 0.0001f || lf < 0.0001f) return 0.0f;
    return std::acos(std::clamp(CVector2D::Dot(vel, fwd) / (lv * lf), -1.0f, 1.0f));
}

static int GetWheelStates(CVehicle* veh, eWheelState* out) {
    switch (veh->m_nVehicleSubClass) {
    case VEHICLE_AUTOMOBILE: case VEHICLE_MTRUCK: case VEHICLE_QUAD:
        for (int i = 0; i < 4; i++) out[i] = static_cast<CAutomobile*>(veh)->m_wheelState[i];
        return 4;
    case VEHICLE_BIKE: case VEHICLE_BMX:
        for (int i = 0; i < 2; i++) out[i] = static_cast<CBike*>(veh)->m_wheelState[i];
        return 2;
    default:
        return 0;
    }
}

// Grip of what the tyres are on now compared to dry tarmac (game's surface.dat tyre grip), minus rain.
// outGround is the surface alone (no rain)
static float GetSurfaceGripFactor(CVehicle* veh, float& outGround) {
    outGround = 1.0f;
    SurfaceInfos_c& surfaces = *reinterpret_cast<SurfaceInfos_c*>(0xB79538); // g_surfaceInfos
    float tarmac = surfaces.GetTyreGrip(SURFACE_TARMAC);
    if (tarmac <= 0.0f) return 1.0f;

    const CColPoint* points = nullptr;
    int numWheels = 0;
    switch (veh->m_nVehicleSubClass) {
    case VEHICLE_AUTOMOBILE: case VEHICLE_MTRUCK: case VEHICLE_QUAD:
        points = static_cast<CAutomobile*>(veh)->m_wheelColPoint; numWheels = 4; break;
    case VEHICLE_BIKE: case VEHICLE_BMX:
        points = static_cast<CBike*>(veh)->m_anWheelColPoint; numWheels = 2; break;
    default: return 1.0f;
    }

    float sum = 0.0f;
    int count = 0;
    for (int i = 0; i < numWheels; i++) {
        unsigned char surface = points[i].m_nSurfaceTypeB;
        if (surface == SURFACE_DEFAULT) continue; // wheel in the air
        sum += std::clamp(surfaces.GetTyreGrip(surface) / tarmac, 0.3f, 1.2f);
        count++;
    }
    float factor = count ? sum / count : 1.0f;
    outGround = factor;
    return factor * (1.0f - cfgRainGripLoss * std::clamp(CWeather::WetRoads, 0.0f, 1.0f));
}

// Speed factor for a damaged vehicle (and grip factor for burst tyres): it limps along until it's removed
static float GetDamageFactor(CVehicle* veh, float& outGripFactor) {
    outGripFactor = 1.0f;
    bool burst = false;
    switch (veh->m_nVehicleSubClass) {
    case VEHICLE_AUTOMOBILE: case VEHICLE_MTRUCK: case VEHICLE_QUAD:
        for (int i = 0; i < 4; i++) burst |= static_cast<CAutomobile*>(veh)->m_damageManager.GetWheelStatus(i) != 0; // burst/missing
        break;
    case VEHICLE_BIKE: case VEHICLE_BMX:
        for (int i = 0; i < 2; i++) burst |= static_cast<CBike*>(veh)->m_nWheelStatus[i] != 0;
        break;
    }
    float factor = 1.0f;
    if (veh->m_fHealth < 250.0f) factor = 0.45f;      // burning
    else if (veh->m_fHealth < 390.0f) factor = 0.6f;  // heavy smoke
    else if (veh->m_fHealth < 650.0f) factor = 0.85f; // smoke
    if (burst) {
        factor = std::min(factor, 0.45f);
        outGripFactor = 0.6f;
    }
    return factor;
}

// Learns from every frame the vehicle is driven: sliding while cornering = grip limit found,
// cornering harder than the estimate without sliding = the estimate was too low. Same for braking
static void UpdateLearnedLimits(CVehicle* veh, ExtendedData& xdata, float speed, float dt) {
    // Real acceleration of the vehicle = change of its velocity vector (not yaw rate * speed: a spinning car
    // rotates without turning). Split into along the travel direction (braking) and across it (cornering)
    CVector2D vel = veh->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
    CVector2D prevVel = xdata.prevVel;
    bool consecutive = xdata.prevSampleFrame + 1 == frameCounter;
    xdata.prevVel = vel;
    xdata.prevSpeed = speed;
    xdata.prevSampleFrame = frameCounter;
    if (!cfgAdaptiveLimits || !consecutive || dt < 0.001f) { xdata.filtLat = xdata.filtLong = 0.0f; return; }

    float v = vel.Magnitude();
    if (v < 8.0f) return;
    CVector2D dir = vel * (1.0f / v);
    CVector2D acc = (vel - prevVel) * (1.0f / dt);
    if (acc.Magnitude() > 25.0f) { xdata.filtLat = xdata.filtLong = 0.0f; return; } // impact, not driving
    // Smooth out kerbs, bumps and physics jitter (~0.1s)
    xdata.filtLat += (std::abs(CVector2D::Cross(dir, acc)) - xdata.filtLat) * 0.25f;
    xdata.filtLong += (CVector2D::Dot(acc, dir) - xdata.filtLong) * 0.25f;

    bool isBike = veh->m_nVehicleSubClass == VEHICLE_BIKE || veh->m_nVehicleSubClass == VEHICLE_BMX;
    if (veh->GetNumContactWheels() < (isBike ? 2 : 4)) return;
    if (xdata.damageFactor < 1.0f) return; // damaged handling teaches nothing about the model

    // Stored as "dry tarmac, undamaged" values; what was measured on dirt/rain is scaled back up
    float normalize = 1.0f / std::max(xdata.surfaceFactor, 0.3f);
    ModelLimits& limits = GetModelLimits(veh);
    float latG = xdata.filtLat / GRAVITY * normalize;
    float decel = -xdata.filtLong * normalize;
    float slip = GetSlipAngle(veh);
    bool learned = false;

    if (latG > 0.3f) {
        if (slip > 0.15f) { limits.grip += (latG - limits.grip) * 0.05f; learned = true; }          // sliding: that's the limit
        else if (latG > limits.grip) { limits.grip += (latG - limits.grip) * 0.02f; learned = true; } // more grip than we thought
    }

    eWheelState wheels[4];
    int numWheels = GetWheelStates(veh, wheels);
    bool locked = false;
    for (int i = 0; i < numWheels; i++) locked |= wheels[i] == WHEEL_STATE_FIXED || wheels[i] == WHEEL_STATE_SKIDDING;
    if (veh->m_fBreakPedal > 0.5f && decel > 2.0f) {
        if (locked) { limits.decel += (decel - limits.decel) * 0.05f; learned = true; }
        else if (decel > limits.decel) { limits.decel += (decel - limits.decel) * 0.02f; learned = true; }
    }

    if (learned) {
        limits.grip = std::clamp(limits.grip, 0.4f, 3.0f);
        limits.decel = std::clamp(limits.decel, 3.0f, 12.0f);
        limits.samples++;
        learnedDirty = true;
    }
}

///////////////////////////////////////////////////////////////////////////////////////////////////
// Path nodes

static bool IsAddressEmpty(const CNodeAddress& addr) {
    return addr.Region == 0xFFFF || addr.Index == 0xFFFF;
}

static CPathNode* GetNode(const CNodeAddress& addr) {
    if (IsAddressEmpty(addr) || addr.Region >= NUM_PATH_MAP_AREAS + NUM_PATH_INTERIOR_AREAS) return nullptr;
    CPathNode* nodes = ThePaths.m_pPathNodes[addr.Region];
    if (!nodes || addr.Index >= ThePaths.m_dwNumNodes[addr.Region]) return nullptr; // area not streamed in
    return &nodes[addr.Index];
}

static CVector GetNodePos(const CPathNode* node) {
    return { node->CoorsX / 8.0f, node->CoorsY / 8.0f, node->CoorsZ / 8.0f };
}

static CNodeAddress GetAdjacentNode(const CPathNode* node, const CNodeAddress& nodeAddr, int i) {
    return ThePaths.m_pNodeLinks[nodeAddr.Region][static_cast<UInt16>(node->IndexAdjacentNodes) + i];
}

// Max speed (m/s) allowed now so the vehicle can still brake to a safe speed for every curve ahead.
// Walks the AI route: previous node -> current node -> next node and then keeps following the road
// while it has no junctions (with junctions we don't know which way the AI will go).
// Car path link (navi node) of the road segment a -> b. Null if none or not streamed in
static CCarPathLink* GetLinkBetween(const CNodeAddress& a, const CPathNode* nodeA, const CNodeAddress& b) {
    if (a.Region >= NUM_PATH_MAP_AREAS || !ThePaths.m_pNaviLinks[a.Region]) return nullptr;
    for (int k = 0; k < nodeA->NumberAdjNodes; k++) {
        unsigned int idx = static_cast<UInt16>(nodeA->IndexAdjacentNodes) + k;
        if (ThePaths.m_pNodeLinks[a.Region][idx] != b) continue;
        UInt16 raw = *reinterpret_cast<const UInt16*>(&ThePaths.m_pNaviLinks[a.Region][idx]);
        if (raw == 0xFFFF) return nullptr;
        unsigned int area = raw >> 10, id = raw & 0x3FF;
        if (!ThePaths.m_pNaviNodes[area] || id >= ThePaths.m_dwNumCarPathLinks[area]) return nullptr;
        return &ThePaths.m_pNaviNodes[area][id];
    }
    return nullptr;
}

// Measured asphalt of the narrow road links (tools/road_width.py: the map's collision, every stretch): where the data's
// 5.4 m lanes are wider than the road, the cars' lanes ran over the kerb. Left/right of the link's direction, metres
static bool cfgRoadEdges = true;
static std::unordered_map<uint32_t, std::pair<float, float>> roadEdges;
static int roadEdgeFrames = 0;
static void LoadRoadEdges(const std::string& path) {
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        unsigned int area, navi;
        float l, r;
        if (ss >> area >> navi >> l >> r) roadEdges[(area << 16) | navi] = { l, r };
    }
    lg << "Road edges (measured asphalt of narrow links): " << roadEdges.size() << "\n";
}

static CCarPathLink* LinkFromAddress(const CCarPathLinkAddress& address) {
    UInt16 raw = *reinterpret_cast<const UInt16*>(&address);
    if (raw == 0xFFFF) return nullptr;
    unsigned int area = raw >> 10, id = raw & 0x3FF;
    if (area >= NUM_PATH_MAP_AREAS || !ThePaths.m_pNaviNodes[area] || id >= ThePaths.m_dwNumCarPathLinks[area]) return nullptr;
    return &ThePaths.m_pNaviNodes[area][id];
}

///////////////////////////////////////////////////////////////////////////////////////////////////
// Actuated traffic lights (like SUMO's actuated programs). The game switches every light on the map with one clock;
// here every junction with lights runs its own two-phase program: green for its cycle-1 roads, yellow, all red, green
// for the cycle-2 roads, yellow, all red. A green lasts SignalMinGreen..SignalMaxGreen s: it ends early when nobody is
// arriving on it any more (no car within SignalGap s of the stop line) and someone waits on the other roads; with nobody
// waiting there it stays green. The cars (the game's own checks and the mod's) and the poles (what's shown) all follow it
static bool cfgActuatedLights = true;
static float cfgSignalMinGreen = 7.0f, cfgSignalMaxGreen = 30.0f, cfgSignalYellow = 3.0f, cfgSignalAllRed = 1.5f, cfgSignalGap = 3.0f;
struct JunctionSignal {
    unsigned char phase = 0;            // 0 green 1, 1 yellow 1, 2 all red, 3 green 2, 4 yellow 2, 5 all red
    unsigned int phaseStart = 0, lastUpdate = 0;
    int demand[3] = {};                 // cars arriving on cycle 1/2 roads within 60 m
    bool arriving[3] = {};              // one of them within the gap time of the stop line
    unsigned int lastGreen[3] = {};     // when each cycle last had green
    // Its roads arriving with a light (of every junction joined into it): the junction's position, the direction out along
    // the road, the light's cycle
    struct Leg { CVector2D origin, dir; int cycle; float z; };
    std::vector<Leg> legs;
    bool legsKnown = false;
};
static int signalForcedCount = 0;
static std::unordered_map<uint32_t, JunctionSignal> junctionSignals;
static int signalGapOutCount = 0, signalMaxOutCount = 0, signalRestCount = 0;
static uint32_t SignalKey(const CNodeAddress& a) { return (static_cast<uint32_t>(a.Region) << 16) | a.Index; }

// Joined signals (SUMO's tls.join): the junctions of a divided avenue, or two close junctions on one road (< 35 m apart along
// it), are one controller. Separately the cross street got green at one carriageway and red at the other: cars stopped in
// the median, the next one stopped in the junction behind, and the avenue locked up (east of Grove, every few tests).
// The links between them are inside the junction: green for traffic already there while its cycle has green and through
// the clearance after it (yellow + all-red, 2 s longer for joined ones), so nobody waits in the median
static std::unordered_map<uint32_t, uint32_t> signalRepOf;                 // member junction -> its controller's key
static std::unordered_map<uint32_t, std::vector<CNodeAddress>> signalMembers;
static std::unordered_set<const CCarPathLink*> signalInternalLinks;
static int signalClusterCount = 0;
static bool JunctionHasLight(const CNodeAddress& a, CPathNode* n) {
    for (int k = 0; k < n->NumberAdjNodes; k++) {
        CCarPathLink* l = GetLinkBetween(a, n, GetAdjacentNode(n, a, k));
        // For traffic arriving here (the link between two junctions carries the light of one of them only)
        if (l && l->m_nTrafficLightState && (l->m_bTrafficLightDirection ? l->m_address == a : !(l->m_address == a))) return true;
    }
    return false;
}
static uint32_t SignalRep(const CNodeAddress& j) {
    const uint32_t key = SignalKey(j);
    auto it = signalRepOf.find(key);
    if (it != signalRepOf.end()) return it->second;
    std::vector<CNodeAddress> members{ j };
    std::vector<const CCarPathLink*> internal;
    for (size_t m = 0; m < members.size(); m++) {
        const CNodeAddress a = members[m];
        CPathNode* an = GetNode(a);
        if (!an) continue;
        for (int k = 0; k < an->NumberAdjNodes; k++) {
            CNodeAddress prevA = a, curA = GetAdjacentNode(an, a, k);
            CPathNode* prevN = an;
            CPathNode* curN = GetNode(curA);
            std::vector<const CCarPathLink*> chain;
            float len = 0.0f;
            int steps = 0;
            // Capped: two nodes at the same spot (or linked twice) never add up the 35 m, and the walk went round them
            // for ever inside the game's light check (the game froze 3 s into a test, twice)
            while (curN && steps++ < 40) {
                const CCarPathLink* l = GetLinkBetween(prevA, prevN, curA);
                if (l) chain.push_back(l);
                len += (GetNodePos(curN) - GetNodePos(prevN)).Magnitude2D();
                if (len > 35.0f || curN->NumberAdjNodes != 2) break;
                CNodeAddress nextA = GetAdjacentNode(curN, curA, 0);
                if (nextA == prevA) nextA = GetAdjacentNode(curN, curA, 1);
                prevA = curA; prevN = curN;
                curA = nextA; curN = GetNode(curA);
            }
            if (!curN || len > 35.0f || curN->NumberAdjNodes <= 2 || !JunctionHasLight(curA, curN)) continue;
            if (std::find(members.begin(), members.end(), curA) != members.end()) {
                internal.insert(internal.end(), chain.begin(), chain.end());
                continue;
            }
            if (signalRepOf.count(SignalKey(curA)) || members.size() >= 4) continue; // another controller's, or full
            members.push_back(curA);
            internal.insert(internal.end(), chain.begin(), chain.end());
        }
    }
    uint32_t repKey = key;
    for (const CNodeAddress& m : members) repKey = std::min(repKey, SignalKey(m));
    for (const CNodeAddress& m : members) signalRepOf[SignalKey(m)] = repKey;
    signalMembers[repKey] = members;
    if (members.size() > 1) {
        signalInternalLinks.insert(internal.begin(), internal.end());
        signalClusterCount++;
        if (signalClusterCount <= 20) {
            lg << "Signals joined:";
            for (const CNodeAddress& m : members) lg << " " << m.Region << ":" << m.Index;
            lg << " (" << internal.size() << " links inside)" << "\n";
        }
    }
    return repKey;
}

static void UpdateSignal(JunctionSignal& sig, const std::vector<CNodeAddress>& members, unsigned int now) {
    if (now - sig.lastUpdate < 250) return;
    sig.lastUpdate = now;
    if (members.empty()) return;
    const CNodeAddress& junction = members[0];
    sig.demand[1] = sig.demand[2] = 0;
    sig.arriving[1] = sig.arriving[2] = false;
    if (!sig.legsKnown) {
        sig.legsKnown = true;
        for (const CNodeAddress& member : members) {
            CPathNode* jn = GetNode(member);
            if (!jn) { sig.legsKnown = false; continue; }
            const CVector jp = GetNodePos(jn);
            for (int k = 0; k < jn->NumberAdjNodes; k++) {
                CNodeAddress nb = GetAdjacentNode(jn, member, k);
                CPathNode* nn = GetNode(nb);
                if (!nn) { sig.legsKnown = false; continue; } // not streamed in yet: look again later
                CVector2D d = GetNodePos(nn).To2D() - jp.To2D();
                float len = d.Magnitude();
                if (len < 0.5f) continue;
                // The road's light: on the link at the junction, or a node or two up the road (the game's own lights often
                // sit there; those roads never counted as waiting)
                CNodeAddress prevA = member, curA = nb;
                CPathNode* prevN = jn;
                CPathNode* curN = nn;
                int cycle = 0;
                for (int step = 0; step < 3 && curN; step++) {
                    CCarPathLink* link = GetLinkBetween(prevA, prevN, curA);
                    if (link && link->m_nTrafficLightState) { cycle = link->m_nTrafficLightState; break; }
                    if (curN->NumberAdjNodes != 2) break;
                    CNodeAddress nextA = GetAdjacentNode(curN, curA, 0);
                    if (nextA == prevA) nextA = GetAdjacentNode(curN, curA, 1);
                    prevA = curA; prevN = curN;
                    curA = nextA; curN = GetNode(curA);
                }
                if (cycle) sig.legs.push_back({ jp.To2D(), d * (1.0f / len), cycle, jp.z });
            }
        }
        if (!sig.legsKnown) sig.legs.clear();
    }
    // Who's waiting/arriving: by where it is (the road it's on, the one whose direction from its junction is closest to
    // it) and that it's heading for the junction. By the cars' next node, the ones queued further back or with the light a
    // few nodes before the junction weren't counted: nobody waiting, the junction never gave them green
    for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
        CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
        if (!v || !v->m_pDriver || sig.legs.empty()) continue;
        const CVector2D vp = v->GetPosition().To2D(), vf = v->GetForward().To2D();
        int c = 0;
        float bestAcross = 12.0f, cDist = 0.0f;
        for (const auto& leg : sig.legs) {
            CVector2D rel = vp - leg.origin;
            float dist = rel.Magnitude();
            if (dist > 60.0f || dist < 3.0f || std::abs(leg.z - v->GetPosition().z) > 6.0f) continue;
            if (CVector2D::Dot(vf, rel * (1.0f / dist)) > -0.5f) continue; // not heading for the junction
            // On a road: along it from the junction and within ~3 lanes of its centre line, heading the opposite way to
            // the road's direction out (an angle cone missed cars in the outer lanes close to the stop line)
            float along = CVector2D::Dot(leg.dir, rel), across = std::abs(CVector2D::Cross(leg.dir, rel));
            if (along > 1.0f && across < bestAcross && CVector2D::Dot(vf, leg.dir) < -0.7f) {
                bestAcross = across;
                c = leg.cycle;
                cDist = dist;
            }
        }
        if (!c) continue;
        sig.demand[c]++;
        float speed = v->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
        if (speed > 1.0f && cDist < 10.0f + speed * cfgSignalGap) sig.arriving[c] = true;
    }
    const float elapsed = (now - sig.phaseStart) / 1000.0f;
    const int sub = sig.phase % 3;
    const float allRed = cfgSignalAllRed + (members.size() > 1 ? 2.0f : 0.0f); // joined: time to clear the median
    if (sub == 0) {
        const int green = sig.phase < 3 ? 1 : 2, other = 3 - green;
        sig.lastGreen[green] = now;
        if (!sig.lastGreen[other]) sig.lastGreen[other] = now;
        // Safety valve: someone waiting on the other roads with no green for MaxGreen + 15 s: switch now. A queue sat 90 s
        // at a red that should never last more than ~35 s
        if (sig.demand[other] > 0 && now - sig.lastGreen[other] > static_cast<unsigned>((cfgSignalMaxGreen + 15.0f) * 1000.0f)) {
            signalForcedCount++;
            if (signalForcedCount <= 30)
                lg << "Signal forced: junction " << junction.Region << ":" << junction.Index << " cycle " << other << " red "
                   << (now - sig.lastGreen[other]) / 1000 << " s, demand " << sig.demand[1] << "/" << sig.demand[2]
                   << ", green " << green << " for " << elapsed << " s, arriving " << sig.arriving[green] << "\n";
            sig.phase++;
            sig.phaseStart = now;
            return;
        }
        if (elapsed >= cfgSignalMinGreen && sig.demand[other] > 0 && (!sig.arriving[green] || elapsed >= cfgSignalMaxGreen)) {
            if (elapsed >= cfgSignalMaxGreen) signalMaxOutCount++;
            else signalGapOutCount++;
            sig.phase++;
            sig.phaseStart = now;
        }
        else if (elapsed >= cfgSignalMaxGreen && sig.demand[other] == 0 && now - sig.phaseStart < 250 + static_cast<unsigned>(cfgSignalMaxGreen * 1000))
            signalRestCount++;
    }
    else if ((sub == 1 && elapsed >= cfgSignalYellow) || (sub == 2 && elapsed >= allRed)) {
        sig.phase = (sig.phase + 1) % 6;
        sig.phaseStart = now;
    }
}

static JunctionSignal& SignalOf(const CNodeAddress& junction) {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    const uint32_t key = SignalRep(junction);
    auto it = junctionSignals.find(key);
    if (it == junctionSignals.end()) {
        JunctionSignal sig;
        sig.phase = (key & 1) ? 3 : 0; // neighbours not all switching together
        sig.phaseStart = now;
        it = junctionSignals.emplace(key, sig).first;
    }
    UpdateSignal(it->second, signalMembers[key], now);
    return it->second;
}

static eLightColor SignalColor(const CNodeAddress& junction, int cycle) {
    const JunctionSignal& sig = SignalOf(junction);
    const int green = sig.phase < 3 ? 1 : 2, sub = sig.phase % 3;
    if (cycle != green) return LIGHT_RED;
    return sub == 0 ? LIGHT_GREEN : (sub == 1 ? LIGHT_YELLOW : LIGHT_RED);
}

// A light on a link inside a joined junction (the median): always green. Whoever is there came in through a stop line on
// its green; who goes first in there is the drivers' business (already in the junction first). It used to follow the
// link's own road's cycle: at J8 (Av. B ends, U-turns over the median of Rua x=500) the U-turners came in on Av. B's green
// and met the median's red (Rua x=500's cycle), stopped in the median and the queue behind them stood in the junction
static eLightColor SignalColorForLink(const CCarPathLink* link, const CNodeAddress& junction, int cycle) {
    if (!signalInternalLinks.empty() && signalInternalLinks.count(link)) return LIGHT_GREEN;
    return SignalColor(junction, cycle);
}

static unsigned char GlobalLightForCars(int cycle) {
    return cycle == 1 ? plugin::CallAndReturn<unsigned char, 0x49D2D0>()   // CTrafficLights::LightForCars1
                      : plugin::CallAndReturn<unsigned char, 0x49D310>();  // CTrafficLights::LightForCars2
}

// The game's checks (ShouldCarStopForLight and two more, all with the vehicle in esi and the link in edi): the light of
// the junction the link's light belongs to
static unsigned char __cdecl SignalForVehicleLink(int cycle, CVehicle* veh, CCarPathLink* link) {
    if (!cfgActuatedLights || !veh || !link) return GlobalLightForCars(cycle);
    CNodeAddress junction;
    if (link->m_bTrafficLightDirection) junction = link->m_address;
    else {
        // The other end of the link: of the vehicle's nodes, the junction that isn't the link's own node, nearest to it
        const CAutoPilot& ap = veh->m_autoPilot;
        const CVector2D lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        float best = 60.0f;
        for (const CNodeAddress& c : { ap.m_startingRouteNode, ap.m_currentAddress, ap.field_8 }) {
            CPathNode* n = GetNode(c);
            if (!n || c == link->m_address || n->NumberAdjNodes <= 2) continue;
            float d = (GetNodePos(n).To2D() - lp).Magnitude();
            if (d < best) { best = d; junction = c; }
        }
    }
    if (junction.IsEmpty()) return GlobalLightForCars(cycle);
    return static_cast<unsigned char>(SignalColorForLink(link, junction, cycle));
}
static void __declspec(naked) SignalVehicle1() { __asm { push edi
                                                          push esi
                                                          push 1
                                                          call SignalForVehicleLink
                                                          add esp, 12
                                                          ret } }
static void __declspec(naked) SignalVehicle2() { __asm { push edi
                                                          push esi
                                                          push 2
                                                          call SignalForVehicleLink
                                                          add esp, 12
                                                          ret } }

// The poles (CTrafficLights::DisplayActualLight, the light in esi): the junction they stand at, by its cycle (the pole's
// facing: north-south 1, west-east 2). Junctions with lights found once, the pole's junction remembered
static std::vector<CNodeAddress> signalJunctions;
static std::unordered_map<CEntity*, CNodeAddress> poleJunction;
static unsigned char __cdecl SignalForPole(int cycle, CEntity* pole) {
    auto original = [cycle]() {
        return cycle == 1 ? plugin::CallAndReturn<unsigned char, 0x49D350>() : plugin::CallAndReturn<unsigned char, 0x49D3A0>();
    };
    if (!cfgActuatedLights || !pole) return original();
    if (signalJunctions.empty()) {
        for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) {
            if (!ThePaths.m_pPathNodes[a]) continue;
            for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[a]; i++) {
                CNodeAddress addr(static_cast<short>(a), static_cast<short>(i));
                CPathNode* n = GetNode(addr);
                if (!n || n->NumberAdjNodes <= 2) continue;
                for (int k = 0; k < n->NumberAdjNodes; k++) {
                    CCarPathLink* l = GetLinkBetween(addr, n, GetAdjacentNode(n, addr, k));
                    if (l && l->m_nTrafficLightState) { signalJunctions.push_back(addr); break; }
                }
            }
        }
    }
    auto it = poleJunction.find(pole);
    if (it == poleJunction.end()) {
        CNodeAddress best;
        float bestD = 35.0f;
        const CVector2D pp = pole->GetPosition().To2D();
        for (const CNodeAddress& j : signalJunctions) {
            CPathNode* n = GetNode(j);
            if (!n) continue;
            float d = (GetNodePos(n).To2D() - pp).Magnitude();
            if (d < bestD) { bestD = d; best = j; }
        }
        it = poleJunction.emplace(pole, best).first;
    }
    if (it->second.IsEmpty()) return original();
    return static_cast<unsigned char>(SignalColor(it->second, cycle));
}
static void __declspec(naked) SignalPole1() { __asm { push esi
                                                       push 1
                                                       call SignalForPole
                                                       add esp, 8
                                                       ret } }
static void __declspec(naked) SignalPole2() { __asm { push esi
                                                       push 2
                                                       call SignalForPole
                                                       add esp, 8
                                                       ret } }

// Traffic light that a vehicle going towards node 'towards' sees on this link (same test as
// CTrafficLights::ShouldCarStopForLight @ 0x49D610); the junction is the one it's going towards
static eLightColor GetLinkLightColor(const CCarPathLink* link, const CNodeAddress& towards) {
    if (!link->m_nTrafficLightState) return LIGHT_NONE;
    bool appliesToUs = link->m_bTrafficLightDirection ? (link->m_address == towards) : (link->m_address != towards);
    if (!appliesToUs) return LIGHT_NONE;
    if (cfgActuatedLights) return SignalColorForLink(link, towards, link->m_nTrafficLightState);
    unsigned char color = GlobalLightForCars(link->m_nTrafficLightState);
    return color <= LIGHT_RED ? static_cast<eLightColor>(color) : LIGHT_RED;
}

static bool DrivingStyleObeysLights(eCarDrivingStyle style) {
    return style == DRIVINGSTYLE_STOP_FOR_CARS || style == DRIVINGSTYLE_SLOW_DOWN_FOR_CARS || style == 5 || style == 6;
}

// Fast curves (long, wide, usually banked): taken with more of the grip, up to FastCurveGripBoost x for curves good for
// 110 km/h and more; curves under 60 km/h as before. Fast curves were braked far below what the car could do
static float cfgFastCurveGripBoost = 1.7f;
static float cfgHighwayGapFactor = 0.3f;
static float cfgCityGapFactor = 0.7f;     // following time gap elsewhere, x the profile's  // following time gap on freeways/fast roads, x the profile's
// Lateral g the vehicle being driven can take before it tips over (see GetRollGrip): the fast-curve boost never goes past it
static float curRollGrip = 1000.0f;
// Racing drivers already use the grip the model has shown: the fast-curve boost never takes them past it (it took the
// Infernus to ~2.6 g in a 200 km/h curve that it could take at ~2.1: off a bridge, test 172005)
static float curGripCeiling = 1000.0f;
// The turn each model really makes, measured in the game (UpdateSteerModel): steering angle d gives the curvature
// k = tan(d) / (L + K v^2), L the effective wheelbase (low speed), K the understeer gradient (the radius opening up with
// speed). The geometric model (the wheelbase, no understeer) said a tall soft SUV could take an interchange loop at
// 100+ km/h: the Sandking ran wide off it into the pit under the overpass. For the vehicle being processed (0: not known)
static bool cfgSteerModel = true;
static bool cfgSteerRateLimit = true;
static bool cfgLaneKeep = true;
// The game moves every AI car one lane left or right at random every 4-7 nodes on straight stretches (PickNextNode*:
// 0x427655, 0x42E962, and 1 in 4 nodes at 0x427C7C). With the denser nodes that was a lane every few seconds, and the
// mod's keep-right moved it back: cars drifting a lane and back (284 "back to the right" in 6 min on an empty map,
// test 162908). The mod already makes every lane change (keep right, overtakes, the route's lane), so those are off
static bool cfgNoRandomLaneChanges = true;
static int steerRateLimitedFrames = 0;
// Lane changes as driven ([0] moving over, [1] overtaking): indicator time before, planned, time to really be in the
// new lane (0.15 lanes), how many never got there before the change ended, the angle to the road and the sideways g
static int lcCount[2], lcArrived[2];
static double lcSignalS[2], lcPlannedS[2], lcArriveS[2], lcAngleDeg[2], lcLatG[2];
static float lcMaxAngleDeg[2], lcMaxLatG[2];
// Why the limit didn't apply at speed: 0 not the frame after, 1 handbrake turn, 2 sliding, 3 braking hard, 4 just hit
static int steerRateExempt[5] = {};
static float curSteerL = 0.0f, curSteerK = 0.0f;
// The steering the game allows at a speed (CCarCtrl::FindMaxSteerAngle, 0x427FE0): min(0.7, 0.9 - v) in game units
// (v/50 m/s) up to 35 m/s, 0.2 above
static float MaxSteerAt(float v) {
    const float g = v / GAME_SPEED_TO_MPS;
    return g <= 0.7f ? std::min(0.7f, 0.9f - g) : 0.2f;
}
// Highest speed whose curvature the steering can still make, with 15% to spare (the car's measured turn)
static float SteerSpeedFor(float curvature) {
    if (curvature < 1e-4f || curSteerL <= 0.0f) return 1000.0f;
    auto ok = [curvature](float v) { return curvature * (curSteerL + curSteerK * v * v) <= 0.85f * std::tan(MaxSteerAt(v)); };
    float lo = 3.0f, hi = 90.0f;
    if (!ok(lo)) return lo;
    if (ok(hi)) return hi;
    for (int i = 0; i < 20; i++) {
        const float mid = (lo + hi) * 0.5f;
        if (ok(mid)) lo = mid; else hi = mid;
    }
    return lo;
}
static int steerLimitedCurves = 0;
static float CurveSpeedFor(float grip, float curvature) {
    float v = std::sqrt(grip * GRAVITY / curvature);
    float t = std::clamp((v - 60.0f / 3.6f) / ((110.0f - 60.0f) / 3.6f), 0.0f, 1.0f);
    float boosted = grip * (1.0f + (cfgFastCurveGripBoost - 1.0f) * t);
    const float gripSpeed = std::sqrt(std::min({ boosted, std::max(curRollGrip, grip), std::max(curGripCeiling, grip) }) * GRAVITY / curvature);
    // Not faster than the steering can turn it (the grip boost knew nothing of understeer)
    if (cfgSteerModel && curSteerL > 0.0f) {
        const float steerSpeed = SteerSpeedFor(curvature);
        if (steerSpeed < gripSpeed) { steerLimitedCurves++; return steerSpeed; }
    }
    return gripSpeed;
}

// Rollover: tall vehicles tip over before their tyres slide (the cement truck rolled in a curve at 133 km/h). Static
// stability factor: half the track (the wheels' suspension lines) over the height of the centre of mass above the
// ground (handling), 75% of it. Cars ~1.5 g (no limit in practice), trucks ~0.6 g. Per model
static std::unordered_map<int, float> rollGrips;
static float GetRollGrip(CVehicle* veh) {
    auto it = rollGrips.find(veh->m_nModelIndex);
    if (it != rollGrips.end()) return it->second;
    float rg = 1000.0f;
    CColModel* col = veh->GetColModel();
    if (col && col->m_pColData && col->m_pColData->m_nNumLines >= 4 && col->m_pColData->m_pLines && veh->m_pHandlingData) {
        float halfTrack = 0.0f, ground = 1000.0f;
        for (int i = 0; i < 4; i++) {
            halfTrack = std::max(halfTrack, std::abs(col->m_pColData->m_pLines[i].m_vecStart.x));
            ground = std::min(ground, col->m_pColData->m_pLines[i].m_vecEnd.z);
        }
        float height = veh->m_pHandlingData->m_vecCentreOfMass.z - ground;
        if (halfTrack > 0.3f && height > 0.2f) rg = 0.75f * halfTrack / height;
        // Only tall vehicles (trucks, buses, vans: < 0.65 g). Ordinary cars came out at 0.77-0.86 g and that capped their
        // fast curves, but GTA's cars don't tip over in curves
        if (rg >= 0.65f) rg = 1000.0f;
        lg << "Rollover limit model " << veh->m_nModelIndex << ": " << rg << " g (half track " << halfTrack << " m, centre of mass "
           << height << " m above the ground)\n";
    }
    rollGrips[veh->m_nModelIndex] = rg;
    return rg;
}

// Max speed (m/s) through a corner of 'angle' radians whose road segments around it are lenIn and lenOut long
static float CornerSpeed(float angle, float lenIn, float lenOut, float grip, float& outHalfLen) {
    // Arc tangent to both segments at their midpoints (where the AI's car path links are)
    outHalfLen = 0.5f * std::min(lenIn, lenOut);
    if (angle < 0.0175f) return 1000.0f; // < 1 degree, straight
    float radius = outHalfLen / std::tan(angle * 0.5f);
    // No fast-curve boost here: sharp corners between two nodes are ramps and junction turns (a car took an off-ramp at
    // 115 km/h with the boost and went over the edge)
    return std::sqrt(grip * GRAVITY * radius);
}

static float TurnAngle(const CVector& a, const CVector& b, const CVector& c, float& lenIn, float& lenOut) {
    CVector2D in = (b - a).To2D();
    CVector2D out = (c - b).To2D();
    lenIn = in.Magnitude();
    lenOut = out.Magnitude();
    if (lenIn < 0.5f || lenOut < 0.5f) return 0.0f;
    return std::acos(std::clamp(CVector2D::Dot(in, out) / (lenIn * lenOut), -1.0f, 1.0f));
}

// Lanes a vehicle going towards node 'towards' has on this link (same rule as CCarCtrl::PickNextNodeRandomly)
static int LanesToward(const CCarPathLink* link, const CNodeAddress& towards) {
    return link->m_address == towards ? link->m_nNumLeftLanes : link->m_nNumRightLanes;
}

// Distance (m) along the road from the vehicle to the next junction ahead, following nodes with 2 links. Up to 'maxDist'
static float DistToJunctionAhead(CVehicle* veh, float maxDist) {
    const CAutoPilot& ap = veh->m_autoPilot;
    CNodeAddress prevAddr = ap.m_currentAddress, addr = ap.m_startingRouteNode;
    CPathNode* node = GetNode(addr);
    if (!node) return maxDist;
    float dist = (GetNodePos(node) - veh->GetPosition()).Magnitude2D();
    for (int n = 0; n < 40 && dist < maxDist; n++) {
        if (node->NumberAdjNodes != 2) return dist;
        CNodeAddress next = GetAdjacentNode(node, addr, 0);
        if (next == prevAddr) next = GetAdjacentNode(node, addr, 1);
        CPathNode* nextNode = GetNode(next);
        if (!nextNode) return maxDist; // not streamed in: far
        dist += (GetNodePos(nextNode) - GetNodePos(node)).Magnitude2D();
        prevAddr = addr; addr = next; node = nextNode;
    }
    return std::min(dist, maxDist);
}

// Type of the road segment current node -> next node of the AI route. The speed class of the path nodes (0 = slow road,
// 1 = normal, 2 = freeway; the game makes traffic 0.65x / 1x / 2.3x faster with it, CCarCtrl::FindSpeedMultiplierWithSpeedFromNodes
// @ 0x424130) tells freeways; then the number of lanes tells fast roads, avenues and streets, and the distance between
// junctions tells a rural road from a city street
static eRoadType GetRoadType(CVehicle* veh, float groundGrip, float& outDistToJunction) {
    const CAutoPilot& ap = veh->m_autoPilot;
    outDistToJunction = 1000.0f;
    CPathNode* curr = GetNode(ap.m_currentAddress);
    CPathNode* next = GetNode(ap.m_startingRouteNode);
    if (!curr || !next) return ROAD_UNKNOWN;
    if (groundGrip < 0.85f) return ROAD_DIRT; // tyres on dirt/grass/sand
    if (curr->InteriorNode || next->InteriorNode) return ROAD_NARROW;

    // Lower class of both ends, so we're already slower when the segment leads to a slower road
    int nodeClass = std::min(curr->Speed, next->Speed);
    CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode);
    int lanes = link ? LanesToward(link, ap.m_startingRouteNode) : 1;
    int oncoming = link ? (link->m_address == ap.m_startingRouteNode ? link->m_nNumRightLanes : link->m_nNumLeftLanes) : 1;

    if (nodeClass >= 2) return ROAD_HIGHWAY;
    if (lanes + oncoming <= 1) return ROAD_NARROW; // single lane: alleys, ramps, service roads
    if (nodeClass == 0) return lanes >= 2 ? ROAD_STREET : ROAD_NARROW;
    if (lanes >= 3) return ROAD_FAST;
    if (lanes >= 2) return ROAD_AVENUE;
    outDistToJunction = DistToJunctionAhead(veh, cfgRuralJunctionDist);
    return outDistToJunction >= cfgRuralJunctionDist ? ROAD_RURAL : ROAD_STREET;
}

// How much harder than on a street drivers accelerate on this type of road
static float RoadAccelFactor(eRoadType type) {
    switch (type) {
    case ROAD_HIGHWAY: return cfgAccelHighway;
    case ROAD_FAST: return cfgAccelFastRoad;
    case ROAD_RURAL: return cfgAccelRural;
    case ROAD_AVENUE: return cfgAccelAvenue;
    case ROAD_NARROW: return cfgAccelNarrow;
    case ROAD_DIRT: return cfgAccelDirt;
    default: return 1.0f;
    }
}

// Speed (m/s) a normal driver keeps on this type of road
static float GetRoadSpeed(eRoadType type) {
    switch (type) {
    case ROAD_DIRT: return cfgRoadSpeedDirt / MPS_TO_KMH;
    case ROAD_NARROW: return cfgRoadSpeedNarrow / MPS_TO_KMH;
    case ROAD_STREET: return cfgRoadSpeedStreet / MPS_TO_KMH;
    case ROAD_RURAL: return cfgRoadSpeedRural / MPS_TO_KMH;
    case ROAD_AVENUE: return cfgRoadSpeedAvenue / MPS_TO_KMH;
    case ROAD_FAST: return cfgRoadSpeedFastRoad / MPS_TO_KMH;
    case ROAD_HIGHWAY: return cfgRoadSpeedHighway / MPS_TO_KMH;
    default: return 1000.0f;
    }
}

static int routesThisFrame = 0;     // route searches are spread over frames
static int routeSearchCount = 0, routeFailCount = 0, offRouteCount = 0;
static long long routeExpansionsTotal = 0;   // A* steps, all searches
static float modFrameMsMax = 0.0f;          // the mod's longest frame (ms)
static int modSlowFrames = 0;                // frames where the mod took over 50 ms
static int routeIncompleteCount = 0;         // searches that didn't reach the destination (route to the closest point)
static int routeExpansionsFrame = 0;         // this frame
// Why vehicles leave their route (AutoTest): no exit planned for that junction, the game took another exit than the
// planned one, the node wasn't a junction (the route didn't match the road)
static int offRouteNoPlan = 0, offRouteRejected = 0, offRouteNotJunction = 0, seqPlanApplied = 0, seqNoPlan = 0;

///////////////////////////////////////////////////////////////////////////////////////////////////
// Lane change board: how the drivers talk to each other. Before signalling, a driver asks for the piece of road its lane
// change will use (from a bit behind it to where it'll be when it's done, across its lane and the target one). It's
// granted only if no other granted request overlaps it: two cars never go for the same space, and when one has already
// started passing a truck the one ahead of it waits until it has gone by. Held while signalling and changing

struct LaneReservation {
    CVehicle* veh;
    CVector2D center, axis;    // oriented rectangle on the road
    float halfLen, halfWid, z;
    unsigned int expires;
    float priority = 0.0f;     // who needs that space more (see LanePriority)
    bool committed = false;    // already moving over: nobody takes it away
};
static std::vector<LaneReservation> laneBoard;
static int boardGranted = 0, boardDenied = 0, boardDeniedAttempts = 0; // denied: every request; attempts: once per wait
static int boardPreempted = 0;  // a signalling driver gave its space to one that needed it more
static std::vector<CVehicle*> boardEvicted; // told to give up their signalled lane change (read by UpdateLanes)

static bool ReservationsOverlap(const LaneReservation& a, const LaneReservation& b) {
    if (std::abs(a.z - b.z) > 4.0f) return false; // another level
    const CVector2D axes[4] = { a.axis, CVector2D(-a.axis.y, a.axis.x), b.axis, CVector2D(-b.axis.y, b.axis.x) };
    const CVector2D d = b.center - a.center;
    for (const CVector2D& ax : axes) {
        float ra = a.halfLen * std::abs(CVector2D::Dot(a.axis, ax)) + a.halfWid * std::abs(CVector2D::Dot(CVector2D(-a.axis.y, a.axis.x), ax));
        float rb = b.halfLen * std::abs(CVector2D::Dot(b.axis, ax)) + b.halfWid * std::abs(CVector2D::Dot(CVector2D(-b.axis.y, b.axis.x), ax));
        if (std::abs(CVector2D::Dot(d, ax)) > ra + rb) return false;
    }
    return true;
}

static void PruneLaneBoard() {
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    laneBoard.erase(std::remove_if(laneBoard.begin(), laneBoard.end(), [&](const LaneReservation& r) {
        return now >= r.expires || !CPools::ms_pVehiclePool->IsObjectValid(r.veh);
    }), laneBoard.end());
}

// Two drivers want the same space: the one that needs it more gets it. A driver only signalling (not moving over yet)
// with a clearly lower priority gives it up; one already moving over keeps it
static bool RequestLaneSpace(const LaneReservation& request) {
    PruneLaneBoard();
    for (const LaneReservation& r : laneBoard) {
        if (r.veh == request.veh || !ReservationsOverlap(r, request)) continue;
        if (r.committed || request.priority < r.priority + 1.0f) { boardDenied++; return false; }
    }
    // Ours: the lower-priority ones in the way give up
    for (auto it = laneBoard.begin(); it != laneBoard.end();) {
        if (it->veh != request.veh && ReservationsOverlap(*it, request)) {
            boardEvicted.push_back(it->veh);
            boardPreempted++;
            it = laneBoard.erase(it);
        }
        else ++it;
    }
    laneBoard.erase(std::remove_if(laneBoard.begin(), laneBoard.end(), [&](const LaneReservation& r) { return r.veh == request.veh; }),
        laneBoard.end());
    laneBoard.push_back(request);
    boardGranted++;
    return true;
}

static void HoldLaneSpace(CVehicle* veh, unsigned int until) {
    for (LaneReservation& r : laneBoard) if (r.veh == veh) r.expires = until;
}

static void CommitLaneSpace(CVehicle* veh) {
    for (LaneReservation& r : laneBoard) if (r.veh == veh) r.committed = true;
}

static bool TakeBoardEviction(CVehicle* veh) {
    auto it = std::find(boardEvicted.begin(), boardEvicted.end(), veh);
    if (it == boardEvicted.end()) return false;
    boardEvicted.erase(it);
    return true;
}

static void ReleaseLaneSpace(CVehicle* veh) {
    laneBoard.erase(std::remove_if(laneBoard.begin(), laneBoard.end(), [&](const LaneReservation& r) { return r.veh == veh; }),
        laneBoard.end());
}

// Roads the game itself leaves unused (switched off in the map data: dirt roads, country tracks) count as roads too;
// roads a mission/the story switched off (bridges to locked islands, roadblocks) don't
static bool cfgUseUnusedRoads = true;
static bool IsUsableCarNode(const CNodeAddress& addr, CPathNode* node) {
    return node && addr.Region < NUM_PATH_MAP_AREAS && addr.Index < ThePaths.m_dwNumVehicleNodes[addr.Region] &&
        (!node->SwitchedOff || (cfgUseUnusedRoads && node->SwitchedOffOriginal)) && !node->WaterNode && !node->InteriorNode;
}

// Speed (m/s) a route "thinks" a road segment has. Narrow roads are made look slower than they are (single lane each
// way x2, slow roads x3), so routes stay on the roads with 2+ lanes and leave them only when they must
static float RouteEdgeSpeed(const CPathNode* a, const CPathNode* b, int lanes) {
    int cls = std::min(a->Speed, b->Speed);
    if (cls >= 2) return 110.0f / MPS_TO_KMH;
    if (cls == 0) return 10.0f / MPS_TO_KMH;
    return (lanes >= 3 ? 90.0f : (lanes == 2 ? 70.0f : 25.0f)) / MPS_TO_KMH;
}

// A node on a road with 2+ lanes in one direction (freeways, avenues)
static bool IsWideRoadNode(const CNodeAddress& addr, CPathNode* node) {
    for (int k = 0; k < node->NumberAdjNodes; k++) {
        CNodeAddress other = GetAdjacentNode(node, addr, k);
        CCarPathLink* link = GetLinkBetween(addr, node, other);
        if (link && (link->m_nNumLeftLanes >= 2 || link->m_nNumRightLanes >= 2)) return true;
    }
    return false;
}

// A random destination among the road nodes loaded (the game only has the roads around the player): most drivers
// (DestinationWideRoads %) go somewhere on a road with 2+ lanes 1.2-2.5 km away, preferably a freeway; the others
// anywhere 0.8-2 km away (so there's traffic leaving the big roads too)
static void PickDestination(ExtendedData& xdata, CVehicle* veh) {
    const CVector pos = veh->GetPosition();
    CNodeAddress best;
    float bestScore = -1.0f;
    int loaded[NUM_PATH_MAP_AREAS], numLoaded = 0;
    for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) if (ThePaths.m_pPathNodes[a] && ThePaths.m_dwNumVehicleNodes[a] > 0) loaded[numLoaded++] = a;
    const bool wide = static_cast<int>(CGeneral::GetRandomNumberInRange(0, 100)) < cfgDestinationWideRoads;
    // (only roads it can get to: its own road network, the game's flood fill group; the test town is one apart)
    CPathNode* here = GetNode(veh->m_autoPilot.m_currentAddress);
    const int group = here ? here->Group : -1;
    const float minDist = wide ? 1200.0f : 800.0f, maxDist = wide ? 2500.0f : 2000.0f;
    for (int t = 0; t < 120 && numLoaded > 0; t++) {
        int area = loaded[CGeneral::GetRandomNumberInRange(0, numLoaded)];
        CNodeAddress addr(static_cast<short>(area), static_cast<short>(CGeneral::GetRandomNumberInRange(0, static_cast<int>(ThePaths.m_dwNumVehicleNodes[area]))));
        CPathNode* node = GetNode(addr);
        if (!IsUsableCarNode(addr, node) || node->NumberAdjNodes < 2) continue;
        if (group >= 0 && node->Group != group) continue;
        bool isWide = node->Speed >= 2 || IsWideRoadNode(addr, node);
        float dist = (GetNodePos(node) - pos).Magnitude2D();
        if (dist < 150.0f) continue; // "arrived" at once: a new pick every frame
        float score = std::min(dist, maxDist) / maxDist;
        if (dist >= minDist && dist <= maxDist) score += 2.0f;
        if (wide && isWide) score += node->Speed >= 2 ? 4.0f : 3.0f;
        // Ahead of it: on one-way roads (freeways) a destination behind is far or unreachable
        CVector2D dir = (GetNodePos(node) - pos).To2D();
        if (dist > 1.0f && CVector2D::Dot(dir * (1.0f / dist), veh->GetForward().To2D()) > 0.3f) score += 1.5f;
        score += CGeneral::GetRandomNumberInRange(0.0f, 0.5f);
        if (score > bestScore) { bestScore = score; best = addr; }
    }
    xdata.hasDestination = !best.IsEmpty();
    xdata.destNode = best;
    if (CPathNode* node = GetNode(best)) xdata.destination = GetNodePos(node).To2D();
    xdata.destinationTime = CTimer::m_snTimeInMilliseconds;
    xdata.route.clear();
    xdata.routeComplete = false;
    xdata.planCount = 0; // plans were made for the old destination
}

// A* from the node the vehicle is heading to, to its destination. Cost = travel time (by road type) + turns
// (left 8 s, right 3 s, no U-turns), only legal directions. When the destination isn't reachable through the loaded
// roads, the route goes to the explored node closest to it, and is calculated again when it gets there
static bool CalculateRoute(CVehicle* veh, ExtendedData& xdata) {
    const CAutoPilot& ap = veh->m_autoPilot;
    xdata.route.clear();
    xdata.routePos = 0;
    xdata.routeComplete = false;
    xdata.routeTime = CTimer::m_snTimeInMilliseconds;
    // Off the route (the game took another exit): the roads of the old route are cheaper, so the new one goes back to
    // it unless another way is clearly better (it used to plan from scratch: a fast driver ended up crossing Las Venturas)
    std::unordered_set<uint64_t> oldEdges;
    for (size_t i = 0; i + 1 < xdata.oldRoute.size(); i++) {
        const CNodeAddress& a = xdata.oldRoute[i];
        const CNodeAddress& b = xdata.oldRoute[i + 1];
        oldEdges.insert((static_cast<uint64_t>((a.Region << 16) | a.Index) << 32) | static_cast<uint32_t>((b.Region << 16) | b.Index));
    }
    xdata.oldRoute.clear();
    CPathNode* fromNode = GetNode(ap.m_currentAddress);
    CPathNode* startNode = GetNode(ap.m_startingRouteNode);
    CPathNode* goalNode = GetNode(xdata.destNode);
    if (!fromNode || !startNode || (!goalNode && !xdata.fixedDestination)) return false;
    routeSearchCount++;
    // A far destination (roads not loaded there yet): the route goes as close to it as the loaded roads allow
    const CVector goalPos = goalNode ? GetNodePos(goalNode) : CVector(xdata.destination.x, xdata.destination.y, 0.0f);
    auto key = [](const CNodeAddress& a) { return (static_cast<uint32_t>(a.Region) << 16) | a.Index; };
    auto addrOf = [](uint32_t k) { return CNodeAddress(static_cast<short>(k >> 16), static_cast<short>(k & 0xFFFF)); };
    struct Rec { float g; uint32_t parent; bool closed; };
    std::unordered_map<uint32_t, Rec> recs;
    recs.reserve(16384);
    using Item = std::pair<float, uint32_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    const float heurSpeed = 110.0f / MPS_TO_KMH;

    const uint32_t fromKey = key(ap.m_currentAddress), startKey = key(ap.m_startingRouteNode);
    const uint32_t goalKey = goalNode ? key(xdata.destNode) : 0xFFFFFFFE;
    recs[fromKey] = { 0.0f, 0xFFFFFFFF, true };
    recs[startKey] = { 0.0f, fromKey, false };
    open.push({ (GetNodePos(startNode) - goalPos).Magnitude2D() / heurSpeed, startKey });
    uint32_t bestKey = startKey;
    float bestH = 1e9f;
    int expansions = 0;
    bool found = false;
    uint32_t goalHit = goalKey;
    // Random destinations: 30000 steps (any reachable place within 2.5 km takes far fewer; an unreachable one took the
    // whole 200000 every time). The test car's fixed destination keeps the full search
    const int maxExpansions = xdata.fixedDestination ? 200000 : 30000;
    struct CountSteps { int& n; ~CountSteps() { routeExpansionsTotal += n; routeExpansionsFrame += n; } } countSteps{ expansions };
    while (!open.empty() && expansions < maxExpansions) {
        uint32_t k = open.top().second;
        open.pop();
        Rec& rec = recs[k];
        if (rec.closed) continue;
        rec.closed = true;
        expansions++;
        CNodeAddress addr = addrOf(k);
        CPathNode* node = GetNode(addr);
        if (!node) continue;
        CVector nodePos = GetNodePos(node);
        float h = (nodePos - goalPos).Magnitude2D();
        if (h < bestH) { bestH = h; bestKey = k; }
        if (k == goalKey || (xdata.goalRadius > 0.0f && h < xdata.goalRadius && (!xdata.goalFreeway || node->Speed >= 2))) {
            found = true;
            goalHit = k;
            break;
        }
        CPathNode* parent = rec.parent != 0xFFFFFFFF ? GetNode(addrOf(rec.parent)) : nullptr;
        float g = rec.g;
        uint32_t parentKey = rec.parent;
        for (int n = 0; n < node->NumberAdjNodes; n++) {
            CNodeAddress nb = GetAdjacentNode(node, addr, n);
            uint32_t nk = key(nb);
            if (nk == parentKey) continue; // no U-turns
            CPathNode* nbNode = GetNode(nb);
            if (!IsUsableCarNode(nb, nbNode) || (nbNode->NumberAdjNodes <= 1 && nk != goalKey)) continue;
            // "Don't wander here" roads too (the game's random wandering avoids them, the route's exit is forced: see
            // ForceRouteExit). Not into nodes with a special function (parking, valet, nightclub, deliveries, drive-through)
            if (!cfgUseUnusedRoads && nbNode->DontWanderHere && !node->DontWanderHere && nk != goalKey) continue;
            if (nbNode->SpecialFunction != 0 && nk != goalKey) continue;
            CCarPathLink* link = GetLinkBetween(addr, node, nb);
            int lanes = link ? LanesToward(link, nb) : 0;
            if (lanes <= 0) continue; // wrong way
            CVector nbPos = GetNodePos(nbNode);
            float len = (nbPos - nodePos).Magnitude2D();
            float cost = len / RouteEdgeSpeed(node, nbNode, lanes);
            if (!oldEdges.empty() && oldEdges.count((static_cast<uint64_t>(k) << 32) | nk)) cost *= cfgRejoinRouteFactor;
            if (parent && node->NumberAdjNodes > 2) {
                CVector2D in = (nodePos - GetNodePos(parent)).To2D(), out = (nbPos - nodePos).To2D();
                float turn = WrapAngle(CGeneral::GetATanOfXY(out.x, out.y) - CGeneral::GetATanOfXY(in.x, in.y));
                if (std::abs(turn) > 2.6f) continue;
                if (turn > 0.5f) cost += 8.0f;       // left turn: crosses the oncoming traffic
                else if (turn < -0.5f) cost += 3.0f; // right turn
            }
            auto it = recs.find(nk);
            if (it != recs.end() && (it->second.closed || it->second.g <= g + cost)) continue;
            recs[nk] = { g + cost, k, false };
            open.push({ g + cost + (nbPos - goalPos).Magnitude2D() / heurSpeed, nk });
        }
    }
    uint32_t end = found ? goalHit : bestKey;
    if (end == startKey && !found) { routeFailCount++; return false; }
    for (uint32_t k = end; k != 0xFFFFFFFF; k = recs[k].parent) {
        xdata.route.push_back(addrOf(k));
        if (xdata.route.size() > 15000) { xdata.route.clear(); routeFailCount++; return false; } // broken chain
    }
    std::reverse(xdata.route.begin(), xdata.route.end());
    xdata.routeComplete = found;
    if (!found) routeIncompleteCount++;
    xdata.planCount = 0;
    return true;
}

// Keeps track of where the vehicle is on its route; a new route when it left it, or when it got to the end of it
// A destination given from outside (AutoTest): its road node is found once the roads there are loaded
static void ResolveFixedDestination(ExtendedData& xdata) {
    if (!xdata.fixedDestination || GetNode(xdata.destNode)) return;
    float best = 400.0f; // the nearest road within 400 m
    for (int a = 0; a < NUM_PATH_MAP_AREAS; a++) {
        if (!ThePaths.m_pPathNodes[a]) continue;
        for (unsigned int i = 0; i < ThePaths.m_dwNumVehicleNodes[a]; i++) {
            CNodeAddress addr(static_cast<short>(a), static_cast<short>(i));
            CPathNode* node = GetNode(addr);
            if (!IsUsableCarNode(addr, node) || node->NumberAdjNodes < 2) continue;
            if (std::abs(GetNodePos(node).z - xdata.destZ) > 300.0f) continue; // (another level)
            float d = (GetNodePos(node).To2D() - xdata.destination).Magnitude();
            if (d < best) { best = d; xdata.destNode = addr; }
        }
    }
}

// radius > 0: a waypoint, passed through anywhere within radius (its nearest node can be on the other carriageway: the
// route went round the city to reach it from the other side); freeway: through a freeway node there
void SetFixedDestination(CVehicle* veh, const CVector2D& destination, float radius = 0.0f, bool freeway = false) {
    ExtendedData& xdata = vehExData.Get(veh);
    xdata.goalRadius = radius;
    xdata.goalFreeway = freeway;
    xdata.destination = destination;
    xdata.destZ = veh->GetPosition().z;
    xdata.destNode.Clear();
    xdata.hasDestination = true;
    xdata.fixedDestination = true;
    xdata.destinationTime = CTimer::m_snTimeInMilliseconds;
    xdata.route.clear();
    xdata.routeComplete = false;
    xdata.routeTime = 0;
    xdata.planCount = 0;
}

static void UpdateDestination(ExtendedData& xdata, CVehicle* veh) {
    if (!cfgDestinations) return;
    const CAutoPilot& ap = veh->m_autoPilot;
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    bool arrived = xdata.hasDestination && (xdata.destination - veh->GetPosition().To2D()).Magnitude() < 60.0f;
    if (xdata.fixedDestination) arrived = false; // whoever set it decides what happens there
    if (!xdata.hasDestination || arrived || (!xdata.fixedDestination && now - xdata.destinationTime > 600000)) PickDestination(xdata, veh);
    if (!xdata.hasDestination) return;

    bool needRoute = xdata.route.empty();
    if (!needRoute) {
        // Where are we: current node and next node of the vehicle, a few steps from the last known place
        int found = -1;
        int last = static_cast<int>(xdata.route.size()) - 1;
        for (int i = std::max(xdata.routePos - 1, 0); i < last && i <= xdata.routePos + 6; i++) {
            if (xdata.route[i] == ap.m_currentAddress && xdata.route[i + 1] == ap.m_startingRouteNode) { found = i; break; }
        }
        // Fast cars pass more than 6 nodes between two looks: on the route further on is still on the route (it was taken
        // for leaving it: the route was dropped and the car drove without one until the next was planned)
        for (int i = xdata.routePos + 7; found < 0 && i < last; i++) {
            if (xdata.route[i] == ap.m_currentAddress && xdata.route[i + 1] == ap.m_startingRouteNode) found = i;
        }
        if (found >= 0) xdata.routePos = found;
        else if (!(xdata.route[xdata.routePos] == ap.m_currentAddress)) { // left the route
            needRoute = true;
            CPathNode* junction = GetNode(ap.m_currentAddress);
            int planIdx = -1;
            for (int p = 0; p < xdata.planCount; p++) {
                if (xdata.plans[p].junction == ap.m_currentAddress && xdata.plans[p].from == ap.field_8) planIdx = p;
            }
            const char* why;
            offRouteCount++;
            if (!junction || junction->NumberAdjNodes <= 2) { offRouteNotJunction++; why = "not a junction"; }
            else if (planIdx < 0) { offRouteNoPlan++; why = "no plan"; }
            else {
                offRouteRejected++;
                why = "game took another exit";
            }
            if (offRouteCount <= 25) {
                bool onRoute = false;
                for (auto& a : xdata.route) onRoute |= a == ap.m_currentAddress;
                lg << "Off route (" << why << "): veh " << CPools::GetVehicleRef(veh) << " routePos " << xdata.routePos << "/"
                    << xdata.route.size() << " current " << ap.m_currentAddress.Region << ":" << ap.m_currentAddress.Index
                    << " expected " << xdata.route[xdata.routePos].Region << ":" << xdata.route[xdata.routePos].Index
                    << " adj " << (junction ? (int)junction->NumberAdjNodes : -1) << " currentOnRoute " << onRoute
                    << " | prev " << ap.field_8.Region << ":" << ap.field_8.Index << " next " << ap.m_startingRouteNode.Region << ":"
                    << ap.m_startingRouteNode.Index << " | route";
                for (int i = std::max(xdata.routePos - 3, 0); i < static_cast<int>(xdata.route.size()) && i <= xdata.routePos + 3; i++)
                    lg << (i == xdata.routePos ? " [" : " ") << xdata.route[i].Region << ":" << xdata.route[i].Index << (i == xdata.routePos ? "]" : "");
                lg << std::endl;
            }
            xdata.oldRoute.assign(xdata.route.begin() + std::min(xdata.routePos, static_cast<int>(xdata.route.size())), xdata.route.end());
            xdata.route.clear();
            xdata.routePos = 0;
            rejoinRouteCount++;
        }
        // At the end of its route. A random destination: a new one, also when the route only got part of the way (a
        // destination it can't reach: 12% of the nodes are in traps and islands). Before, an incomplete route was planned
        // again for the same unreachable place every 300 ms, 200000 A* steps each: with the cars piled up at the edge of
        // the map (Bayside) the game crawled at a few frames a second, three test runs stalled there. A fixed destination
        // (the test car): again only when the route didn't reach it, and not as often
        if (!xdata.route.empty() && xdata.routePos > 0 && xdata.routePos >= static_cast<int>(xdata.route.size()) - 3) {
            if (!xdata.fixedDestination) { PickDestination(xdata, veh); needRoute = true; }
            else if (!xdata.routeComplete && now - xdata.routeTime > 2000) needRoute = true;
        }
    }
    // After a search that didn't get there, the fixed destination waits 2 s (200000 steps each: every 300 ms was a crawl)
    const unsigned int retry = xdata.fixedDestination && xdata.lastSearchFailed ? 2000u : 300u;
    if (needRoute && now - xdata.routeTime > retry && routesThisFrame < 2) {
        routesThisFrame++;
        ResolveFixedDestination(xdata);
        const bool ok = CalculateRoute(veh, xdata);
        xdata.lastSearchFailed = !ok || !xdata.routeComplete;
        if (!ok && !xdata.fixedDestination) PickDestination(xdata, veh); // somewhere it can get to, next time
    }
}

// Drivers decide at which exit they'll leave each junction ahead, long before the game asks (see InitSequenceHook).
// Among the legal exits (no dead ends, no wrong way, no U-turns) they take the one that heads to their destination,
// preferring freeways when it's far. Racing profiles only consider the exits that can be taken (nearly) at full speed
static bool GetPlannedExit(ExtendedData& xdata, const CNodeAddress& junctionAddr, CPathNode* junction, const CNodeAddress& from,
    const CVector& fromPos, const CVector& junctionPos, float grip, float desired, CNodeAddress& outExit)
{
    for (int p = 0; p < xdata.planCount; p++) {
        if (xdata.plans[p].junction == junctionAddr && xdata.plans[p].from == from) {
            outExit = xdata.plans[p].exit;
            return true;
        }
    }
    auto addPlan = [&](const CNodeAddress& exit) {
        if (xdata.planCount == MAX_ROUTE_PLANS) {
            for (int p = 1; p < MAX_ROUTE_PLANS; p++) xdata.plans[p - 1] = xdata.plans[p];
            xdata.planCount--;
        }
        xdata.plans[xdata.planCount++] = { junctionAddr, from, exit };
        outExit = exit;
    };
    // On the route: its next node
    if (cfgDestinations) {
        int last = static_cast<int>(xdata.route.size()) - 1;
        for (int i = std::max(xdata.routePos, 1); i < last; i++) {
            if (xdata.route[i] == junctionAddr && xdata.route[i - 1] == from) { addPlan(xdata.route[i + 1]); return true; }
        }
    }

    CNodeAddress options[16];
    float optionSpeed[16];
    CVector optionPos[16];
    int optionClass[16];
    int numOptions = 0;
    float best = 0.0f;
    for (int k = 0; k < junction->NumberAdjNodes && numOptions < 16; k++) {
        CNodeAddress exitAddr = GetAdjacentNode(junction, junctionAddr, k);
        if (exitAddr == from) continue;
        CPathNode* exitNode = GetNode(exitAddr);
        if (!exitNode || exitNode->SwitchedOff || exitNode->NumberAdjNodes <= 1) continue;
        if (exitNode->DontWanderHere && !junction->DontWanderHere) continue;
        if (exitNode->SpecialFunction != 0) continue; // parking, drive-through...: the game won't take it
        CCarPathLink* link = GetLinkBetween(junctionAddr, junction, exitAddr);
        if (!link || LanesToward(link, exitAddr) == 0) continue; // wrong way on a one-way road

        float lenIn, lenOut, halfLen;
        float angle = TurnAngle(fromPos, junctionPos, GetNodePos(exitNode), lenIn, lenOut);
        if (angle > 2.6f) continue;
        float speed = std::min(CornerSpeed(angle, lenIn, lenOut, grip, halfLen), desired);
        options[numOptions] = exitAddr;
        optionSpeed[numOptions] = speed;
        optionPos[numOptions] = GetNodePos(exitNode);
        optionClass[numOptions] = exitNode->Speed;
        best = std::max(best, speed);
        numOptions++;
    }
    if (numOptions == 0) return false;

    CVector2D toDest = xdata.destination - junctionPos.To2D();
    float destDist = toDest.Magnitude();
    if (destDist > 0.1f) toDest *= 1.0f / destDist;
    int chosen = 0;
    float bestScore = -1e9f;
    for (int i = 0; i < numOptions; i++) {
        if (xdata.bRacer && optionSpeed[i] < best * 0.9f) continue;
        CVector2D dir = (optionPos[i] - junctionPos).To2D();
        float len = dir.Magnitude();
        if (len > 0.1f) dir *= 1.0f / len;
        float score = cfgDestinations && xdata.hasDestination ? CVector2D::Dot(dir, toDest) : 0.0f;
        if (cfgDestinations && destDist > 600.0f) score += optionClass[i] >= 2 ? 0.4f : (optionClass[i] == 0 ? -0.3f : 0.0f);
        score += CGeneral::GetRandomNumberInRange(-0.15f, 0.15f); // not all drivers think alike
        if (score > bestScore) { bestScore = score; chosen = i; }
    }

    addPlan(options[chosen]);
    return true;
}

// Height of the bottom of the vehicle (path nodes are at road level)
static float GetVehicleBaseZ(CVehicle* veh) {
    return veh->GetPosition().z + veh->GetColModel()->m_boundBox.m_vecMin.z;
}

// Speed allowed now to still reach 'pointSpeed' at a point 'dist' ahead braking at 'decel'.
// Going downhill gravity fights the brakes; uphill helps (energy: v^2 = vp^2 + 2*b*d + 2*g*dh)
static float BrakingSpeed(float pointSpeed, float dist, float decel, float heightDiff) {
    float v2 = pointSpeed * pointSpeed + 2.0f * decel * std::max(dist, 0.0f);
    if (cfgSlopeAware) v2 += 2.0f * GRAVITY * heightDiff;
    return std::sqrt(std::max(v2, pointSpeed * pointSpeed * 0.5f));
}

static CVector2D IntersectLines(const CVector2D& p, const CVector2D& u, const CVector2D& q, const CVector2D& v, bool& ok) {
    float den = CVector2D::Cross(u, v);
    ok = std::abs(den) > 0.0001f;
    if (!ok) return p;
    float t = CVector2D::Cross(q - p, v) / den;
    return p + u * t;
}

// Racing line: the shortest path (a taut string) from the vehicle through the corridor made of the lanes of
// OUR direction only. It never crosses the road center, so it never goes into oncoming traffic.
// Lane geometry is the same the AI uses: lanes to the right of the link position, (OneWayLaneOffset + lane) * 5.4m
static void BuildRacingLine(CVehicle* veh, ExtendedData& xdata, const CNodeAddress* addrs, CPathNode* const* nodes, int count,
    float halfWidth, float decel, float grip)
{
    xdata.lineCount = 0;
    xdata.inCorridor = false;
    xdata.lineCurveSpeed = 1000.0f;
    xdata.lineCurveDist = 0.0f;

    struct Segment { CVector2D c, d, r; float lo, hi, z; };
    Segment segs[MAX_LOOKAHEAD_NODES];
    int numSegs = 0;
    const float margin = halfWidth + cfgRacingLineMargin;
    for (int i = 0; i < count - 1; i++) {
        CCarPathLink* link = GetLinkBetween(addrs[i], nodes[i], addrs[i + 1]);
        if (!link) break;
        int lanes = LanesToward(link, addrs[i + 1]);
        CVector2D d = (xdata.path[i + 1] - xdata.path[i]).To2D();
        float len = d.Magnitude();
        if (lanes == 0 || len < 0.5f) break;
        d *= 1.0f / len;

        Segment& s = segs[numSegs++];
        s.c = CVector2D(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        s.d = d;
        s.r = CVector2D(d.y, -d.x); // right side of the travel direction
        float ow = link->OneWayLaneOffset();
        s.lo = (ow - 0.5f) * LANE_WIDTH + margin;
        s.hi = (ow + lanes - 0.5f) * LANE_WIDTH - margin;
        if (s.lo > s.hi) s.lo = s.hi = (ow + (lanes - 1) * 0.5f) * LANE_WIDTH;
        s.z = (xdata.path[i].z + xdata.path[i + 1].z) * 0.5f;
    }
    if (numSegs < 2) return;

    const CVector2D pos = veh->GetPosition().To2D();
    const CVector2D fwd = veh->GetForward().To2D();

    // Is the vehicle inside its own lanes now? (otherwise it's recovering/avoiding: leave it to the game)
    int nearest = std::abs(CVector2D::Dot(pos - segs[0].c, segs[0].d)) < std::abs(CVector2D::Dot(pos - segs[1].c, segs[1].d)) ? 0 : 1;
    float lateral = CVector2D::Dot(pos - segs[nearest].c, segs[nearest].r);
    xdata.inCorridor = lateral > segs[nearest].lo - cfgRacingLineMargin - 0.3f && lateral < segs[nearest].hi + cfgRacingLineMargin + 0.3f;

    // Portals (cross sections of the corridor): one per link, plus a mitered one at each corner
    CVector2D portalL[MAX_LINE_POINTS], portalR[MAX_LINE_POINTS];
    float portalZ[MAX_LINE_POINTS];
    int numPortals = 0;
    bool started = false;
    auto addPortal = [&](const CVector2D& l, const CVector2D& r, float z) {
        if (numPortals >= MAX_LINE_POINTS - 1) return;
        if (!started && CVector2D::Dot((l + r) * 0.5f - pos, fwd) < 2.0f) return; // behind us
        started = true;
        portalL[numPortals] = l;
        portalR[numPortals] = r;
        portalZ[numPortals] = z;
        numPortals++;
    };
    for (int s = 0; s < numSegs; s++) {
        addPortal(segs[s].c + segs[s].r * segs[s].lo, segs[s].c + segs[s].r * segs[s].hi, segs[s].z);
        if (s + 1 < numSegs && CVector2D::Dot(segs[s].d, segs[s + 1].d) < 0.99f) { // corner > 8 degrees
            bool okL, okR;
            CVector2D l = IntersectLines(segs[s].c + segs[s].r * segs[s].lo, segs[s].d, segs[s + 1].c + segs[s + 1].r * segs[s + 1].lo, segs[s + 1].d, okL);
            CVector2D r = IntersectLines(segs[s].c + segs[s].r * segs[s].hi, segs[s].d, segs[s + 1].c + segs[s + 1].r * segs[s + 1].hi, segs[s + 1].d, okR);
            CVector2D node = xdata.path[s + 1].To2D();
            if (okL && okR && (l - node).Magnitude() < 40.0f && (r - node).Magnitude() < 40.0f) {
                addPortal(l, r, xdata.path[s + 1].z);
            }
        }
    }
    if (numPortals < 2) return;

    // Pull the string tight: each point moves to where the straight line between its neighbours crosses its portal
    CVector2D pts[MAX_LINE_POINTS];
    float t[MAX_LINE_POINTS];
    pts[0] = pos;
    for (int j = 0; j < numPortals; j++) {
        t[j] = 0.5f;
        pts[j + 1] = portalL[j] + (portalR[j] - portalL[j]) * 0.5f;
    }
    for (int iter = 0; iter < 24; iter++) {
        for (int j = 0; j < numPortals - 1; j++) { // last portal stays in the middle of our lanes
            const CVector2D& a = pts[j];
            const CVector2D& b = pts[j + 2];
            CVector2D ab = b - a;
            CVector2D lr = portalR[j] - portalL[j];
            float den = CVector2D::Cross(ab, lr);
            if (std::abs(den) > 0.0001f) t[j] = std::clamp(-CVector2D::Cross(ab, portalL[j] - a) / den, 0.0f, 1.0f);
            pts[j + 1] = portalL[j] + lr * t[j];
        }
    }

    xdata.lineCount = numPortals + 1;
    xdata.line[0] = veh->GetPosition();
    for (int j = 0; j < numPortals; j++) xdata.line[j + 1] = CVector(pts[j + 1].x, pts[j + 1].y, portalZ[j] + 1.0f);

    // Speed limits along the racing line (bigger radius than the lane center)
    CVector2D simple[MAX_LINE_POINTS];
    float simpleZ[MAX_LINE_POINTS];
    int numSimple = 0;
    simpleZ[numSimple] = GetVehicleBaseZ(veh);
    simple[numSimple++] = pts[0];
    for (int j = 1; j <= numPortals; j++) {
        if (j < numPortals && numSimple >= 1) {
            CVector2D in = pts[j] - simple[numSimple - 1], out = pts[j + 1] - pts[j];
            float li = in.Magnitude(), lo = out.Magnitude();
            if (li < 0.3f) continue;
            if (lo > 0.3f && CVector2D::Dot(in, out) / (li * lo) > 0.99996f) continue; // collinear (< 0.5 degree)
        }
        simpleZ[numSimple] = portalZ[j - 1];
        simple[numSimple++] = pts[j];
    }
    float dist = 0.0f;
    for (int j = 1; j < numSimple - 1; j++) {
        CVector2D in = simple[j] - simple[j - 1], out = simple[j + 1] - simple[j];
        float lenIn = in.Magnitude(), lenOut = out.Magnitude();
        dist += lenIn;
        if (lenIn < 0.3f || lenOut < 0.3f) continue;
        float angle = std::acos(std::clamp(CVector2D::Dot(in, out) / (lenIn * lenOut), -1.0f, 1.0f));
        float halfLen;
        float cornerSpeed = CornerSpeed(angle, lenIn, lenOut, grip, halfLen);
        if (cornerSpeed >= 1000.0f) continue;
        float d = std::max(dist - halfLen, 0.0f);
        float allowed = BrakingSpeed(cornerSpeed, d, decel, simpleZ[j] - simpleZ[0]);
        if (allowed < xdata.lineCurveSpeed) {
            xdata.lineCurveSpeed = allowed;
            xdata.lineCurveDist = d;
        }
    }
}

static void UpdateRouteLimits(CVehicle* veh, ExtendedData& xdata, float speed, float decel, float grip, float junctionSpeed,
    float lightApproachSpeed, float desired, float halfWidth)
{
    xdata.curveSpeed = 1000.0f;
    xdata.curveDist = 0.0f;
    xdata.curveIsJunction = false;
    xdata.lightSpeed = 1000.0f;
    xdata.lightDist = 0.0f;
    xdata.lightColor = LIGHT_NONE;
    // the links of the path as it was, remembered (see BuildLaneLine)
    for (int i = 0; i + 1 < xdata.pathCount && i < 3; i++) {
        if (!xdata.pathLinkOk[i]) continue;
        const CVector2D a = xdata.path[i].To2D(), b = xdata.path[i + 1].To2D();
        bool known = false;
        for (int k = 0; k < xdata.seenCount && !known; k++)
            known = (xdata.seenLinks[k].start - a).Magnitude() < 0.5f && (xdata.seenLinks[k].end - b).Magnitude() < 0.5f;
        if (known) continue;
        xdata.seenLinks[xdata.seenHead] = { a, b, xdata.pathLinkPos[i], xdata.pathLinkDir[i], xdata.pathLaneOffset[i], xdata.pathLanes[i] };
        xdata.seenHead = (xdata.seenHead + 1) % 6;
        xdata.seenCount = std::min(xdata.seenCount + 1, 6);
    }
    xdata.pathCount = 0;
    xdata.limitingNode = -1;
    xdata.lineCount = 0;
    xdata.lineCurveSpeed = 1000.0f;
    xdata.crossSpeed = 1000.0f;

    const bool planRoute = cfgRoutePlanning;
    const CAutoPilot& ap = veh->m_autoPilot;
    CNodeAddress addrs[MAX_LOOKAHEAD_NODES + 1];
    addrs[0] = ap.field_8;              // previous route node
    addrs[1] = ap.m_currentAddress;     // current route node
    addrs[2] = ap.m_startingRouteNode;  // next route node

    CPathNode* nodes[MAX_LOOKAHEAD_NODES + 1];
    int count = 0;
    for (int i = 0; i < 3; i++) {
        nodes[i] = GetNode(addrs[i]);
        if (!nodes[i]) break;
        xdata.path[i] = GetNodePos(nodes[i]);
        count++;
    }
    if (count < 3) {
        xdata.pathCount = count;
        return;
    }

    // Follow the road beyond the next node, at least as far as needed to brake from the current speed.
    // Normal drivers stop at the first junction (we don't know where the AI will go); racers go on
    // through the exits they planned
    float lookahead = std::min(std::max({ cfgMaxLookaheadDist, speed * speed / (2.0f * decel) + speed * 1.5f,
        std::max(speed * cfgLanePrepareTime, 80.0f) + 20.0f }), MAX_LOOKAHEAD_DIST);
    bool endsInJunction = false;
    float lengthSoFar = (xdata.path[2] - xdata.path[1]).Magnitude2D();
    while (count < MAX_LOOKAHEAD_NODES + 1 && lengthSoFar < lookahead) {
        CPathNode* last = nodes[count - 1];
        CNodeAddress next;
        bool found = false;
        if (last->NumberAdjNodes == 2) {
            next = GetAdjacentNode(last, addrs[count - 1], 0);
            if (next == addrs[count - 2]) next = GetAdjacentNode(last, addrs[count - 1], 1);
            found = next != addrs[count - 2];
        }
        else if (last->NumberAdjNodes > 2 && planRoute) {
            found = GetPlannedExit(xdata, addrs[count - 1], last, addrs[count - 2], xdata.path[count - 2], xdata.path[count - 1],
                grip, desired, next);
        }
        if (!found) {
            endsInJunction = last->NumberAdjNodes > 2;
            break;
        }
        CPathNode* node = GetNode(next);
        if (!node) break;
        addrs[count] = next;
        nodes[count] = node;
        xdata.path[count] = GetNodePos(node);
        lengthSoFar += (xdata.path[count] - xdata.path[count - 1]).Magnitude2D();
        count++;
    }
    xdata.pathCount = count;
    for (int i = 0; i + 1 < count; i++) {
        CCarPathLink* link = GetLinkBetween(addrs[i], nodes[i], addrs[i + 1]);
        xdata.pathLinkOk[i] = link != nullptr;
        xdata.pathLink[i] = link;
        if (link) {
            xdata.pathLinkPos[i] = CVector2D(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
            xdata.pathLaneOffset[i] = link->OneWayLaneOffset();
            const CVector2D chord = (xdata.path[i + 1] - xdata.path[i]).To2D();
            CVector2D ld(link->m_nDirX / 100.0f, link->m_nDirY / 100.0f);
            if (ld.Magnitude() < 0.3f) ld = chord;
            const float ll = std::max(ld.Magnitude(), 0.001f);
            ld *= (CVector2D::Dot(ld, chord) < 0.0f ? -1.0f : 1.0f) / ll;
            xdata.pathLinkDir[i] = ld;
            xdata.pathLanes[i] = static_cast<unsigned char>(std::clamp(LanesToward(link, addrs[i + 1]), 1, 8));
        }
    }

    // Forget plans of junctions we're no longer heading to (the current node is kept: the game may be deciding there now)
    for (int p = 0; p < xdata.planCount;) {
        bool stillAhead = false;
        for (int i = 1; i < count && !stillAhead; i++) stillAhead = xdata.plans[p].junction == addrs[i];
        if (stillAhead) { p++; continue; }
        for (int q = p + 1; q < xdata.planCount; q++) xdata.plans[q - 1] = xdata.plans[q];
        xdata.planCount--;
    }

    const CVector pos = veh->GetPosition();
    const CVector fwd = veh->GetForward();

    // Distance along the route from the vehicle to node i
    float distToNode[MAX_LOOKAHEAD_NODES + 1];
    distToNode[1] = (xdata.path[1] - pos).Magnitude2D();
    bool currentBehind = CVector2D::Dot((xdata.path[1] - pos).To2D(), fwd.To2D()) < 0.0f;
    if (currentBehind) distToNode[1] = -distToNode[1];
    for (int i = 2; i < count; i++) {
        distToNode[i] = distToNode[i - 1] + (xdata.path[i] - xdata.path[i - 1]).Magnitude2D();
    }
    distToNode[0] = distToNode[1] - (xdata.path[1] - xdata.path[0]).Magnitude2D();

    const float baseZ = GetVehicleBaseZ(veh);
    xdata.curveIsCrest = false;
    auto applyLimit = [&](float pointSpeed, float dist, int node, bool junction, bool crest = false) {
        float allowed = BrakingSpeed(pointSpeed, dist, decel, xdata.path[node].z - baseZ);
        if (allowed < xdata.curveSpeed) {
            xdata.curveSpeed = allowed;
            xdata.curveDist = std::max(dist, 0.0f);
            xdata.limitingNode = node;
            xdata.curveIsJunction = junction;
            xdata.curveIsCrest = crest;
        }
    };

    // Curves. The route's polyline resampled every CURVE_STEP m and, at each sample, the radius of the circle through
    // the points a window before and after it. Node by node (the angle at each node) the jagged node positions read
    // sharp bends in smooth arcs: cars braked 100 -> 60 for one node and floored it again after it
    {
        constexpr float CURVE_STEP = 3.0f;
        constexpr int MAX_SAMPLES = 200;
        static CVector2D sp[MAX_SAMPLES];
        static float sd[MAX_SAMPLES];
        static int sn[MAX_SAMPLES];
        static bool sj[MAX_SAMPLES];
        int n = 0;
        for (int i = 0; i + 1 < count && n < MAX_SAMPLES; i++) {
            CVector2D a = xdata.path[i].To2D(), ab = xdata.path[i + 1].To2D() - a;
            float len = ab.Magnitude();
            if (len < 0.1f) continue;
            // From the first sample on, every CURVE_STEP m of route
            float start = n == 0 ? 0.0f : std::fmod(CURVE_STEP - std::fmod(distToNode[i] - sd[0], CURVE_STEP), CURVE_STEP);
            for (float t = start; t < len && n < MAX_SAMPLES; t += CURVE_STEP) {
                sp[n] = a + ab * (t / len);
                sd[n] = distToNode[i] + t;
                sn[n] = t < len * 0.5f ? i : i + 1;
                sj[n] = nodes[i]->NumberAdjNodes > 2 || nodes[i + 1]->NumberAdjNodes > 2;
                n++;
            }
        }
        // Window: through junctions ~12 m each side (longer ones cut the tight turns). Along the road (no junction in it)
        // much longer, many nodes: a wide curve is an arc over its whole length, a short window only sees the jagged
        // node positions (curves that can be taken at 120 were braked to 60)
        const int kTurn = 4;
        const int kRoad = std::clamp(static_cast<int>(std::clamp(speed * 1.0f, 15.0f, 36.0f) / CURVE_STEP + 0.5f), kTurn, 12);
        for (int j = kTurn; j + kTurn < n; j++) {
            if (sd[j] < -CURVE_STEP) continue; // behind us
            int k = kRoad;
            for (int q = std::max(j - kRoad, 0); q <= std::min(j + kRoad, n - 1) && k == kRoad; q++) if (sj[q]) k = kTurn;
            // A junction node on a road that hardly bends over the long window (freeway merges and ramps join at junction
            // nodes all along a curve) is still a road curve: the short window on the node corners read a 220 m curve as
            // ~100 m and racers braked 200 -> 145 km/h for it (a player took it flat out, race 175951)
            if (k == kTurn && j - kRoad >= 0 && j + kRoad < n) {
                const CVector2D in = sp[j] - sp[j - kRoad], out = sp[j + kRoad] - sp[j];
                const float il = in.Magnitude(), ol = out.Magnitude();
                if (il > 1.0f && ol > 1.0f && CVector2D::Dot(in, out) / (il * ol) > 0.906f) k = kRoad; // under 25 degrees
            }
            if (j - k < 0 || j + k >= n) k = kTurn;
            CVector2D p0 = sp[j - k], p1 = sp[j], p2 = sp[j + k];
            float a = (p1 - p0).Magnitude(), b = (p2 - p1).Magnitude(), c = (p2 - p0).Magnitude();
            float cross = std::abs(CVector2D::Cross(p1 - p0, p2 - p0));
            if (a < 0.5f || b < 0.5f || c < 0.5f) continue;
            float curvature = 2.0f * cross / (a * b * c); // 1 / circumradius
            // Junction turns: the nodes cut the corner from far away (a 90 degree turn read as a 50 m radius, the car needed
            // ~10 m and went in at 76 km/h: off the road, test 172730). The radius by the turn's angle too: 90 degrees ~10 m,
            // 45 ~18 m, 30 ~27 m; the tighter of both
            if (k == kTurn) {
                const float cosT = CVector2D::Dot(p1 - p0, p2 - p1) / (a * b);
                const float theta = std::acos(std::clamp(cosT, -1.0f, 1.0f));
                // (racing drivers use the whole road: 16 m for 90 degrees; they slowed to 34 km/h where a player took 70-85)
                const float base = xdata.bRacer ? 16.0f : 10.0f;
                if (theta > 0.35f) curvature = std::max(curvature, std::max(std::sin(theta * 0.5f) * 1.414f, 0.2f) / base);
            }
            if (curvature < 0.002f) continue;            // radius > 500 m
            // Junction turns (the short window): less of the grip. Into them at the open-road share, cars swung wide across
            // the oncoming lanes
            // The fast-curve boost only for curves along the road (the long window), not junction/ramp turns
            const float junctionShare = xdata.bRacer ? std::max(cfgJunctionGripFactor, 0.9f) : cfgJunctionGripFactor;
            float cornerSpeed = k == kTurn ? std::sqrt(grip * junctionShare * GRAVITY / curvature) : CurveSpeedFor(grip, curvature);
            // Tight junction turns: a handbrake turn rotates the car, it goes in faster (and doesn't brake to a crawl)
            if (k == kTurn && xdata.handbrakeCapable && curvature > 1.0f / 30.0f) cornerSpeed *= cfgHandbrakeEntryBoost;
            applyLimit(cornerSpeed, sd[j], sn[j], false);
        }
    }

    for (int i = 1; i < count - 1; i++) {
        float lenIn, lenOut;
        TurnAngle(xdata.path[i - 1], xdata.path[i], xdata.path[i + 1], lenIn, lenOut);

        // Crest: going up then down. Faster than sqrt(g * R) the car takes off (vertical radius like a curve's)
        if (cfgSlopeAware && cfgCrestFactor > 0.0f && lenIn > 0.5f && lenOut > 0.5f && distToNode[i] > -lenOut * 0.5f) {
            float pitchIn = std::atan((xdata.path[i].z - xdata.path[i - 1].z) / lenIn);
            float pitchOut = std::atan((xdata.path[i + 1].z - xdata.path[i].z) / lenOut);
            float bend = pitchIn - pitchOut;
            if (bend > 0.03f) {
                float halfLenV = 0.5f * std::min(lenIn, lenOut);
                float radiusV = halfLenV / std::tan(bend * 0.5f);
                applyLimit(std::sqrt(GRAVITY * radiusV * cfgCrestFactor), distToNode[i] - halfLenV, i, false, true);
            }
        }
    }

    if (planRoute && cfgRacingLine && xdata.bRacer) {
        BuildRacingLine(veh, xdata, addrs, nodes, count, halfWidth, decel, grip);
    }

    // The lane the route needs at the next junction, and the next turn (for the indicators). The planned exit is
    // compared with the other exits of the junction: the rightmost one needs the right lane (right turns and exits
    // to the right), a real left turn that's the leftmost one needs the left lane
    xdata.requiredSide = 0;
    xdata.requiredDist = 1000.0f;
    xdata.turnSide = 0;
    xdata.turnDist = 1000.0f;
    xdata.turnAngle = 0.0f;
    for (int j = 1; j + 1 < count; j++) {
        if (nodes[j]->NumberAdjNodes <= 2 || distToNode[j] < 0.0f) continue;
        CVector2D in = (xdata.path[j] - xdata.path[j - 1]).To2D();
        float inAngle = CGeneral::GetATanOfXY(in.x, in.y);
        auto turnOf = [&](const CVector& to) {
            CVector2D out = (to - xdata.path[j]).To2D();
            return WrapAngle(CGeneral::GetATanOfXY(out.x, out.y) - inAngle); // > 0 = left
        };
        float ours = turnOf(xdata.path[j + 1]);
        bool anyRight = false, anyLeft = false;
        for (int k = 0; k < nodes[j]->NumberAdjNodes; k++) {
            CNodeAddress other = GetAdjacentNode(nodes[j], addrs[j], k);
            if (other == addrs[j - 1] || other == addrs[j + 1]) continue;
            CPathNode* otherNode = GetNode(other);
            CCarPathLink* link = otherNode ? GetLinkBetween(addrs[j], nodes[j], other) : nullptr;
            if (!link || LanesToward(link, other) == 0) continue; // can't be taken anyway
            float t = turnOf(GetNodePos(otherNode));
            if (std::abs(t) > 2.6f) continue;
            if (t < ours) anyRight = true;
            else anyLeft = true;
        }
        if (!anyRight && anyLeft) xdata.requiredSide = 1;                        // ours is the rightmost exit
        else if (!anyLeft && anyRight && ours > 0.5f) xdata.requiredSide = -1;  // a left turn, the leftmost exit
        xdata.requiredDist = distToNode[j];
        if (std::abs(ours) > 0.5f) {
            xdata.turnSide = ours > 0.0f ? -1 : 1;
            xdata.turnDist = distToNode[j];
            xdata.turnAngle = std::abs(ours);
            CVector2D exitDir = (xdata.path[j + 1] - xdata.path[j]).To2D();
            float exitLen = exitDir.Magnitude();
            xdata.turnExitDir = exitLen > 0.1f ? exitDir * (1.0f / exitLen) : CVector2D(0.0f, 0.0f);
        }
        break; // the next junction only
    }

    // The road loses lanes ahead (before the next junction): the game squeezes the lanes that end into the last one left
    // (lane index clamped, 0x42E99B), so cars there must merge before, signalling
    xdata.dropLanes = 0;
    xdata.dropDist = 1000.0f;
    {
        CCarPathLink* first = GetLinkBetween(addrs[1], nodes[1], addrs[2]);
        int lanesNow = first ? LanesToward(first, addrs[2]) : 0;
        for (int i = 2; i + 1 < count && lanesNow > 1; i++) {
            // A junction: lanes are chosen there (OnNewSegment), unless the route goes straight on through it into fewer
            // lanes (most lanes in this map end at a junction node: the zipper never started)
            if (nodes[i]->NumberAdjNodes > 2) {
                float lenIn, lenOut;
                if (TurnAngle(xdata.path[i - 1], xdata.path[i], xdata.path[i + 1], lenIn, lenOut) > 0.35f) break;
            }
            CCarPathLink* link = GetLinkBetween(addrs[i], nodes[i], addrs[i + 1]);
            if (!link) break;
            int lanesThere = LanesToward(link, addrs[i + 1]);
            if (lanesThere > 0 && lanesThere < lanesNow) { xdata.dropLanes = lanesThere; xdata.dropDist = distToNode[i]; break; }
        }
    }

    // Junction we couldn't plan (normal drivers, or no legal exit known): assume the sharpest exit,
    // but never slower than junctionSpeed (so gentle forks/merges don't slow racers at all)
    if (endsInJunction && junctionSpeed > 0.0f) {
        const int j = count - 1;
        CPathNode* junction = nodes[j];
        float worstExit = 1000.0f;
        float worstHalfLen = 0.0f;
        for (int k = 0; k < junction->NumberAdjNodes; k++) {
            CNodeAddress exitAddr = GetAdjacentNode(junction, addrs[j], k);
            if (exitAddr == addrs[j - 1]) continue;
            CPathNode* exitNode = GetNode(exitAddr);
            if (!exitNode) { worstExit = std::min(worstExit, junctionSpeed); continue; }
            float lenIn, lenOut, halfLen;
            float angle = TurnAngle(xdata.path[j - 1], xdata.path[j], GetNodePos(exitNode), lenIn, lenOut);
            if (angle > 2.6f) continue; // U-turn back down the other carriageway, AI doesn't do that at speed
            float exitSpeed = CornerSpeed(angle, lenIn, lenOut, grip, halfLen);
            if (exitSpeed < worstExit) { worstExit = exitSpeed; worstHalfLen = halfLen; }
        }
        float allowedAtJunction = std::max(worstExit, junctionSpeed);
        if (allowedAtJunction < 1000.0f) {
            float d = distToNode[j] - std::max(worstHalfLen, 8.0f);
            applyLimit(allowedAtJunction, d, j, true);
            float allowed = BrakingSpeed(allowedAtJunction, d, decel, xdata.path[j].z - baseZ);
            if (allowed < xdata.lineCurveSpeed) { xdata.lineCurveSpeed = allowed; xdata.lineCurveDist = std::max(d, 0.0f); }
        }
    }

    // Traffic lights: the first one ahead that applies to our direction, on any segment of the route
    if (lightApproachSpeed > 0.0f) {
        for (int i = 0; i < count - 1; i++) {
            CCarPathLink* link = GetLinkBetween(addrs[i], nodes[i], addrs[i + 1]);
            if (!link) continue;
            eLightColor color = GetLinkLightColor(link, addrs[i + 1]);
            if (color == LIGHT_NONE) continue;

            // Stop line: the link position projected on the segment, minus a margin
            CVector linkPos(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f, xdata.path[i + 1].z);
            CVector2D seg = (xdata.path[i + 1] - xdata.path[i]).To2D();
            float segLen = seg.Magnitude();
            float along = segLen > 0.1f ? std::clamp(CVector2D::Dot((linkPos - xdata.path[i]).To2D(), seg) / segLen, 0.0f, segLen) : 0.0f;
            float dist = distToNode[i] + along - cfgLightStopMargin;
            if (dist < -cfgLightStopMargin) continue; // already crossed it

            // Yellow: stop if it can be done at about the 3 m/s2 yellow times are designed for; calm drivers brake a bit
            // harder to stop, aggressive ones go through sooner. From the driver's comfortable braking it was inverted
            // (Gemini): calm 1.6 m/s2 went through from 60 m at 50 km/h, aggressive 5.6 m/s2 only from 17 m
            float yellowDecel = Lerp(3.5f, 2.5f, xdata.aggression);
            // (racing drivers go through at speed: the cross-traffic check still slows them for anyone crossing)
            if (xdata.runsRedLights && color != LIGHT_GREEN && !profiles[xdata.profile].racingLogic)
                lightApproachSpeed = std::min(lightApproachSpeed, RED_LIGHT_RUN_SPEED);
            bool mustStop = !xdata.runsRedLights && (color == LIGHT_RED ||
                (color == LIGHT_YELLOW && speed * speed / (2.0f * yellowDecel) < std::max(dist, 0.0f)));
            float dz = linkPos.z - baseZ;
            float allowed = mustStop ? BrakingSpeed(0.0f, dist, decel, dz) : BrakingSpeed(lightApproachSpeed, dist, decel, dz);
            // Green: through it at the road's speed (if it turns yellow, the yellow rule above decides in time)
            if (color == LIGHT_GREEN && cfgGreenLightFullSpeed) allowed = 1000.0f;
            // Racing drivers that run red lights don't slow for any (they were held to 75 km/h at every light that wasn't
            // green: 3% of a race braking for nothing); the cross-traffic check still slows them for anyone crossing
            if (xdata.runsRedLights && profiles[xdata.profile].racingLogic) allowed = 1000.0f;

            xdata.lightSpeed = allowed;
            xdata.lightDist = std::max(dist, 0.0f);
            xdata.lightColor = color;
            xdata.lightPos = linkPos;
            break;
        }
    }

    // Cross traffic: before going into the next junction, make sure nobody is crossing it or about to
    xdata.crossSpeed = 1000.0f;
    if (cfgJunctionProtection) {
        for (int j = 1; j < count; j++) {
            if (nodes[j]->NumberAdjNodes <= 2) continue;
            const float stopBefore = 12.0f;
            float distToJunction = distToNode[j];
            if (distToJunction > std::max(60.0f, speed * 4.0f)) break;

            // Junctions without lights in town: first come, first served (a 4-way stop). Everyone within 30 m of it says
            // when it got there; a car goes in only if nobody coming from another direction got there before it (the
            // ones stuck for 6 s don't count: they're held by something else). With nobody else around there's no wait.
            // At the way into Bayside cars from all four sides went in together and locked the junction for good
            if (cfgJunctionFirstCome && nodes[j]->Speed < 2 && distToJunction < 30.0f && distToJunction > -12.0f && j >= 1) {
                bool lights = xdata.pathLinkOk[j - 1] && GetLinkLightColor(xdata.pathLink[j - 1], addrs[j]) != LIGHT_NONE;
                CVector2D dirIn = (xdata.path[j] - xdata.path[j - 1]).To2D();
                float dirLen = dirIn.Magnitude();
                if (!lights && dirLen > 0.1f) {
                    dirIn *= 1.0f / dirLen;
                    const unsigned int now = CTimer::m_snTimeInMilliseconds;
                    auto& claims = junctionClaims;
                    claims.erase(std::remove_if(claims.begin(), claims.end(), [&](const JunctionClaim& c) {
                        return now - c.lastSeen > 1500 || !CPools::ms_pVehiclePool->IsObjectValid(c.veh);
                    }), claims.end());
                    JunctionClaim* mine = nullptr;
                    for (JunctionClaim& c : claims) if (c.veh == veh) mine = &c;
                    // A new junction (not the one it claimed before): a new arrival
                    if (mine && (mine->pos - xdata.path[j].To2D()).Magnitude() > 30.0f) { mine->arrival = now; mine->pos = xdata.path[j].To2D(); }
                    if (!mine) { claims.push_back({ veh, now, now, 0, dirIn, xdata.path[j].To2D() }); mine = &claims.back(); }
                    mine->lastSeen = now;
                    mine->dir = dirIn;
                    if (speed < 1.0f) { if (!mine->stillSince) mine->stillSince = now; }
                    else mine->stillSince = 0;
                    // Already in the intersection (the node before this one is part of it): never stop in there, get out
                    const bool insideAlready = nodes[j - 1]->NumberAdjNodes > 2 && (xdata.path[j] - xdata.path[j - 1]).Magnitude2D() < 30.0f &&
                        distToNode[j - 1] < 2.0f;
                    if (distToJunction > stopBefore * 0.5f && !insideAlready) {
                        const unsigned int myArrival = mine->arrival;
                        for (const JunctionClaim& c : claims) {
                            if (c.veh == veh || CVector2D::Dot(c.dir, dirIn) > 0.7f) continue; // same way in: a queue
                            if ((c.pos - xdata.path[j].To2D()).Magnitude() > 30.0f) continue;              // another junction
                            if (c.stillSince && now - c.stillSince > 6000) continue;
                            bool earlier = c.arrival < myArrival || (c.arrival == myArrival && c.veh < veh);
                            if (!earlier) continue;
                            float allowed = BrakingSpeed(0.0f, distToJunction - stopBefore * 0.5f, decel, 0.0f);
                            if (allowed < xdata.crossSpeed) {
                                xdata.crossSpeed = allowed;
                                xdata.crossDist = std::max(distToJunction - stopBefore * 0.5f, 0.0f);
                                xdata.crossPos = c.veh->GetPosition();
                                if (now - xdata.firstComeWaitTime > 3000) firstComeWaitCount++;
                                xdata.firstComeWaitTime = now;
                            }
                            break;
                        }
                    }
                }
            }
            if (distToJunction < stopBefore) break; // committed: too close to stop, the game's avoidance takes over

            CVector2D junctionPos = xdata.path[j].To2D();
            CVector2D approach = (xdata.path[j] - xdata.path[j - 1]).To2D();
            float approachLen = approach.Magnitude();
            if (approachLen < 0.1f) break;
            approach *= 1.0f / approachLen;

            // Don't block the box: the road we leave the junction by has a stopped vehicle just past it (a queue reaching
            // back to the junction): wait before the junction, not in it. Cars stopped in the middle of a junction behind
            // such a queue held the cross street on a green light, with twice the traffic the whole area locked up
            const bool inIntersection = nodes[j - 1]->NumberAdjNodes > 2 && (xdata.path[j] - xdata.path[j - 1]).Magnitude2D() < 30.0f &&
                distToNode[j - 1] < 2.0f; // already in it: never stop in there
            if (j + 1 < count && xdata.pathLinkOk[j] && !inIntersection) {
                CVector2D exitDir = (xdata.path[j + 1] - xdata.path[j]).To2D();
                float exitLen = exitDir.Magnitude();
                if (exitLen > 1.0f) {
                    exitDir *= 1.0f / exitLen;
                    const CVector2D er(exitDir.y, -exitDir.x);
                    const int exitLanes = LanesToward(xdata.pathLink[j], addrs[j + 1]);
                    // Room for the whole car past the far side of the junction: from ~6 m past its centre (beyond its middle),
                    // our length + 8 m. It looked 4-10 m past the centre only (the car's width was used as its length):
                    // in big junctions that's still inside, and the queue beyond went unseen. Crawling queues count too
                    const float carLen = std::max(veh->GetColModel() ? veh->GetColModel()->m_boundBox.m_vecMax.y -
                        veh->GetColModel()->m_boundBox.m_vecMin.y : 5.0f, 4.0f);
                    const float exitStart = std::max(6.0f, exitLanes * LANE_WIDTH * 0.5f + 3.0f);
                    bool boxBlocked = false;
                    // Along the route past the junction too, piece by piece (the straight line from the junction missed a
                    // queue round a bend or past a short first piece). Proposal 3 (CARLA's junction entrance check)
                    const float need = exitStart + carLen * (carLen > 7.0f ? 1.5f : 1.0f) + 8.0f;
                    for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && !boxBlocked; k++) {
                        CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                        if (!o || o == veh || std::abs(o->GetPosition().z - xdata.path[j].z) > 4.0f) continue;
                        if (o->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS > 3.0f) continue;
                        const CVector2D op = o->GetPosition().To2D();
                        if ((op - junctionPos).MagnitudeSqr() > (need + 10.0f) * (need + 10.0f)) continue;
                        float along = 0.0f;
                        for (int q = j; q + 1 < count && along < need; q++) {
                            CVector2D a = xdata.path[q].To2D(), d = xdata.path[q + 1].To2D() - a;
                            const float len = d.Magnitude();
                            if (len < 0.5f || !xdata.pathLinkOk[q]) break;
                            d *= 1.0f / len;
                            const float t = CVector2D::Dot(op - a, d);
                            if (t >= 0.0f && t <= len && along + t >= exitStart && along + t <= need) {
                                const float lf = CVector2D::Dot(op - xdata.pathLinkPos[q], CVector2D(d.y, -d.x)) / LANE_WIDTH - xdata.pathLaneOffset[q];
                                const int lanesQ = LanesToward(xdata.pathLink[q], addrs[q + 1]);
                                if (q > j && lf > -0.6f && lf < lanesQ - 0.4f) { boxBlocked = true; boxWaitRouteCount++; break; }
                            }
                            along += len;
                        }
                    }
                    for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && !boxBlocked; k++) {
                        CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                        if (!o || o == veh || std::abs(o->GetPosition().z - xdata.path[j].z) > 4.0f) continue;
                        if (o->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS > 3.0f) continue;
                        CVector2D op = o->GetPosition().To2D();
                        float lon = CVector2D::Dot(op - junctionPos, exitDir);
                        // Long vehicles (trucks, buses): 1.5 x their length, they need the room to straighten up
                        if (lon < exitStart || lon > exitStart + carLen * (carLen > 7.0f ? 1.5f : 1.0f) + 8.0f) continue;
                        float laneF = CVector2D::Dot(op - xdata.pathLinkPos[j], er) / LANE_WIDTH - xdata.pathLaneOffset[j];
                        boxBlocked = laneF > -0.6f && laneF < exitLanes - 0.4f;
                    }
                    if (boxBlocked) {
                        float allowed = BrakingSpeed(0.0f, distToJunction - stopBefore * 0.6f, decel, 0.0f);
                        if (allowed < xdata.crossSpeed) {
                            xdata.crossSpeed = allowed;
                            xdata.crossDist = distToJunction - stopBefore * 0.6f;
                            xdata.crossPos = xdata.path[j + 1];
                            if (CTimer::m_snTimeInMilliseconds - xdata.boxWaitTime > 3000) boxWaitCount++;
                            xdata.boxWaitTime = CTimer::m_snTimeInMilliseconds;
                        }
                    }
                }
            }

            for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize; k++) {
                CVehicle* other = CPools::ms_pVehiclePool->GetAt(k);
                if (!other || other == veh || other->m_nStatus == STATUS_WRECKED || other == veh->m_pTrailer || other == veh->m_pTractor) continue;
                CVector2D rel = other->GetPosition().To2D() - junctionPos;
                float distToCenter = rel.Magnitude();
                if (distToCenter > 25.0f || std::abs(other->GetPosition().z - xdata.path[j].z) > 5.0f) continue;

                CVector2D vel = other->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
                float otherSpeed = vel.Magnitude();
                CVector2D dir = otherSpeed > 1.5f ? vel * (1.0f / otherSpeed) : other->GetForward().To2D();
                float alignment = std::abs(CVector2D::Dot(dir, approach));
                if (alignment > 0.75f) continue; // same road as us (ahead of us, or oncoming going straight)

                // Stopped cars only count when really in the middle (not waiting at the cross street's stop line)
                bool insideCore = distToCenter < (otherSpeed > 1.5f ? 12.0f : 7.0f);
                bool arriving = otherSpeed > 1.5f && CVector2D::Dot(-rel, vel) > 0.0f && distToCenter / otherSpeed < 3.0f;
                if (!insideCore && !arriving) continue;

                float allowed = BrakingSpeed(0.0f, distToJunction - stopBefore, decel, xdata.path[j].z - baseZ);
                if (allowed < xdata.crossSpeed) {
                    xdata.crossSpeed = allowed;
                    xdata.crossDist = distToJunction - stopBefore;
                    xdata.crossPos = other->GetPosition();
                }
            }
            break; // only the first junction ahead
        }
    }
}

// Distance between the front and rear axles: from the wheels' suspension lines of the collision model (the 0.6 x body
// length guess was metres off on trucks and buses, long overhangs: the turn radius from the steering came out too large,
// the cement truck went into junction turns too fast and couldn't make them), per model
static std::unordered_map<int, float> wheelBases;
static float GetWheelBase(CVehicle* veh, const CVector& modelMin, const CVector& modelMax) {
    auto it = wheelBases.find(veh->m_nModelIndex);
    if (it != wheelBases.end()) return it->second;
    float wb = std::max((modelMax.y - modelMin.y) * 0.6f, 1.0f);
    CColModel* col = veh->GetColModel();
    if (col && col->m_pColData && col->m_pColData->m_nNumLines >= 4 && col->m_pColData->m_pLines) {
        float front = -1000.0f, rear = 1000.0f;
        for (int i = 0; i < 4; i++) {
            float y = col->m_pColData->m_pLines[i].m_vecStart.y;
            front = std::max(front, y);
            rear = std::min(rear, y);
        }
        if (front - rear > 1.0f && front - rear < 20.0f) wb = front - rear;
    }
    lg << "Wheelbase model " << veh->m_nModelIndex << ": " << wb << " m (body length guess " << (modelMax.y - modelMin.y) * 0.6f << " m)\n";
    wheelBases[veh->m_nModelIndex] = wb;
    return wb;
}

// Max speed (m/s) for the turn the vehicle is making right now. Curvature is the largest of what the AI
// asks with the steering wheel (bicycle model) and what the car is really doing (yaw rate / speed)
struct ModelSteer { float L = 0.0f, K = 0.0f; int nL = 0, nK = 0; };
static std::unordered_map<int, ModelSteer> learnedSteer;
static std::string steerFile;
static bool steerDirty = false;
static int steerSignMatch = 0, steerSignMismatch = 0;
static void LoadSteerModel() {
    std::ifstream f(steerFile);
    int model, nL, nK;
    float L, K;
    std::string version;
    f >> version;
    if (version != "v2") { lg << "Turn model file from before steady-state learning: starting over\n"; return; }
    while (f >> model >> L >> K >> nL >> nK) learnedSteer[model] = { L, K, nL, nK };
    lg << "Turn model loaded for " << learnedSteer.size() << " models\n";
}
static void SaveSteerModel() {
    if (!steerDirty) return;
    std::ofstream f(steerFile, std::ios::trunc);
    f << "v2\n";
    for (auto& [model, st] : learnedSteer) if (st.nL > 0) f << model << " " << st.L << " " << st.K << " " << st.nL << " " << st.nK << "\n";
    steerDirty = false;
}
// Measured each frame on steady steering, four wheels down, no slide: the curvature the car really makes (yaw rate /
// speed) against its steering angle. Below 12 m/s the effective wheelbase, above it the understeer gradient
static void UpdateSteerModel(CVehicle* veh, ExtendedData& xdata, float speed, const CVector& mn, const CVector& mx) {
    if (!cfgSteerModel || veh->m_nVehicleSubClass != VEHICLE_AUTOMOBILE || veh->GetNumContactWheels() < 4 || xdata.damageFactor < 1.0f) return;
    const float delta = veh->m_fSteerAngle;
    const float yaw = veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS;
    const unsigned int now = CTimer::m_snTimeInMilliseconds;
    // Steady state only: steering and turn rate settled for 0.3 s. Learning in the steering jolts at each road node (the
    // turn not built up yet) read as understeer: K 0.003 for the Sandking, which turns as the geometry says
    const bool settled = std::abs(delta - xdata.prevSteerSample) < 0.004f && std::abs(yaw - xdata.prevYawSample) < 0.02f;
    xdata.prevSteerSample = delta;
    xdata.prevYawSample = yaw;
    if (!settled) { xdata.steadySince = now; return; }
    if (now - xdata.steadySince < 300) return;
    if (speed < 3.0f || std::abs(delta) < 0.04f || std::abs(yaw) < 0.03f || GetSlipAngle(veh) > 0.08f) return;
    if ((delta > 0.0f) != (yaw > 0.0f)) { steerSignMismatch++; return; }
    steerSignMatch++;
    const float wb = GetWheelBase(veh, mn, mx);
    ModelSteer& st = learnedSteer[veh->m_nModelIndex];
    if (st.L <= 0.0f) st.L = wb;
    const float k = std::abs(yaw) / speed;
    if (speed < 12.0f && std::abs(delta) > 0.08f) {
        const float Ls = std::tan(std::abs(delta)) / k;
        if (Ls > wb * 0.6f && Ls < wb * 2.5f) { st.L += (Ls - st.L) * 0.02f; st.nL++; steerDirty = true; }
    }
    else if (speed >= 12.0f && st.nL >= 20) {
        const float Ks = (std::abs(delta) - std::atan(st.L * k)) / (speed * speed * k);
        if (Ks > -0.01f && Ks < 0.06f) { st.K += (Ks - st.K) * 0.02f; st.nK++; steerDirty = true; }
    }
}
// The vehicle's turn for the curve speeds (CurveSpeedFor): known once there are enough samples
static void SetCurrentSteerModel(CVehicle* veh) {
    auto it = learnedSteer.find(veh->m_nModelIndex);
    curSteerL = (it != learnedSteer.end() && it->second.nL >= 20) ? it->second.L : 0.0f;
    curSteerK = (it != learnedSteer.end() && it->second.nK >= 30) ? std::max(it->second.K, 0.0f) : 0.0f;
}

static float GetHeadingLimit(CVehicle* veh, ExtendedData& xdata, const CVector& modelMin, const CVector& modelMax, float speed, float grip) {
    float wheelBase = GetWheelBase(veh, modelMin, modelMax);
    // Small steering corrections (lane keeping, lane changes) aren't a turn: at speed 3 degrees of steering read as a
    // 30 m radius and held traffic at ~45 km/h on freeways. The steering only counts from ~8 degrees (a real turn starting)
    float steerAngle = std::max(std::abs(veh->m_fSteerAngle) - 0.14f, 0.0f);
    // The curvature the steering really gives (measured turn model: understeer opens it up with speed)
    float steerCurvature = std::tan(std::min(steerAngle, 1.2f)) / (curSteerL > 0.0f ? curSteerL + curSteerK * speed * speed : wheelBase);
    // The real turn, smoothed (~0.4 s): the AI's steering wobbles on freeways (15-20 degrees/s back and forth), which
    // read as a tight curve for an instant and braked the car
    float yawRate = veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS; // rad/s
    xdata.filtYawRate += (yawRate - xdata.filtYawRate) * std::min(0.05f * CTimer::ms_fTimeStep, 1.0f);
    float yawCurvature = speed > 1.0f ? std::abs(xdata.filtYawRate) / speed : 0.0f;
    // The steering only at low speed (anticipating a junction turn; full up to 36 km/h, none from 72): at speed the
    // tyres turn the car far less than the wheels point (slip angle) and small corrections read as tight turns (0.2 rad at
    // 120 km/h = a 50 m radius, capped at ~60 km/h in a curve good for far more). There the real turn (yaw rate) counts
    steerCurvature *= std::clamp((20.0f - speed) / 10.0f, 0.0f, 1.0f);
    // Sliding (wheelspin swinging the tail, counter-steering): the body rotates and the wheels point far from where the
    // car really goes. The curve it's on is the path's: lateral acceleration / speed^2 of the velocity (filtLat). Body yaw
    // and steering read as a tight turn there and braked the car mid-curve
    const float slip = GetSlipAngle(veh);
    if (slip > 0.07f && speed >= 8.0f && xdata.prevSampleFrame + 1 >= frameCounter) {
        float pathCurvature = xdata.filtLat / (speed * speed);
        float w = std::clamp((slip - 0.07f) / 0.1f, 0.0f, 1.0f); // all the path's from ~10 degrees
        yawCurvature += (pathCurvature - yawCurvature) * w;
        steerCurvature *= 1.0f - w;
    }
    float curvature = std::max(steerCurvature, yawCurvature);
    // The road's own curve where the car is (the lane controller's line): when it runs wide its yaw is small and the
    // curve looked open, so it accelerated in the middle of it (off a bridge, test 172005)
    if (xdata.lkCurvFrame + 3 >= frameCounter) curvature = std::max(curvature, xdata.lkRoadCurv);
    if (curvature < 0.002f) return 1000.0f; // radius > 500 m
    // Tight turns (under 40 m: junctions) with the junction share of the grip, as the route's limits do: the Infernus went
    // into a 25 m turn at 89 km/h and 2.3 g, ran 12 m wide and hit the wall (a player takes those at ~75 km/h, 2.0 g)
    if (curvature > 1.0f / 40.0f) grip *= xdata.bRacer ? std::max(cfgJunctionGripFactor, 0.9f) : cfgJunctionGripFactor;
    return std::max(CurveSpeedFor(grip, curvature), 5.0f);
}

///////////////////////////////////////////////////////////////////////////////////////////////////
// Game AI curve braking
// CCarCtrl::SteerAICarWithPhysicsFollowPath (0x434900) wants cruise * min(curve multipliers, traffic multiplier).
// The traffic multiplier (cars ahead, red lights, train crossings) stays. The two curve multipliers
// (FindSpeedMultiplier calls @ 0x435461 / 0x4354A8) become 1.0 for the vehicles this mod drives, since
// their cruise speed already has the curve lookahead, heading limiter and traffic lights in it.

static CVehicle* followPathVehicle = nullptr;

// The steering that really makes a curvature (> 0: to the left): the measured effective wheelbase plus the understeer at
// this speed, else the geometric wheelbase
static float SteerForCurvature(CVehicle* veh, float curvature) {
    CVector modelMin, modelMax;
    GetEntityDimensions(veh, modelMin, modelMax);
    float wheelBase = GetWheelBase(veh, modelMin, modelMax);
    float steer = std::atan(wheelBase * curvature);
    auto it = cfgSteerModel ? learnedSteer.find(veh->m_nModelIndex) : learnedSteer.end();
    if (it != learnedSteer.end() && it->second.nL >= 20) {
        const float v = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
        steer = std::atan(it->second.L * curvature) + (it->second.nK >= 30 ? std::max(it->second.K, 0.0f) : 0.0f) * v * v * curvature;
    }
    float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh); // CCarCtrl::FindMaxSteerAngle
    return std::clamp(steer, -maxSteer, maxSteer);
}

// Pure pursuit: steering so the vehicle's arc passes through 'target'
static float SteerTowards(CVehicle* veh, const CVector2D& target) {
    const CVector2D pos = veh->GetPosition().To2D();
    CVector2D toTarget = target - pos;
    float dist = std::max(toTarget.Magnitude(), 1.0f);
    CVector2D fwd = veh->GetForward().To2D();
    float alpha = WrapAngle(CGeneral::GetATanOfXY(toTarget.x, toTarget.y) - CGeneral::GetATanOfXY(fwd.x, fwd.y));
    return SteerForCurvature(veh, 2.0f * std::sin(alpha) / dist);
}

// Pure pursuit on the racing line: steer so the vehicle's arc passes through the point lookDist ahead on the line
static float GetRacingLineSteer(CVehicle* veh, const ExtendedData& xdata, float speed) {
    const CVector2D pos = veh->GetPosition().To2D();
    float lookDist = std::clamp(speed * 0.55f, 6.0f, 30.0f);

    // Closest point of the line to the vehicle (the line was built a few frames ago)
    int seg = 0;
    float bestDist = 1e9f, bestT = 0.0f;
    for (int i = 0; i + 1 < xdata.lineCount && i < 8; i++) {
        CVector2D a = xdata.line[i].To2D(), ab = xdata.line[i + 1].To2D() - a;
        float len2 = ab.MagnitudeSqr();
        float tt = len2 > 0.0001f ? std::clamp(CVector2D::Dot(pos - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
        float d = (a + ab * tt - pos).MagnitudeSqr();
        if (d < bestDist) { bestDist = d; seg = i; bestT = tt; }
    }

    // Walk lookDist along the line
    CVector2D a = xdata.line[seg].To2D();
    CVector2D target = a + (xdata.line[seg + 1].To2D() - a) * bestT;
    float remaining = lookDist;
    for (int i = seg; i + 1 < xdata.lineCount && remaining > 0.0f; i++) {
        CVector2D from = (i == seg) ? target : xdata.line[i].To2D();
        CVector2D to = xdata.line[i + 1].To2D();
        float len = (to - from).Magnitude();
        if (len >= remaining) { target = from + (to - from) * (remaining / len); remaining = 0.0f; }
        else { target = to; remaining -= len; }
    }

    return SteerTowards(veh, target);
}

// Smooth lanes (like SUMO's lane shapes): the centre of the car's lane at each road link's point (where the game's lane
// geometry is exact), joined by a centripetal Catmull-Rom spline sampled every metre; the car steers to the point of it
// lookDist ahead (pure pursuit). The game steers along straight pieces between its nodes: corners of a few metres at
// every node, wobbling along curves. Only on the road, away from junctions (turns stay with the game)
static bool cfgSmoothLanes = true;
static int smoothLaneFrames = 0;
static float GetSmoothLaneSteer(CVehicle* veh, const ExtendedData& xdata, float speed, float laneF) {
    if (xdata.pathCount < 4) return NAN;
    CVector2D pts[MAX_LOOKAHEAD_NODES + 2];
    int n = 0;
    for (int seg = 1; seg + 1 < xdata.pathCount && n < MAX_LOOKAHEAD_NODES; seg++) {
        if (!xdata.pathLinkOk[seg]) break;
        CVector2D d = xdata.path[seg + 1].To2D() - xdata.path[seg].To2D();
        float len = d.Magnitude();
        if (len < 0.5f) break;
        d *= 1.0f / len;
        pts[n++] = xdata.pathLinkPos[seg] + CVector2D(d.y, -d.x) * ((xdata.pathLaneOffset[seg] + laneF) * LANE_WIDTH);
    }
    if (n < 3) return NAN;
    const CVector2D pos = veh->GetPosition().To2D();
    // The lane it's really in (never the game's lane number: when they differed, the smooth lane steered it across into
    // the next lane without looking, a side contact at 56 km/h); only when it's well inside one
    {
        CVector2D d = xdata.path[2].To2D() - xdata.path[1].To2D();
        float len = d.Magnitude();
        if (len < 0.5f) return NAN;
        d *= 1.0f / len;
        // Across the road along the link's own direction (the line between the nodes is metres off on curving roads)
        if (const CCarPathLink* l = xdata.pathLink[1]) {
            CVector2D ld(l->m_nDirX / 100.0f, l->m_nDirY / 100.0f);
            float ll = ld.Magnitude();
            if (ll > 0.5f) { ld *= 1.0f / ll; d = CVector2D::Dot(ld, d) < 0.0f ? ld * -1.0f : ld; }
        }
        float physical = CVector2D::Dot(pos - xdata.pathLinkPos[1], CVector2D(d.y, -d.x)) / LANE_WIDTH - xdata.pathLaneOffset[1];
        float lane = std::floor(physical + 0.5f);
        if (std::abs(physical - lane) > 0.3f || lane < 0.0f) return NAN;
        if (lane != laneF) {
            // Rebuild the lane centres for that lane
            for (int i = 0, seg = 1; i < n; i++, seg++) {
                CVector2D e = xdata.path[seg + 1].To2D() - xdata.path[seg].To2D();
                float el = e.Magnitude();
                e *= 1.0f / std::max(el, 0.01f);
                pts[i] = xdata.pathLinkPos[seg] + CVector2D(e.y, -e.x) * ((xdata.pathLaneOffset[seg] + lane) * LANE_WIDTH);
            }
        }
    }
    const float lookDist = std::clamp(speed * 0.55f + 4.0f, 7.0f, 24.0f);
    // Walk the spline: every metre, from the first piece the car is at or past the start of
    auto at = [&](int i, float t) {
        CVector2D p0 = pts[std::max(i - 1, 0)], p1 = pts[i], p2 = pts[i + 1], p3 = pts[std::min(i + 2, n - 1)];
        float t2 = t * t, t3 = t2 * t;
        return (p1 * 2.0f + (p2 - p0) * t + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 + (p1 * 3.0f - p0 - p2 * 3.0f + p3) * t3) * 0.5f;
    };
    const CVector2D fwd = veh->GetForward().To2D();
    for (int i = 0; i + 1 < n; i++) {
        float segLen = (pts[i + 1] - pts[i]).Magnitude();
        int steps = std::max(static_cast<int>(segLen), 1);
        for (int k = 0; k <= steps; k++) {
            CVector2D q = at(i, static_cast<float>(k) / steps);
            CVector2D rel = q - pos;
            if (CVector2D::Dot(rel, fwd) > 0.0f && rel.Magnitude() >= lookDist) return SteerTowards(veh, q);
        }
    }
    return NAN;
}

// Lane controller: lane keeping and lane changes steered by the car's own model towards a lane centre line. The game
// steers by the angle to its next point (steering = heading error at every speed): at 170 km/h 11 degrees off was full
// lock (0.2 rad, ~3 g), and the car weaved from lock to lock (test 153627). A PID measured segment by segment stepped
// at every node and was soft in curves (it went wide and took seconds to come back). Now:
//  - the reference is one continuous line (Catmull-Rom) through the lane centre at every link's point, across the link's
//    own direction (as the game places its lanes), each link's lane clamped to its lanes (lane drops shift it smoothly)
//  - the steering is chosen by simulating the car 1.2 s ahead for a set of wheel angles (see LaneControllerSteer)
//  - a lane change is the same, with the lane's S as where the car should be across over those 1.2 s
//  - the game steers only into sharp turns (over 40 degrees within 1.5 s: junction turns) or without road data, and the
//    hand-over is eased
static int laneKeepFrames = 0, laneKeepOff[4] = {}; // off: no road data, sharp turn ahead, out of the lane, data too short
static double laneKeepErrSum = 0.0;
static float laneKeepErrMax = 0.0f;
static int weaveEvents = 0, weaveEventsWatched = 0, laneHoldCount = 0, understeerAidFrames = 0, forcedObstacleFrames = 0;
static CVehicle* weaveWatch = nullptr; // the test car (AutoTest)

static constexpr int MAX_LANE_LINE = 256;
struct LaneLine {
    CVector2D pts[MAX_LANE_LINE];
    float cum[MAX_LANE_LINE]; // m along the line
    int n = 0;
};

static void SplineInto(const CVector2D* ctrl, int m, LaneLine& line);

// The player's line (ghost): a race against the AI recorded where the player drove and how fast (tools/race_learn.py
// --ghost writes RealTrafficFix.ghost.<model>.txt: x y z speed, every ~3 m). A racing driver in that model, on that line
// (6 m, same height, same direction), steers along it and takes its speeds (x 0.95, braking for the slower points ahead)
// instead of its own curve estimates: it braked far more than the player in the same curves and lost ~20 s a race
struct GhostPt { CVector pos; float speed; float cum; };
static std::unordered_map<int, std::vector<GhostPt>> ghosts;
static int ghostFrames = 0, ghostWatchedFrames = 0;
static const std::vector<GhostPt>& GetGhost(int model) {
    auto it = ghosts.find(model);
    if (it != ghosts.end()) return it->second;
    std::vector<GhostPt>& g = ghosts[model];
    const std::string dir = learnedFile.substr(0, learnedFile.find_last_of("\\/") + 1);
    std::ifstream f(dir + "RealTrafficFix.ghost." + std::to_string(model) + ".txt");
    float x, y, z, sp;
    while (f >> x >> y >> z >> sp) {
        GhostPt pt{ CVector(x, y, z), sp, 0.0f };
        if (!g.empty()) pt.cum = g.back().cum + (pt.pos - g.back().pos).Magnitude2D();
        g.push_back(pt);
    }
    return g;
}

// Is the car on the ghost line, and what speed does it allow here (m/s)
static void UpdateGhost(CVehicle* veh, ExtendedData& xdata, float decel) {
    const std::vector<GhostPt>& g = GetGhost(veh->m_nModelIndex);
    if (g.size() < 10) { xdata.onGhost = false; return; }
    const CVector pos = veh->GetPosition();
    const int n = static_cast<int>(g.size());
    int best = -1;
    float bestD = 1e9f;
    const int from = xdata.ghostIdx >= 0 ? std::max(xdata.ghostIdx - 20, 0) : 0;
    const int to = xdata.ghostIdx >= 0 ? std::min(xdata.ghostIdx + 80, n - 1) : n - 1;
    for (int i = from; i <= to; i++) {
        const float d = (g[i].pos - pos).Magnitude2D();
        if (d < bestD && std::abs(g[i].pos.z - pos.z) < 4.0f) { bestD = d; best = i; }
    }
    if (best < 0 || best + 1 >= n) { xdata.onGhost = false; xdata.ghostIdx = -1; return; }
    xdata.ghostIdx = bestD < 30.0f ? best : -1; // far from it: search the whole line next time
    CVector2D dir = (g[best + 1].pos - g[best].pos).To2D();
    const float dl = dir.Magnitude();
    const CVector2D vel = veh->m_vecMoveSpeed.To2D();
    const bool along = dl > 0.1f && vel.Magnitude() > 0.02f && CVector2D::Dot(dir * (1.0f / dl), vel * (1.0f / vel.Magnitude())) > 0.7f;
    xdata.onGhost = along && bestD < (xdata.onGhost ? 20.0f : 12.0f); // on it within 12 m, kept to 20 m (to come back to it)
    if (!xdata.onGhost) return;
    // Only where the player's line goes the way the route goes: 40 and 80 m ahead within 8 m of it (at a fork the player
    // took another ramp; on the line the car followed it 160 m off its route and hit a wall)
    auto nearRoute = [&](const CVector& at) {
        for (int i = 0; i + 1 < xdata.pathCount; i++) {
            const CVector2D a = xdata.path[i].To2D(), d = xdata.path[i + 1].To2D() - a;
            const float l2 = d.MagnitudeSqr();
            const float u = l2 > 0.01f ? std::clamp(CVector2D::Dot(at.To2D() - a, d) / l2, 0.0f, 1.0f) : 0.0f;
            if ((a + d * u - at.To2D()).Magnitude() < 8.0f) return true;
        }
        return false;
    };
    for (int j = best; j < n; j++) {
        const float ahead = g[j].cum - g[best].cum;
        if ((ahead >= 40.0f && ahead < 43.0f) || (ahead >= 80.0f && ahead < 83.0f)) {
            if (!nearRoute(g[j].pos)) { xdata.onGhost = false; return; }
        }
        if (ahead > 83.0f) break;
    }
    // Its speed here and the braking for the slower points over the next 300 m
    float allowed = g[best].speed * 0.95f;
    const float b = std::max(decel * 0.85f, 4.0f);
    for (int j = best + 1; j < n && g[j].cum - g[best].cum < 300.0f; j++) {
        const float vj = g[j].speed * 0.95f;
        allowed = std::min(allowed, std::sqrt(vj * vj + 2.0f * b * (g[j].cum - g[best].cum)));
    }
    xdata.ghostSpeed = std::max(allowed, 5.0f);
}

static bool GhostLine(const ExtendedData& xdata, int model, LaneLine& line) {
    const std::vector<GhostPt>& g = GetGhost(model);
    line.n = 0;
    if (xdata.ghostIdx < 0) return false;
    for (int i = std::max(xdata.ghostIdx - 10, 0); i < static_cast<int>(g.size()) && line.n < MAX_LANE_LINE; i++) {
        const CVector2D pt = g[i].pos.To2D();
        line.cum[line.n] = line.n ? line.cum[line.n - 1] + (pt - line.pts[line.n - 1]).Magnitude() : 0.0f;
        line.pts[line.n++] = pt;
        if (line.cum[line.n - 1] > 400.0f) break;
    }
    return line.n >= 3;
}

// The centre line of lane laneF along the path ahead, from the first link with road data up to the next gap. Each link
// is its lane's straight line from node to node; at every node the two meet in a corner, rounded off by a curve that
// starts and ends up to half a link from it (so a chain of nodes along a bend is one smooth bend) and, in a turn (over
// 35 degrees), as round as a 12 m street corner at most. A U-turn over a short link (J8) is then a real U as wide as
// the lanes are apart. (It was a Catmull-Rom spline through the middle of each link: through a U-turn its two legs met
// in a point 150 m long, the car was projected onto the way back and saw a straight line: 56 km/h into the U-turn)
static void BuildLaneLine(const ExtendedData& xdata, float laneF, LaneLine& line) {
    // The corners: where the lane lines of two links in a row cross (the lane point at the node when they're parallel)
    CVector2D v[MAX_LOOKAHEAD_NODES + 2];
    int m = 0;
    CVector2D prevPos, prevDir;
    bool have = false;
    // one link: its lane line (through pos along d), from the node at 'start' to the node at 'end'
    auto addLink = [&](CVector2D linkPos, const CVector2D& d, float laneOffset, int lanes, const CVector2D& start, const CVector2D& end, bool last) {
        const float lane = std::clamp(laneF, -0.5f, lanes - 0.5f);
        const CVector2D pos = linkPos + CVector2D(d.y, -d.x) * ((laneOffset + lane) * LANE_WIDTH);
        // where a node is along this lane line
        auto at = [&](const CVector2D& node) { return pos + d * CVector2D::Dot(node - pos, d); };
        if (!have) {
            // the line starts 30 m before the first known link's start node (it started in front of the car: test 164321)
            v[m++] = at(start) - d * 30.0f;
            have = true;
        }
        else {
            const float cr = CVector2D::Cross(prevDir, d);
            CVector2D corner = (at(start) + (prevPos + prevDir * CVector2D::Dot(start - prevPos, prevDir))) * 0.5f;
            if (std::abs(cr) > 0.1f) {
                const float t = CVector2D::Cross(pos - prevPos, d) / cr;
                const CVector2D c = prevPos + prevDir * t;
                if ((c - start).Magnitude() < 30.0f) corner = c;
            }
            if ((corner - v[m - 1]).Magnitude() > 0.5f) v[m++] = corner;
        }
        prevPos = pos;
        prevDir = d;
        if (last) {
            const CVector2D e = at(end);
            if ((e - v[m - 1]).Magnitude() > 0.5f) v[m++] = e;
        }
    };
    // Up to two links it came along before path[0], remembered: the line starts there (it started past the car)
    int backIdx[2], nBack = 0;
    if (xdata.pathCount >= 2 && xdata.pathLinkOk[0]) {
        CVector2D at = xdata.path[0].To2D(), notFrom = xdata.path[1].To2D();
        while (nBack < 2) {
            int found = -1;
            for (int k = 0; k < xdata.seenCount && found < 0; k++) {
                const auto& l = xdata.seenLinks[k];
                if ((l.end - at).Magnitude() < 1.0f && (l.start - notFrom).Magnitude() > 1.0f) found = k;
            }
            if (found < 0) break;
            backIdx[nBack++] = found;
            notFrom = at;
            at = xdata.seenLinks[found].start;
        }
    }
    for (int b = nBack - 1; b >= 0; b--) {
        const auto& l = xdata.seenLinks[backIdx[b]];
        addLink(l.pos, l.dir, l.laneOffset, l.lanes, l.start, l.end, false);
    }
    const bool useBack = nBack > 0;
    const CVector2D backDir = useBack ? xdata.seenLinks[backIdx[0]].dir : CVector2D(0.0f, 0.0f);
    // A U-turn over a short link (under 25 m, the road after it going back the way the one before came): out into the
    // outer lane after it (inner lane to inner lane over J8's median was a U 8 m wide: no car turns that tight, they all
    // swung wide, off the paths the others expected, and ran into each other)
    const int links = std::min(xdata.pathCount - 1, MAX_LOOKAHEAD_NODES);
    int uLink = -1;
    for (int i = 0; i + 1 < links && uLink < 0; i++) {
        const bool prevOk = i > 0 ? xdata.pathLinkOk[i - 1] : useBack;
        const CVector2D prevDir = i > 0 ? xdata.pathLinkDir[i - 1] : backDir;
        if (prevOk && xdata.pathLinkOk[i] && xdata.pathLinkOk[i + 1] && (xdata.path[i + 1] - xdata.path[i]).Magnitude2D() < 25.0f &&
            CVector2D::Dot(prevDir, xdata.pathLinkDir[i + 1]) < -0.8f) uLink = i;
    }
    const float laneIn = laneF;
    for (int i = 0; i < links; i++) {
        if (!xdata.pathLinkOk[i]) {
            if (have) break;
            continue;
        }
        const bool last = i + 1 >= links || !xdata.pathLinkOk[i + 1];
        laneF = uLink >= 0 && i > uLink ? xdata.pathLanes[i] - 1.0f : laneIn;
        addLink(xdata.pathLinkPos[i], xdata.pathLinkDir[i], xdata.pathLaneOffset[i], xdata.pathLanes[i], xdata.path[i].To2D(),
            xdata.path[i + 1].To2D(), last);
    }
    laneF = laneIn;
    line.n = 0;
    if (m < 2) return;
    auto add = [&](const CVector2D& pt) {
        if (line.n >= MAX_LANE_LINE) return;
        if (line.n && (pt - line.pts[line.n - 1]).Magnitude() < 0.05f) return;
        line.cum[line.n] = line.n ? line.cum[line.n - 1] + (pt - line.pts[line.n - 1]).Magnitude() : 0.0f;
        line.pts[line.n++] = pt;
    };
    // straight to b, a point every 3 m
    auto straight = [&](const CVector2D& a, const CVector2D& b) {
        const int steps = std::clamp(static_cast<int>((b - a).Magnitude() / 3.0f), 1, 100);
        for (int k = 1; k <= steps; k++) add(a + (b - a) * (static_cast<float>(k) / steps));
    };
    add(v[0]);
    CVector2D from = v[0];
    for (int j = 1; j + 1 < m; j++) {
        const CVector2D in = v[j] - v[j - 1], out = v[j + 1] - v[j];
        const float li = in.Magnitude(), lo = out.Magnitude();
        if (li < 0.01f || lo < 0.01f) continue;
        const float cosA = std::clamp(CVector2D::Dot(in, out) / (li * lo), -1.0f, 1.0f);
        const float angle = std::acos(cosA);
        float trim = std::min(li * (j == 1 ? 1.0f : 0.5f), lo * (j + 2 == m ? 1.0f : 0.5f));
        if (angle > 0.61f) trim = std::min(trim, 12.0f * std::tan(std::min(angle, 2.9f) * 0.5f)); // a turn: a corner's radius
        if (angle < 0.01f || trim < 0.05f) continue;
        const CVector2D p0 = v[j] - in * (trim / li), p2 = v[j] + out * (trim / lo);
        straight(from, p0);
        // a quadratic curve with the corner as its control point, a point every ~1.5 m
        const int steps = std::clamp(static_cast<int>(2.0f * trim * (1.0f + angle) / 1.5f), 2, 40);
        for (int k = 1; k <= steps; k++) {
            const float t = static_cast<float>(k) / steps;
            add(p0 * ((1.0f - t) * (1.0f - t)) + v[j] * (2.0f * t * (1.0f - t)) + p2 * (t * t));
        }
        from = p2;
    }
    straight(from, v[m - 1]);
}

// A Catmull-Rom spline through the points, sampled every ~3 m
static void SplineInto(const CVector2D* ctrl, int m, LaneLine& line) {
    line.n = 0;
    auto add = [&](const CVector2D& pt) {
        if (line.n >= MAX_LANE_LINE) return;
        line.cum[line.n] = line.n ? line.cum[line.n - 1] + (pt - line.pts[line.n - 1]).Magnitude() : 0.0f;
        line.pts[line.n++] = pt;
    };
    for (int i = 0; i + 1 < m && line.n < MAX_LANE_LINE; i++) {
        const CVector2D p0 = ctrl[std::max(i - 1, 0)], p1 = ctrl[i], p2 = ctrl[i + 1], p3 = ctrl[std::min(i + 2, m - 1)];
        const int steps = std::clamp(static_cast<int>((p2 - p1).Magnitude() / 3.0f), 1, 20);
        for (int k = 0; k < steps; k++) {
            const float t = static_cast<float>(k) / steps, t2 = t * t, t3 = t2 * t;
            add((p1 * 2.0f + (p2 - p0) * t + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 +
                (p1 * 3.0f - p0 - p2 * 3.0f + p3) * t3) * 0.5f);
        }
    }
    if (m >= 2) add(ctrl[m - 1]);
}

static CVector2D LinePointAt(const LaneLine& line, float sAt) {
    sAt = std::clamp(sAt, 0.0f, line.cum[line.n - 1]);
    int k = 0;
    while (k + 2 < line.n && line.cum[k + 1] < sAt) k++;
    const float len = std::max(line.cum[k + 1] - line.cum[k], 0.001f);
    return line.pts[k] + (line.pts[k + 1] - line.pts[k]) * ((sAt - line.cum[k]) / len);
}

// Where the car is along the line (m) and how far right of it (m). fwd (the car's heading): the part of the line going
// its way is preferred (where the line comes back near itself, a U-turn, the nearest part was the way back)
static void ProjectOnLine(const LaneLine& line, const CVector2D& pos, float& along, float& right, const CVector2D* fwd = nullptr) {
    float best = 1e9f;
    along = 0.0f;
    right = 0.0f;
    for (int k = 0; k + 1 < line.n && line.cum[k] < 120.0f; k++) {
        const CVector2D a = line.pts[k], ab = line.pts[k + 1] - a;
        const float len = std::max(ab.Magnitude(), 0.001f);
        const CVector2D dir = ab * (1.0f / len);
        const float t = std::clamp(CVector2D::Dot(pos - a, dir), 0.0f, len);
        float dist = (a + dir * t - pos).Magnitude();
        if (fwd) dist += 6.0f * (1.0f - CVector2D::Dot(dir, *fwd));
        if (dist < best) {
            best = dist;
            along = line.cum[k] + t;
            right = CVector2D::Dot(pos - a, CVector2D(dir.y, -dir.x));
        }
    }
}

#include "NeuralDriver.h"

// Steering (> 0: left) to follow lane laneF; refRate / refAccel: the lane's own sideways speed and acceleration (m/s,
// m/s2, > 0 to the right) while it moves in a lane change. NAN where the game steers (why: see laneKeepOff)
static float LaneControllerSteer(CVehicle* veh, ExtendedData& xdata, float speed, float laneF,
    const std::function<float(float)>& refOffset, int& why, float* offsetOut = nullptr, const LaneLine* given = nullptr) {
    LaneLine own;
    if (!given) BuildLaneLine(xdata, laneF, own);
    const LaneLine& line = given ? *given : own;
    if (line.n < 3) { why = 0; return NAN; }
    const CVector2D pos = veh->GetPosition().To2D();
    float s0, offset;
    ProjectOnLine(line, pos, s0, offset);
    const float v = std::max(speed, 4.0f);
    const float lf = std::clamp(0.5f * v, 8.0f, 30.0f), lp = std::clamp(1.5f * v, 25.0f, 80.0f);
    const float end = line.cum[line.n - 1];
    if (s0 + 2.0f * lf > end) { why = 3; return NAN; }
    // The road's curve over the next ~0.5 s, kept for the speed limit even where the game steers (junction turns: the
    // yaw-based limit came late there and the car sped up mid-turn)
    {
        const float h = std::clamp(0.4f * v, 4.0f, 12.0f);
        float c = 0.0f;
        for (int i = 1; i <= 10; i++) {
            const float sAt = std::min(s0 + v * 0.05f * i, end - h);
            const CVector2D p0 = LinePointAt(line, sAt - h), p1 = LinePointAt(line, sAt), p2 = LinePointAt(line, sAt + h);
            const float a = (p1 - p0).Magnitude(), b = (p2 - p1).Magnitude(), cc = (p2 - p0).Magnitude();
            if (a > 1.0f && b > 1.0f && cc > 1.0f) c = std::max(c, std::abs(2.0f * CVector2D::Cross(p1 - p0, p2 - p1) / (a * b * cc)));
        }
        xdata.lkRoadCurv = c;
        xdata.lkCurvFrame = frameCounter;
    }
    // The line's direction here (over +-3 m: no jump at its corners) and further on: a sharp turn is the game's
    const CVector2D t0 = LinePointAt(line, s0 + 3.0f) - LinePointAt(line, s0 - 3.0f);
    const CVector2D tFar = LinePointAt(line, std::min(s0 + lp, end)) - LinePointAt(line, std::min(s0 + lp, end) - 6.0f);
    const float t0l = std::max(t0.Magnitude(), 0.001f), tFl = std::max(tFar.Magnitude(), 0.001f);
    const CVector2D dir = t0 * (1.0f / t0l);
    if (CVector2D::Dot(dir, tFar * (1.0f / tFl)) < 0.766f) { why = 1; return NAN; } // cos 40 degrees
    const CVector2D rightDir(dir.y, -dir.x);
    if (s0 < 0.1f && CVector2D::Dot(pos - line.pts[0], dir) < -3.0f) { why = 0; return NAN; } // the line starts ahead of it
    const float y = CVector2D::Dot(pos - LinePointAt(line, s0), rightDir);
    if (offsetOut) *offsetOut = y;
    // Off where it should be now (in a lane change: on the S, not the new lane: it handed every change back to the game)
    const float yOff = y - (refOffset ? refOffset(0.0f) : 0.0f);
    // (on the player's line it keeps steering back to it from up to 16 m: it lost the line and never came back)
    if (std::abs(yOff) > (given && xdata.onGhost ? 16.0f : 0.75f * LANE_WIDTH)) { why = 2; return NAN; }
    laneKeepErrSum += std::abs(yOff);
    laneKeepErrMax = std::max(laneKeepErrMax, std::abs(yOff));
    why = -1;

    if (cfgNeuralDriver && NeuralDriver::ready) {
        const float maxSteer = std::max(plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh), xdata.bRacer ? 0.45f : 0.0f);
        const float nn = NeuralDriver::Steer(veh, xdata, line, s0, v, refOffset, maxSteer);
        if (std::isfinite(nn)) {
            xdata.laneKeepFrame = frameCounter;
            return nn;
        }
    }
    if (cfgKinematicSteer) {
        // Kinematic steering (proving ground): at the rear axle, in the line's frame, e' = v sin(psi) and psi' = v (k -
        // kLine): k = kLine - wn^2/v^2 e - 2 wn/v sin(psi), wheel = atan(L k). In a lane change the S's own sideways
        // speed sets the heading it wants
        float L = 2.7f;
        float rearY = -1.35f;
        {
            CVector mn, mx;
            GetEntityDimensions(veh, mn, mx);
            L = GetWheelBase(veh, mn, mx);
            rearY = -0.5f * L;
            CColModel* col = veh->GetColModel();
            if (col && col->m_pColData && col->m_pColData->m_nNumLines >= 4 && col->m_pColData->m_pLines) {
                float r = 1000.0f;
                for (int i = 0; i < 4; i++) r = std::min(r, col->m_pColData->m_pLines[i].m_vecStart.y);
                if (r < 0.0f && r > -10.0f) rearY = r;
            }
        }
        const CVector2D fwd = veh->GetForward().To2D();
        const CVector2D rear = pos + fwd * rearY;
        float sR, yR;
        ProjectOnLine(line, rear, sR, yR);
        const CVector2D tR = LinePointAt(line, sR + 2.0f) - LinePointAt(line, sR - 2.0f);
        const CVector2D dR = tR * (1.0f / std::max(tR.Magnitude(), 0.001f));
        const float h = std::clamp(0.15f * v, 3.0f, 8.0f);
        float kLine = 0.0f;
        {
            const CVector2D p0 = LinePointAt(line, sR - h), p1 = LinePointAt(line, sR), p2 = LinePointAt(line, sR + h);
            const float a = (p1 - p0).Magnitude(), b = (p2 - p1).Magnitude(), c = (p2 - p0).Magnitude();
            if (a > 0.5f && b > 0.5f && c > 0.5f) kLine = 2.0f * CVector2D::Cross(p1 - p0, p2 - p1) / (a * b * c);
        }
        const float ref0 = refOffset ? refOffset(0.0f) : 0.0f, refRate = refOffset ? (refOffset(0.1f) - ref0) / 0.1f : 0.0f;
        const float e = -(yR - ref0);                                                              // > 0: left of where it should be
        const float psi = std::atan2(CVector2D::Cross(dR, fwd), CVector2D::Dot(dR, fwd)) + std::atan2(refRate, v); // > 0: pointing left of it
        const float wn = cfgSteerBandwidth;
        const float k = kLine - wn * wn / (v * v) * e - 2.0f * wn / v * std::sin(psi);
        const float maxSteer = std::max(plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh), xdata.bRacer ? 0.45f : 0.0f);
        xdata.laneKeepFrame = frameCounter;
        return std::clamp(std::atan(L * k), -maxSteer, maxSteer);
    }

    // Predictive steering on the car's own model (after ten-tenths: a single-track car in the road's frame, driven from
    // its offset, heading error, yaw rate and a preview of the road's curvature; no PID). For a set of steering angles
    // the next 1.2 s are simulated:
    //   yaw rate -> steady value with a 0.2 s lag; steady value = gain v tan(d) / (L + K v^2) (L, K: the measured turn
    //   model), never past the grip the car has shown (limits.txt); heading error += (yaw - v k(s)) dt; offset += v
    //   sin(heading error) dt
    // and the one keeping the car closest to its lane (and to the lane change's S), without a big change of the wheel,
    // is taken. 'gain' is learned while driving: the yaw the car really makes over what the model says (the tyres give
    // less in harder curves: with the model alone it went wide and took seconds to come back)
    const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
    xdata.lkGain = std::clamp(xdata.lkGain, 0.4f, 1.3f);
    xdata.laneKeepFrame = frameCounter;
    const CVector2D vel = veh->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
    const float velLen = std::max(vel.Magnitude(), 0.5f);
    float headErr = std::atan2(CVector2D::Cross(dir, vel), CVector2D::Dot(dir, vel)); // > 0: heading left of the line
    if (velLen < 1.0f) headErr = std::atan2(CVector2D::Cross(dir, veh->GetForward().To2D()), CVector2D::Dot(dir, veh->GetForward().To2D()));
    const float yawNow = veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS;                    // > 0: turning left

    float L = 2.7f, K = 0.0f;
    {
        CVector mn, mx;
        GetEntityDimensions(veh, mn, mx);
        L = GetWheelBase(veh, mn, mx);
        auto it = cfgSteerModel ? learnedSteer.find(veh->m_nModelIndex) : learnedSteer.end();
        if (it != learnedSteer.end() && it->second.nL >= 20) {
            L = it->second.L;
            if (it->second.nK >= 30) K = std::max(it->second.K, 0.0f);
        }
    }
    const float grip = GetModelLimits(veh).grip * std::min(xdata.groundGrip, 1.0f) * GRAVITY; // m/s2 sideways at most
    // CCarCtrl::FindMaxSteerAngle; racing drivers up to 0.45 rad at speed (the game holds its AI to 0.2 from 126 km/h; a
    // player steered up to 0.5 at 130-170 km/h)
    const float maxSteer = std::max(plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh), xdata.bRacer ? 0.45f : 0.0f);
    auto steadyYaw = [&](float d, float speedAt) {
        const float r = xdata.lkGain * speedAt * std::tan(d) / (L + K * speedAt * speedAt);
        const float cap = grip / std::max(speedAt, 1.0f);
        return std::clamp(r, -cap, cap);
    };

    const float prevSteer = veh->m_fSteerAngle; // what was really applied last frame
    // Learning the gain: steady, not sliding, well inside the grip
    {
        const float model = v * std::tan(prevSteer) / (L + K * v * v);
        // (the wheel steady 0.3 s: while it turns the yaw lags it and the ratio read low; up to hard curves, where the
        // tyres give less)
        if (std::abs(prevSteer - xdata.lkPrevSteer) > 0.004f) xdata.lkSteadySince = CTimer::m_snTimeInMilliseconds;
        xdata.lkPrevSteer = prevSteer;
        if (std::abs(model) > 0.05f && GetSlipAngle(veh) < 0.12f && std::abs(model * v) < 0.9f * grip &&
            CTimer::m_snTimeInMilliseconds - xdata.lkSteadySince > 300 && (model > 0.0f) == (yawNow > 0.0f)) {
            const float ratio = std::clamp(yawNow / model, 0.4f, 1.3f);
            xdata.lkGain += (ratio - xdata.lkGain) * std::min(dt / 1.0f, 1.0f);
        }
        xdata.lkPrevYaw = yawNow;
    }

    // Curvature preview along the line (> 0: bends left), one value per simulation step
    constexpr int STEPS = 24;
    constexpr float SIM_DT = 0.05f;
    float curvAt[STEPS];
    {
        const float h = std::clamp(0.4f * v, 4.0f, 12.0f);
        for (int i = 0; i < STEPS; i++) {
            const float sAt = std::min(s0 + v * SIM_DT * (i + 1), end - h);
            const CVector2D p0 = LinePointAt(line, sAt - h), p1 = LinePointAt(line, sAt), p2 = LinePointAt(line, sAt + h);
            const float a = (p1 - p0).Magnitude(), b = (p2 - p1).Magnitude(), c = (p2 - p0).Magnitude();
            curvAt[i] = a > 1.0f && b > 1.0f && c > 1.0f ? 2.0f * CVector2D::Cross(p1 - p0, p2 - p1) / (a * b * c) : 0.0f;
        }
    }
    {
        const float roadHere = std::abs(curvAt[1]), turning = std::abs(yawNow) / v;
        xdata.lkUndersteer = v > 15.0f && roadHere > 0.003f && std::abs(prevSteer) > 0.95f * maxSteer && turning < 0.75f * roadHere &&
            (prevSteer > 0.0f) == (curvAt[1] > 0.0f);
    }
    // Where the car should be across (> 0: right of the line), each step: 0, or the lane change's S
    auto refAt = [&](float t) { return refOffset ? refOffset(t) : 0.0f; };

    // Candidates around the wheel that makes the curvature ~0.3 s ahead, and the wheel as it is now
    const float ffCurv = curvAt[5];
    const float dFF = std::atan(ffCurv * (L + K * v * v) / std::max(xdata.lkGain, 0.4f));
    float best = prevSteer, bestCost = 1e30f;
    // A candidate is held 0.4 s, then the wheel follows the road's own curvature: 'correct now, then drive on' (one angle
    // held 1.2 s only allowed small corrections that just met the line at the end: it went wide in curves, Gemini)
    float ffAt[STEPS];
    for (int i = 0; i < STEPS; i++)
        ffAt[i] = std::clamp(std::atan(curvAt[i] * (L + K * v * v) / std::max(xdata.lkGain, 0.4f)), -maxSteer, maxSteer);
    const float frameScale = std::clamp(dt / 0.033f, 0.3f, 3.0f); // the wheel-change cost per second, not per frame
    auto evaluate = [&](float d) {
        d = std::clamp(d, -maxSteer, maxSteer);
        float e = -y, psi = headErr, r = yawNow, cost = 0.0f;     // e: > 0 left of the line
        for (int i = 0; i < STEPS; i++) {
            const float t = SIM_DT * (i + 1);
            r += (steadyYaw(t <= 0.4f ? d : ffAt[i], v) - r) * (SIM_DT / 0.2f);
            psi += (r - v * curvAt[i]) * SIM_DT;
            e += v * std::sin(psi) * SIM_DT;
            const float ref = refAt(t);                                                // right-positive
            const float err = e + ref;
            const float latErr = v * std::sin(psi) + (ref - refAt(t - SIM_DT)) / SIM_DT; // speed across vs the S's
            // (racing drivers: the line 4x heavier, the wheel 4x freer: they steered ten times less than a player and lost
            // his line)
            const float w = (i == STEPS - 1 ? 4.0f : 1.0f) * (xdata.bRacer ? 4.0f : 1.0f);
            cost += w * (err * err + 0.09f * latErr * latErr);
        }
        const float change = d - prevSteer;
        cost += (xdata.bRacer ? 15.0f : 60.0f) * change * change * (1.0f + v / 30.0f) * frameScale;
        if (cost < bestCost) { bestCost = cost; best = d; }
    };
    const float span = xdata.bRacer ? 0.04f : 0.02f; // racing drivers look at harder corrections too
    for (int k = -8; k <= 8; k++) evaluate(dFF + k * span);
    for (int k = -6; k <= 6; k++) evaluate(prevSteer + k * 0.01f);
    // A finer look around the best
    const float coarse = best;
    for (int k = -4; k <= 4; k++) evaluate(coarse + k * 0.005f);
    return best;
}

// Creeping up to a stopped vehicle in a queue: our own pedals (the game's car-ahead logic stops ~5 m behind it)
static bool ApplyCloseUp(CVehicle* veh, ExtendedData& xdata, float* gas, float* brake) {
    // Not while getting around a blocked lane: the close-up held the brake on behind the very car it was going around
    if (xdata.closeUpTarget < 0.0f || xdata.bypassUntil || CTimer::m_snTimeInMilliseconds - xdata.lastProcessed > 200) return false;
    float forwardSpeed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    if (forwardSpeed < -0.3f) return false; // backing off: the game's
    float error = xdata.closeUpTarget - forwardSpeed;
    if (xdata.closeUpTarget <= 0.0f) { *gas = 0.0f; *brake = 1.0f; }                         // there: hold it
    else if (error > 0.2f) { *gas = std::clamp(0.2f + error * 0.25f, 0.0f, 0.5f); *brake = 0.0f; }
    else if (error < -0.3f) { *gas = 0.0f; *brake = std::clamp(-error * 0.5f, 0.2f, 1.0f); }
    else { *gas = 0.12f; *brake = 0.0f; }
    return true;
}

// Gas to keep the speed (drag + rolling resistance), roughly
static float CruiseGas(CVehicle* veh, float speed) {
    float topSpeed = std::max(GetVehicleTopSpeed(veh), 10.0f);
    return std::clamp((speed / topSpeed) * (speed / topSpeed) * 1.1f + 0.08f, 0.0f, 0.9f);
}

// Gas<->brake switches of the speed control, and its driving time (AutoTest: switches per minute)
static int pedalSwitchCount = 0;
static float pedalSeconds = 0.0f;

// Our own pedals: follow the target speed precisely instead of the game's rough gas dosing.
// Whenever the game itself wants to stop (car ahead, red light, train crossing, parking) its decision stays
static void ApplyPedalControl(CVehicle* veh, ExtendedData& xdata, float speed, float* gas, float* brake, bool* handbrake) {
    if (!cfgPedalControl) return;
    float forwardSpeed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    float target = xdata.targetSpeed;
    if (forwardSpeed < -0.5f || *handbrake) return;         // rolling backwards / maneuvering
    // Braking while not too fast = car ahead, red light, train... But a light brake for a car we see too is the game's own
    // (longer) following distance: our gap rules there, or cars kept far behind on freeways
    if (*brake > 0.05f && speed < target + 0.5f &&
        (*brake > 0.5f || xdata.obstacle != OBSTACLE_VEHICLE || xdata.gap < 6.0f || speed < 3.0f)) return;
    if (*gas <= 0.01f && speed < 2.0f) return;              // the game is holding the car still
    // Queued behind a stopped/slow vehicle (traffic light, jam): the game creeps up to it, we don't push
    bool queued = (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED) && xdata.leaderSpeed < 2.0f &&
        xdata.gap < std::max(8.0f, speed * 2.0f);
    if (queued && speed < 6.0f) return;
    const float gameBrake = *brake;

    // Like a driver holding a speed: gas from the estimate of what holds it, corrected slowly (integral) and quickly
    // (proportional); the brake only when clearly too fast (from ~5 km/h over, until ~1.5 km/h over), coasting in
    // between. It used to switch gas/brake every few frames around the target (P only, braking from 3.6 km/h over)
    const float dt = std::min(CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS, 0.1f);
    float error = target - speed;
    float gain = Lerp(0.8f, 1.25f, xdata.aggression);
    float cruiseGas = CruiseGas(veh, speed);
    if (xdata.pedalBraking ? error > -0.4f : error < -1.4f) xdata.pedalBraking = !xdata.pedalBraking;

    if (xdata.pedalBraking) {
        xdata.pedalGas = 0.0f;
        xdata.speedTrim = std::max(xdata.speedTrim - 0.05f * dt, -0.3f); // it was too fast: the estimate was high
        *gas = 0.0f;
        *brake = std::max(std::clamp((-error - 0.4f) * 0.2f * gain, 0.05f, 1.0f), gameBrake); // never less than the game wanted
    }
    else {
        // Integral only near the target (no wind-up while speeding up or when the gas is at a stop)
        if (std::abs(error) < 3.0f && xdata.pedalGas > 0.02f && xdata.pedalGas < 0.98f)
            xdata.speedTrim = std::clamp(xdata.speedTrim + error * 0.06f * dt, -0.3f, 0.3f);
        float kp = error > 0.0f ? (error > 3.0f ? 0.25f : 0.15f) * gain : 0.3f;
        float want = std::clamp(cruiseGas + xdata.speedTrim + error * kp, 0.0f, 1.0f);
        // The foot moves: up to ~2.5/s pressing, ~5/s letting go
        float delta = std::clamp(want - xdata.pedalGas, -5.0f * dt, 2.5f * dt);
        xdata.pedalGas = std::clamp(xdata.pedalGas + delta, 0.0f, 1.0f);
        *gas = xdata.pedalGas;
        *brake = 0.0f;
    }
    // A little over the target the game brakes lightly for that alone (we coast instead); hard, it has a reason
    if (gameBrake > 0.5f && !xdata.pedalBraking) { *brake = gameBrake; *gas = 0.0f; xdata.pedalGas = 0.0f; }
    signed char side = *brake > 0.1f ? -1 : (*gas > 0.1f ? 1 : 0);
    if (side != 0) {
        if (xdata.pedalSide != 0 && side != xdata.pedalSide) pedalSwitchCount++;
        xdata.pedalSide = side;
    }
    pedalSeconds += dt;
    xdata.aidFlags |= AID_PEDALS;
}

// The profile's acceleration: the gas is capped so the vehicle doesn't speed up harder than its driver would (pulling
// away from a light too, where the game's own full throttle is kept). The cap follows the measured acceleration
static void ApplyAccelLimit(CVehicle* veh, ExtendedData& xdata, float speed, float* gas, float* brake) {
    float forwardSpeed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
    // The acceleration allowed grows at the jerk limit (3 m/s3 standing, 2 at 25 m/s, more for aggressive drivers); off the
    // gas or braking it starts again from what the car is really doing
    float limit = xdata.accelLimit;
    const bool fullGasOvertake = cfgOvertakeFullThrottle && (xdata.laneState == LANE_SIGNAL_OVERTAKE || xdata.laneState == LANE_OVERTAKING ||
        (xdata.laneState == LANE_CHANGING && xdata.changeAfter == LANE_OVERTAKING));
    // (racing drivers: flat out, the traction control and stability control keep the wheels from spinning it out)
    if (cfgJerkLimit && cfgPedalControl && !fullGasOvertake && !profiles[xdata.profile].racingLogic) {
        // Starting again from what the car does, but never below 0.8 m/s2 or what holds it on the slope (from 0 it crawled
        // off the line, rolled back on hills)
        if (*gas <= 0.0f || *brake > 0.05f)
            xdata.jerkAccel = std::max({ xdata.measAccel, 0.8f, veh->GetForward().z * GRAVITY + 0.5f });
        else {
            const float jerk = Lerp(3.0f, 2.0f, std::clamp(speed / 25.0f, 0.0f, 1.0f)) * (1.0f + 0.5f * xdata.aggression);
            xdata.jerkAccel = std::min(xdata.jerkAccel + jerk * dt, 8.0f);
        }
        const float ceiling = xdata.accelLimit > 0.0f ? xdata.accelLimit : FULL_THROTTLE_ACCEL;
        if (xdata.jerkAccel < ceiling) { limit = xdata.jerkAccel; jerkLimitedFrames++; }
    }
    if (!cfgPedalControl || limit <= 0.0f || *gas <= 0.0f || *brake > 0.05f || forwardSpeed < -0.5f) {
        xdata.accelLimiting = false;
        return;
    }
    const float cruiseGas = CruiseGas(veh, speed);
    if (!xdata.accelLimiting) xdata.gasTrim = 0.1f; // first guess, corrected below
    xdata.accelLimiting = true;
    float error = limit - xdata.measAccel;
    xdata.gasTrim = std::clamp(xdata.gasTrim + error * 0.3f * dt, -cruiseGas, 1.0f);
    // The gas for the acceleration wanted goes straight in (feed-forward); the integrator only corrects (with the jerk ramp
    // starting near 0 it lagged ~2 s behind it)
    float cap = std::clamp(cruiseGas + 0.06f * limit + xdata.gasTrim + error * 0.05f, 0.05f, 1.0f);
    if (*gas > cap) {
        *gas = cap;
        xdata.aidFlags |= AID_ACCEL;
    }
    else xdata.gasTrim = std::min(xdata.gasTrim, *gas - cruiseGas - 0.06f * limit + 0.1f); // not limiting now: no wind-up
}

// Counter-steer: when the car slides, steer into the direction it's really going, like a driver catching a slide
static void ApplyCounterSteer(CVehicle* veh, ExtendedData& xdata, float speed, float* steer) {
    if (!cfgCounterSteer || speed < 6.0f) return;
    CVector2D vel = veh->m_vecMoveSpeed.To2D();
    CVector2D fwd = veh->GetForward().To2D();
    if (CVector2D::Dot(vel, fwd) <= 0.0f) return;
    float slip = WrapAngle(CGeneral::GetATanOfXY(vel.x, vel.y) - CGeneral::GetATanOfXY(fwd.x, fwd.y));
    float amount = std::clamp((std::abs(slip) - 0.12f) / 0.2f, 0.0f, 1.0f); // starts at ~7 degrees, full at ~18
    if (amount <= 0.0f) return;
    float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh); // CCarCtrl::FindMaxSteerAngle
    float counter = std::clamp(slip * 1.2f, -maxSteer, maxSteer);
    *steer += (counter - *steer) * amount;
    xdata.aidFlags |= AID_COUNTERSTEER;
}

// Wheelspin driver: on the straight, speeding up, the wheels spin (full gas, no traction control), the car kept straight:
// when it starts stepping sideways (> ~3 degrees) the gas comes back to 60% and a little counter-steer. In curves it
// drives like the others, traction control on: no sliding there (a drifting profile took bad angles and spun)
static bool WheelspinStraight(CVehicle* veh, const ExtendedData& xdata) {
    return xdata.profile == PROFILE_WHEELSPIN && veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE && std::abs(xdata.filtYawRate) < 0.08f &&
        std::abs(veh->m_fSteerAngle) < 0.12f && xdata.curveSpeed > veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * 1.2f;
}
static void ApplyWheelspin(CVehicle* veh, ExtendedData& xdata, float speed, float* steer, float* gas, float* brake) {
    if (!WheelspinStraight(veh, xdata) || *brake > 0.05f || *gas < 0.3f || speed > 45.0f) return;
    CVector2D vel = veh->m_vecMoveSpeed.To2D(), fwd = veh->GetForward().To2D();
    float slip = speed > 3.0f ? WrapAngle(CGeneral::GetATanOfXY(vel.x, vel.y) - CGeneral::GetATanOfXY(fwd.x, fwd.y)) : 0.0f;
    if (std::abs(slip) > 0.05f) {
        *gas = 0.6f;
        float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh);
        *steer = std::clamp(*steer + slip * 1.0f, -maxSteer, maxSteer);
        xdata.aidFlags |= AID_COUNTERSTEER;
    }
    else *gas = 1.0f;
}

// ABS, traction control and stability control on the pedals
static void ApplyDriverAids(CVehicle* veh, ExtendedData& xdata, float speed, float steer, float* gas, float* brake) {
    if (WheelspinStraight(veh, xdata)) return; // the wheelspin driver's straights: spinning on purpose
    eWheelState wheels[4];
    int numWheels = GetWheelStates(veh, wheels);
    bool locked = false, spinning = false;
    for (int i = 0; i < numWheels; i++) {
        locked |= wheels[i] == WHEEL_STATE_FIXED || wheels[i] == WHEEL_STATE_SKIDDING;
        spinning |= wheels[i] == WHEEL_STATE_SPINNING;
    }

    if (cfgABS && *brake > 0.2f && speed > 3.0f && locked) {
        *brake *= (frameCounter & 1) ? 0.35f : 0.8f; // pulse
        xdata.aidFlags |= AID_ABS;
    }
    // Progressive: the cut grows while the wheels spin and gives the gas back gradually once they grip (halving the gas
    // each frame they spun and giving it all back the next made the car surge and spin again, losing acceleration). More
    // spinning wheels, more cut. Not pulling away on a hill: some wheelspin there is normal, and cutting the gas made weak
    // cars roll back down the hills of Las Colinas
    if (cfgTractionControl) {
        int spinCount = 0;
        for (int i = 0; i < numWheels; i++) spinCount += wheels[i] == WHEEL_STATE_SPINNING;
        const float step = std::min(CTimer::ms_fTimeStep, 3.0f);
        const bool hillStart = speed < 5.0f && veh->GetForward().z > 0.08f;
        // Steering (a lane change, a curve): the tyres need their grip to turn, spinning they push the car straight on or
        // swing the tail. Very powerful cars (an edited Cadrona) still spun with 20% gas and ran wide in overtakes
        const bool turning = std::abs(steer) > 0.06f || xdata.laneState == LANE_CHANGING;
        const float rate = (0.06f + 0.04f * spinCount) * (turning ? 2.0f : 1.0f), maxCut = turning ? 0.95f : 0.8f;
        if (spinCount > 0 && *gas > 0.2f && !hillStart) xdata.tcCut = std::min(xdata.tcCut + rate * step, maxCut);
        else xdata.tcCut = std::max(xdata.tcCut - 0.04f * step, 0.0f);
        if (xdata.tcCut > 0.0f && *gas > 0.0f) {
            *gas *= 1.0f - xdata.tcCut;
            xdata.aidFlags |= AID_TC;
        }
    }
    if (cfgStabilityControl && speed > 10.0f && *gas > 0.3f && GetSlipAngle(veh) > 0.25f) { // sliding > 14 degrees
        *gas = 0.3f;
        xdata.aidFlags |= AID_ESC;
    }
    // The tail stepping out under power: sliding past ~5 degrees with wheels spinning, the gas comes off in proportion (at
    // 14 degrees it was already a spin for a car with that much power)
    else if (cfgStabilityControl && speed > 6.0f && *gas > 0.1f && spinning) {
        float slip = GetSlipAngle(veh);
        if (slip > 0.09f) {
            *gas *= std::clamp(1.0f - (slip - 0.09f) / 0.12f, 0.1f, 1.0f);
            xdata.aidFlags |= AID_ESC;
        }
    }
}

#include "Brain.h"

// CCarCtrl::SteerAICarWithPhysics, from every vehicle class's ProcessControl: the brain's cars lose the game's own
// manoeuvres first (Brain::BeforeSteer)
// (one per call site: each calls what was there before, the game's function or another mod's hook of it)
static uintptr_t steerNext[4] = { 0x437C20, 0x437C20, 0x437C20, 0x437C20 };
template <int k> static void __cdecl SteerAICarHookAt(CVehicle* veh) {
    ExtendedData& xdata = vehExData.Get(veh);
    if (Brain::enabled && xdata.brainOn && xdata.brainFrame == frameCounter) { Brain::BeforeSteer(veh); Brain::statSteerHook++; }
    reinterpret_cast<void(__cdecl*)(CVehicle*)>(steerNext[k])(veh);
}

static void FollowPathHook(CVehicle* veh, float* steer, float* gas, float* brake, bool* handbrake) {
    WdStage("FollowPathHook (game AI)", CPools::ms_pVehiclePool->GetIndex(veh));
    CVehicle* prev = followPathVehicle;
    followPathVehicle = veh;
    plugin::Call<0x434900, CVehicle*, float*, float*, float*, bool*>(veh, steer, gas, brake, handbrake);
    followPathVehicle = prev;

    // Cruise speed 0 (what this mod sets to hold a car behind a stopped one): FollowPath divides the traffic speed by
    // the cruise speed (FIDIV @ 0x435315) and returns NaN pedals. Cruise 0 means stand still
    if (!std::isfinite(*gas) || !std::isfinite(*brake)) {
        *gas = 0.0f;
        *brake = 1.0f;
    }
    if (!std::isfinite(*steer)) *steer = 0.0f;

    ExtendedData& xdata = vehExData.Get(veh);
    xdata.dbgGameGas = xdata.dbgGas = *gas;
    xdata.dbgGameBrake = xdata.dbgBrake = *brake;
    xdata.dbgPedalTime = CTimer::m_snTimeInMilliseconds;
    // Acceleration along the forward, smoothed (~0.15 s)
    float fwdSpeed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
    float frameDt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
    if (xdata.prevFwdFrame + 1 == frameCounter && frameDt > 0.001f) {
        float a = std::clamp((fwdSpeed - xdata.prevFwdSpeed) / frameDt, -30.0f, 30.0f);
        xdata.measAccel += (a - xdata.measAccel) * std::min(0.15f * CTimer::ms_fTimeStep, 1.0f);
    }
    else if (xdata.prevFwdFrame != frameCounter) xdata.measAccel = 0.0f;
    xdata.prevFwdSpeed = fwdSpeed;
    xdata.prevFwdFrame = frameCounter;
    if (Brain::Apply(veh, xdata, steer, gas, brake, handbrake)) return;

    // Crashout: going for it, whatever is ahead (after any backing out)
    if (CTimer::m_snTimeInMilliseconds < xdata.crashoutUntil && veh->m_autoPilot.m_nTempAction != TEMPACT_REVERSE_LEFT &&
        veh->m_autoPilot.m_nTempAction != TEMPACT_REVERSE_RIGHT && veh->m_autoPilot.m_nTempAction != TEMPACT_REVERSE) {
        // At a crawl: full force pressed against something, none from ~9 km/h. At a flat 0.8 the edited Cadrona was at
        // 20 km/h in 0.3 s and rammed a car backing out of the jam
        const float fwdSpeed = CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
        *gas = std::clamp((2.5f - fwdSpeed) * 0.35f, 0.0f, 0.8f);
        *brake = fwdSpeed > 4.0f ? 0.5f : 0.0f;
        *handbrake = false;
        xdata.dbgGas = *gas;
        xdata.dbgBrake = *brake;
        return;
    }
    if (cfgCloseUpInQueues && ApplyCloseUp(veh, xdata, gas, brake)) {
        xdata.dbgGas = *gas;
        xdata.dbgBrake = *brake;
        xdata.accelLimiting = false;
        return;
    }
    if (!xdata.valid) {
        xdata.lineBlend = 0.0f;
        // Pulling away from a stop it isn't 'valid' yet (not moving), but its driver's acceleration still applies
        if (xdata.accelLimit > 0.0f && CTimer::m_snTimeInMilliseconds - xdata.lastProcessed < 200) {
            ApplyAccelLimit(veh, xdata, veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS, gas, brake);
            xdata.dbgGas = *gas;
        }
        else xdata.accelLimiting = false;
        // Sliding at speed the mod stops driving it for a moment (a temp action, a reverse gear flick), and there the
        // game gave full gas to a car 50 degrees sideways at 140 km/h: it spun on the freeway. Counter-steer, traction
        // and stability control stay on whenever it's still moving forwards
        const float movingSpeed = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
        if (movingSpeed > 8.0f && CVector::Dot(veh->m_vecMoveSpeed, veh->GetForward()) > 0.0f && !*handbrake &&
            veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE) {
            xdata.aidFlags = 0;
            ApplyCounterSteer(veh, xdata, movingSpeed, steer);
            ApplyDriverAids(veh, xdata, movingSpeed, *steer, gas, brake);
            xdata.dbgGas = *gas;
            xdata.dbgBrake = *brake;
        }
        return;
    }
    float speed = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;

    // Racing line steering only on a clear road, inside our own lanes; traffic avoidance stays with the game
    bool trafficClose = (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED || xdata.obstacle == OBSTACLE_OBJECT) &&
        xdata.gap < std::max(25.0f, speed * 2.0f);
    // Also off with anyone beside us (e.g. the car we just overtook): the line could cut across its lane
    bool useLine = cfgRacingLine && xdata.bRacer && xdata.lineCount >= 2 && xdata.inCorridor && speed > 8.0f && !trafficClose &&
        !xdata.trafficAround;
    float step = CTimer::ms_fTimeStep;
    xdata.lineBlend = useLine ? std::min(xdata.lineBlend + 0.05f * step, 1.0f) : std::max(xdata.lineBlend - 0.25f * step, 0.0f);
    if (xdata.lineBlend > 0.0f) {
        // The racing line with the predictive steering as well (pure pursuit 30 m ahead at most was under half a second at
        // racing speeds: weaving); pure pursuit only where it can't
        float lineSteer = NAN;
        if (xdata.lineCount >= 3) {
            CVector2D ctrl[MAX_LINE_POINTS + 1];
            const int m = std::min(xdata.lineCount, MAX_LINE_POINTS);
            for (int i = 0; i < m; i++) ctrl[i + 1] = xdata.line[i].To2D();
            const CVector2D d0 = ctrl[2] - ctrl[1];
            ctrl[0] = ctrl[1] - d0 * (30.0f / std::max(d0.Magnitude(), 0.001f)); // 30 m back: the car may be past its start
            LaneLine racing;
            SplineInto(ctrl, m + 1, racing);
            int why = -1;
            if (racing.n >= 3) lineSteer = LaneControllerSteer(veh, xdata, speed, 0.0f, nullptr, why, nullptr, &racing);
        }
        if (!std::isfinite(lineSteer)) lineSteer = GetRacingLineSteer(veh, xdata, speed);
        *steer += (lineSteer - *steer) * xdata.lineBlend;
    }

    // Keeping its lane on the road: the smooth lane (not near junctions, not going round something, not on the racing line)
    if (cfgSmoothLanes && xdata.laneState != LANE_CHANGING && !xdata.bypassUntil && xdata.lineBlend <= 0.0f && speed > 5.0f &&
        veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE && xdata.distToJunctionAhead > std::max(25.0f, speed * 1.5f)) {
        CPathNode* cur = GetNode(veh->m_autoPilot.m_currentAddress);
        bool awayFromLastJunction = !cur || cur->NumberAdjNodes <= 2 ||
            (GetNodePos(cur).To2D() - veh->GetPosition().To2D()).Magnitude() > 20.0f;
        float smooth = awayFromLastJunction ? GetSmoothLaneSteer(veh, xdata, speed, static_cast<float>(veh->m_autoPilot.m_nNextLane)) : NAN;
        if (std::isfinite(smooth) && std::abs(smooth - *steer) < 0.35f) {
            *steer = smooth;
            smoothLaneFrames++;
        }
    }

    // Lane controller (see LaneControllerSteer): every lane change, and the lane keeping from 29 km/h (all of it from
    // 47 km/h); slower, and in sharp turns, the game's steering
    const float changeProgress = xdata.laneState == LANE_CHANGING ?
        (CTimer::m_snTimeInMilliseconds - xdata.changeStart) / (xdata.changeDuration * 1000.0f) : 0.0f;
    float laneCtrl = NAN;
    const bool changingLane = xdata.laneState == LANE_CHANGING;
    if (!xdata.bypassUntil && (changingLane || (veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE && xdata.lineBlend <= 0.0f))) {
        const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
        const bool changing = changingLane;
        // (signalling before a change is still keeping the lane: it handed the wheel to the game right before each change)
        const bool keeping = cfgLaneKeep && !changing && speed > 8.0f;
        const int mode = changing ? 2 : keeping ? 1 : 0;
        xdata.lkMode = mode;
        int why = -1;
        float offset = 0.0f;
        if (changing) {
            // The target lane's line, and where along the S the car should be across it over the next seconds
            const float T = std::max(xdata.changeDuration, 0.5f);
            const float span = static_cast<float>(xdata.changeTarget) - xdata.changeFromF;
            const float progressNow = changeProgress;
            auto laneAt = [&](float t) {
                const float tau = std::clamp(progressNow + t / T, 0.0f, 1.0f);
                return xdata.changeFromF + span * tau * tau * (3.0f - 2.0f * tau);
            };
            xdata.lkLaneF = laneAt(0.0f);
            const float target = static_cast<float>(xdata.changeTarget);
            laneCtrl = LaneControllerSteer(veh, xdata, speed, target, [&](float t) { return (laneAt(t) - target) * LANE_WIDTH; },
                why, &offset);
            // Really in the new lane: measured by the controller itself, along the new lane's line
            if (changeProgress >= 1.0f && std::isfinite(laneCtrl) && std::abs(offset) < 0.3f * LANE_WIDTH && !xdata.changeArrived) {
                xdata.changeArrived = true;
                xdata.changeArriveMs = CTimer::m_snTimeInMilliseconds - xdata.changeStart;
            }
        }
        else if (keeping && xdata.onGhost) {
            LaneLine gl;
            if (GhostLine(xdata, veh->m_nModelIndex, gl)) laneCtrl = LaneControllerSteer(veh, xdata, speed, 0.0f, nullptr, why, nullptr, &gl);
        }
        else if (keeping) {
            // With the wheel in the controller's hands, the game's lane is the lane the car is in: something kept putting the
            // game's lane number one lower (418 "back to the right" changes in 7 min on an empty map, the car not moving:
            // test 165953), and the controller followed it left while keep-right brought it back. Only the mod's own
            // lane changes move it now
            const int lanesHere = xdata.pathCount > 2 && xdata.pathLinkOk[1] ? xdata.pathLanes[1] : 0;
            const float nearest = std::floor(xdata.lkLaneF + 0.5f);
            if (lanesHere > 0 && xdata.lkWeight >= 1.0f && std::abs(xdata.lkLaneF - nearest) < 0.15f) { // settled in a lane
                const int held = std::clamp(static_cast<int>(nearest), 0, lanesHere - 1);
                if (held != veh->m_autoPilot.m_nNextLane) {
                    veh->m_autoPilot.m_nNextLane = static_cast<char>(held);
                    laneHoldCount++;
                }
            }
            const float target = static_cast<float>(veh->m_autoPilot.m_nNextLane);
            if (xdata.lkWeight <= 0.0f) {
                // Taking over: from where the car is, then eased to the game's lane (0.4 lanes/s)
                LaneLine line;
                BuildLaneLine(xdata, target, line);
                float along = 0.0f, right = 0.0f;
                if (line.n >= 2) ProjectOnLine(line, veh->GetPosition().To2D(), along, right);
                xdata.lkLaneF = target + std::clamp(right / LANE_WIDTH, -0.75f, 0.75f);
            }
            xdata.lkLaneF += std::clamp(target - xdata.lkLaneF, -0.4f * dt, 0.4f * dt);
            laneCtrl = LaneControllerSteer(veh, xdata, speed, xdata.lkLaneF, nullptr, why);
        }
        if (std::isfinite(laneCtrl)) {
            xdata.lkLastSteer = laneCtrl;
            xdata.lkWeight = changing ? 1.0f : std::min(xdata.lkWeight + 3.0f * dt, 1.0f);
            laneKeepFrames++;
        }
        else {
            xdata.lkWeight = std::max(xdata.lkWeight - 2.0f * dt, 0.0f);
            if (why >= 0) laneKeepOff[why]++;
        }
        const float speedShare = changing ? 1.0f : std::clamp((speed - 8.0f) / 5.0f, 0.0f, 1.0f);
        if (xdata.lkWeight > 0.0f) *steer += (xdata.lkLastSteer - *steer) * xdata.lkWeight * speedShare;
    }
    else {
        xdata.lkWeight = 0.0f;
        xdata.lkMode = 0;
    }

    if (xdata.laneState == LANE_CHANGING) {
        const float progress = changeProgress;
        // Steered until it's really in the new lane (or 60% over its time): ending on time left 82% of the changes short
        // of the lane (test 153627) and the game finished them slowly
        const bool over = progress >= 1.0f && (xdata.changeArrived || progress >= 1.6f);
        // Without the controller for a moment (a sharp turn coming, a gap in the road data) the change goes on; it only
        // ends early once its time is up
        if (over || (!std::isfinite(laneCtrl) && progress >= 1.0f)) {
            // Done (or the road ended): now it's the game's lane, and the space on the board is free again
            if (xdata.changeTarget != xdata.changeOrigin) {
                const int k = xdata.laneAction == 1 ? 1 : 0;
                if (xdata.changeArrived) { lcArrived[k]++; lcArriveS[k] += xdata.changeArriveMs / 1000.0; }
                lcAngleDeg[k] += xdata.changePeakAngle;
                lcLatG[k] += xdata.changePeakLat;
                lcMaxAngleDeg[k] = std::max(lcMaxAngleDeg[k], xdata.changePeakAngle);
                lcMaxLatG[k] = std::max(lcMaxLatG[k], xdata.changePeakLat);
            }
            veh->m_autoPilot.m_nCurrentLane = veh->m_autoPilot.m_nNextLane = static_cast<char>(xdata.changeTarget);
            xdata.laneState = xdata.changeAfter;
            ReleaseLaneSpace(veh);
        }
        else xdata.lineBlend = 0.0f;
    }

    // Weaving: three reversals of a clear yaw rate (> 0.15 rad/s) within 4 s above 54 km/h. A lane change is two at most
    if (speed > 15.0f && std::abs(xdata.filtYawRate) > 0.15f) {
        const int side = xdata.filtYawRate > 0.0f ? 1 : -1;
        const unsigned int nowMs = CTimer::m_snTimeInMilliseconds;
        if (nowMs - xdata.weaveSeen > 4000) {
            xdata.weaveSign = 0;
            xdata.weaveFlips[0] = xdata.weaveFlips[1] = xdata.weaveFlips[2] = 0;
        }
        xdata.weaveSeen = nowMs;
        if (side != xdata.weaveSign) {
            if (xdata.weaveSign) {
                xdata.weaveFlips[0] = xdata.weaveFlips[1];
                xdata.weaveFlips[1] = xdata.weaveFlips[2];
                xdata.weaveFlips[2] = nowMs;
                if (xdata.weaveFlips[0] && nowMs - xdata.weaveFlips[0] < 4000) {
                    weaveEvents++;
                    if (veh == weaveWatch) weaveEventsWatched++;
                    xdata.weaveFlips[0] = xdata.weaveFlips[1] = xdata.weaveFlips[2] = 0;
                }
            }
            xdata.weaveSign = side;
        }
    }

    // Going round a blocked lane (the game's bike logic): never off the edge of the road. It steered the car off a bridge.
    // Right: not past the rightmost lane. Left: on freeways and one-way roads not past the leftmost lane (elsewhere the
    // oncoming lanes are how it gets round)
    if (xdata.bypassUntil) {
        const CAutoPilot& ap = veh->m_autoPilot;
        CPathNode* curr = GetNode(ap.m_currentAddress);
        CPathNode* next = GetNode(ap.m_startingRouteNode);
        CCarPathLink* link = curr && next ? GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode) : nullptr;
        if (link) {
            int lanes = LanesToward(link, ap.m_startingRouteNode);
            int oncoming = LanesToward(link, ap.m_currentAddress);
            CVector2D d = (GetNodePos(next) - GetNodePos(curr)).To2D();
            float len = d.Magnitude();
            if (lanes > 0 && len > 0.5f) {
                d *= 1.0f / len;
                const CVector2D r(d.y, -d.x);
                const CVector2D linkPos(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
                const float ow = link->OneWayLaneOffset();
                const CVector2D pos = veh->GetPosition().To2D();
                float laneF = CVector2D::Dot(pos - linkPos, r) / LANE_WIDTH - ow;
                float headingSide = CVector2D::Dot(veh->GetForward().To2D(), r); // > 0: heading right
                bool leftLimited = oncoming == 0 || next->Speed >= 2;
                float clampTo = laneF;
                if (laneF > lanes - 0.5f && headingSide > -0.05f) clampTo = static_cast<float>(lanes - 1);
                else if (leftLimited && laneF < -0.5f && headingSide < 0.05f) clampTo = 0.0f;
                if (clampTo != laneF) {
                    CVector2D target = linkPos + d * (CVector2D::Dot(pos - linkPos, d) + 8.0f) + r * ((ow + clampTo) * LANE_WIDTH);
                    *steer = SteerTowards(veh, target);
                }
            }
        }
    }

    // Narrow roads (measured): the body kept 0.3 m inside the asphalt. Only when it's about to cross the edge and still heading
    // out; inside it the game's lane stands
    if (cfgRoadEdges && !roadEdges.empty() && speed > 2.0f && veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE && !xdata.bypassUntil) {
        const UInt16 raw = *reinterpret_cast<const UInt16*>(&veh->m_autoPilot.m_nNextPathNodeInfo);
        auto it = raw == 0xFFFF ? roadEdges.end() : roadEdges.find(((raw >> 10) << 16) | (raw & 0x3FF));
        CCarPathLink* link = it != roadEdges.end() ? LinkFromAddress(veh->m_autoPilot.m_nNextPathNodeInfo) : nullptr;
        if (link) {
            CVector2D d(link->m_nDirX / 100.0f, link->m_nDirY / 100.0f);
            const float dl = d.Magnitude();
            if (dl > 0.3f) {
                d *= 1.0f / dl;
                const CVector2D r(d.y, -d.x), lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
                const CVector2D pos = veh->GetPosition().To2D(), fwd = veh->GetForward().To2D();
                const float lat = CVector2D::Dot(pos - lp, r), along = CVector2D::Dot(pos - lp, d);
                CVector mn, mx;
                GetEntityDimensions(veh, mn, mx);
                const float hw = std::max(mx.x, -mn.x);
                const float hi = it->second.second - hw - 0.3f, lo = -(it->second.first - hw - 0.3f);
                const float heading = CVector2D::Dot(fwd, r); // > 0: heading right of the link's direction
                if (hi > lo && std::abs(along) < 40.0f && ((lat > hi && heading > -0.02f) || (lat < lo && heading < 0.02f))) {
                    const float s = CVector2D::Dot(fwd, d) >= 0.0f ? 1.0f : -1.0f;
                    const CVector2D target = lp + d * (along + s * std::max(8.0f, speed * 0.8f)) + r * std::clamp(lat, lo, hi);
                    *steer = SteerTowards(veh, target);
                    roadEdgeFrames++;
                }
            }
        }
    }

    // Bike weaving into someone beside it (the game's bike logic doesn't look sideways): straight along the road instead
    if (CTimer::m_snTimeInMilliseconds < xdata.bikeHoldUntil) {
        *steer = SteerTowards(veh, veh->GetPosition().To2D() + xdata.bikeRoadDir * std::clamp(speed * 1.2f, 10.0f, 30.0f));
    }

    // Close behind a vehicle and closing in at low speed: full brakes. The AI's own braking near standstill is soft (it
    // aims at the cruise speed), and in queues at lights cars still rolling at 5-12 km/h with "stop" asked bumped the one
    // ahead: most of the contacts in dense traffic
    bool lowSpeedBrake = false; // applied last (pedal control would undo it)
    if (xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderVeh && speed < 8.0f && !xdata.bypassUntil &&
        CTimer::m_snTimeInMilliseconds - xdata.lastProcessed < 300) {
        float closing = speed - std::max(xdata.leaderSpeed, 0.0f);
        if (closing > 0.3f && xdata.gap < 1.2f + speed * 0.6f + closing * closing / 6.0f) {
            lowSpeedBrake = true;
            if (CTimer::m_snTimeInMilliseconds - xdata.lowBrakeTime > 2000) lowSpeedBrakeCount++;
            xdata.lowBrakeTime = CTimer::m_snTimeInMilliseconds;
        }
    }

    // Long vehicles (trucks, buses): the game steers the front onto the path, and the rear wheels cut inside the turn by
    // ~L^2/2R (the cement truck ran over kerbs and pavements). Steering atan(sin d) instead of d puts the rear axle on the
    // path: the front swings wider, as truck drivers do. Same for small angles, 36 -> 30 degrees in a tight turn
    CVector bodyMin, bodyMax;
    GetEntityDimensions(veh, bodyMin, bodyMax);
    const bool longVehicle = GetWheelBase(veh, bodyMin, bodyMax) > 4.5f;
    if (longVehicle && std::isfinite(*steer)) *steer = std::atan(std::sin(*steer));

    // Turning: someone on the outside of the turn (beside us, or coming the other way on that side): turn tighter and ease
    // off. Cars swung wide in turns into the next lane and the oncoming one (long vehicles only ease off: tighter put their
    // rear wheels on the pavement)
    // Only real turns (radius under ~45 m: junctions, hairpins) or slow: from a yaw rate of 0.15 rad/s it fired in gentle
    // freeway bends (186 m at 100 km/h) with a car in the next lane, braking at 35%, and the overtake never happened
    const bool realTurn = std::abs(xdata.filtYawRate) > 0.15f && (std::abs(xdata.filtYawRate) / std::max(speed, 1.0f) > 1.0f / 45.0f || speed < 10.0f);
    if (cfgTurnSideGuard && speed > 3.0f && realTurn && veh->m_nVehicleSubClass != VEHICLE_BIKE) {
        const int outside = xdata.filtYawRate > 0.0f ? 1 : -1; // turning left: the right side is the outside
        CVector mn, mx;
        GetEntityDimensions(veh, mn, mx);
        const CVector2D pos = veh->GetPosition().To2D(), fwd = veh->GetForward().To2D(), right = veh->GetRight().To2D();
        const float halfWidth = std::max(mx.x, -mn.x);
        bool threat = false, intruding = false;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize && !threat; i++) {
            CVehicle* o = CPools::ms_pVehiclePool->GetAt(i);
            if (!o || o == veh || std::abs(o->GetPosition().z - veh->GetPosition().z) > 3.0f) continue;
            CVector2D d = o->GetPosition().To2D() - pos;
            if (d.MagnitudeSqr() > 30.0f * 30.0f) continue;
            float lat = CVector2D::Dot(d, right) * outside, lon = CVector2D::Dot(d, fwd);
            CVector omn, omx;
            GetEntityDimensions(o, omn, omx);
            float oHalf = std::max(omx.x, -omn.x);
            // Beside us on the outside, within about a lane
            bool beside = lat > 0.0f && lat < halfWidth + oHalf + 2.5f && lon > mn.y - omx.y - 1.0f && lon < mx.y + omx.y + 2.0f;
            // Ahead on the outside, coming towards us (the oncoming lanes we'd swing into)
            float closing = -CVector2D::Dot((o->m_vecMoveSpeed.To2D() - veh->m_vecMoveSpeed.To2D()) * GAME_SPEED_TO_MPS, d * (1.0f / std::max(d.Magnitude(), 0.1f)));
            bool oncoming = lat > 0.0f && lat < halfWidth + oHalf + 4.0f && lon > 0.0f && lon < 25.0f && closing > 3.0f &&
                CVector2D::Dot(o->GetForward().To2D(), fwd) < -0.3f;
            threat = beside || oncoming;
            // Within ~0.6 m of our side: really in the way (a car merely in the next lane only makes us ease off)
            intruding = threat && (oncoming || lat < halfWidth + oHalf + 0.6f);
        }
        if (threat) {
            float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh);
            if (!longVehicle) *steer = std::clamp(*steer - outside * 0.12f, -maxSteer, maxSteer); // towards the inside
            *gas = std::min(*gas, intruding ? 0.15f : 0.5f);
            if (intruding && speed > 6.0f) *brake = std::max(*brake, 0.35f);
            if (CTimer::m_snTimeInMilliseconds - xdata.turnGuardTime > 2000) turnGuardCount++;
            xdata.turnGuardTime = CTimer::m_snTimeInMilliseconds;
        }
    }

    // Handbrake turn: into a tight turn (> ~55 degrees) at the junction, still pointing well away from the exit road and
    // too fast to just steer round: a short pull of the handbrake swings the tail, then back on the gas out of it
    const unsigned int nowMs = CTimer::m_snTimeInMilliseconds;
    bool handbrakeTurn = false;
    // (from ~25 km/h, within 15 m of the junction: tighter than that it fired once in two trips)
    if (xdata.handbrakeCapable && xdata.turnAngle > 0.95f && xdata.turnDist < 15.0f && xdata.turnDist > -15.0f &&
        speed > 7.0f && speed < 30.0f && veh->GetNumContactWheels() == 4 && !(xdata.obstacle != OBSTACLE_NONE && xdata.gap < 12.0f))
    {
        CVector2D fwd = veh->GetForward().To2D();
        float err = std::atan2(CVector2D::Cross(fwd, xdata.turnExitDir), CVector2D::Dot(fwd, xdata.turnExitDir)); // > 0: exit to the left
        bool steeringIn = (err > 0.0f) == (*steer > 0.0f) && std::abs(*steer) > 0.15f;
        if (nowMs >= xdata.handbrakeUntil && nowMs - xdata.handbrakeLast > 4000 && std::abs(err) > 0.75f && steeringIn) {
            xdata.handbrakeUntil = nowMs + static_cast<unsigned int>(Lerp(300.0f, 600.0f, std::clamp((speed - 7.0f) / 14.0f, 0.0f, 1.0f)));
            xdata.handbrakeLast = nowMs;
            handbrakeTurnCount++;
        }
        // Rotated enough: let go
        if (nowMs < xdata.handbrakeUntil && std::abs(err) < 0.45f) xdata.handbrakeUntil = nowMs;
    }
    if (nowMs < xdata.handbrakeUntil) handbrakeTurn = true;

    xdata.aidFlags = 0;
    if (!handbrakeTurn) ApplyCounterSteer(veh, xdata, speed, steer);
    ApplyPedalControl(veh, xdata, speed, gas, brake, handbrake);
    ApplyAccelLimit(veh, xdata, speed, gas, brake);
    if (cfgNeuralDriver) NeuralDriver::Pedal(veh, xdata, speed, gas, brake);
    ApplyDriverAids(veh, xdata, speed, *steer, gas, brake);
    ApplyWheelspin(veh, xdata, speed, steer, gas, brake);
    if (lowSpeedBrake) { *gas = 0.0f; *brake = 1.0f; }
    // Running wide (full lock, turning under 75% of the road's curve): off the gas and on the brakes, as a driver does
    if (xdata.lkUndersteer && xdata.lkCurvFrame + 3 >= frameCounter && !handbrakeTurn) {
        *gas = 0.0f;
        *brake = std::max(*brake, 0.5f);
        understeerAidFrames++;
    }
    // Steering smoothed at speed: the game steers from road node to road node, a 0.03-0.05 rad jolt at each, and at
    // 110 km/h that's 0.5-1.5 g sideways for an instant (the measured turn trace): tall cars were thrown about. A
    // first-order filter, 0 s at 10 m/s up to 0.15 s from 30 m/s: the jolts become ramps, and a big correction is only
    // 0.15 s late. A rate limit (2 down to 0.25 rad/s) was later the bigger the correction: at a wide angle the car
    // overshot, steered back late and zig-zagged. Not while sliding (counter-steer), on the handbrake, braking hard or
    // right after a crash
    if (cfgSteerRateLimit && veh->m_nVehicleSubClass == VEHICLE_AUTOMOBILE) {
        const bool sameRun = xdata.lastSteerFrame + 1 == frameCounter || xdata.lastSteerFrame == frameCounter;
        // A hit is a damage record, not m_nLastCollisionTime: that one is stamped by the body touching the road too, and
        // kept every car exempt the whole test (0 frames limited while the wheel jumped 0.07 rad in 100 ms at 120 km/h)
        // (from the last frame: the hook runs before ProcessControl clears it). Over 10: a bumper grazing a dip isn't a hit
        if (veh->m_pDamageEntity && veh->m_fDamageIntensity > 10.0f) xdata.lastImpactMs = nowMs;
        const int why = !sameRun ? 0 : handbrakeTurn ? 1 : GetSlipAngle(veh) > 0.1f ? 2 : *brake > 0.6f ? 3 :
            xdata.lastImpactMs && nowMs - xdata.lastImpactMs < 1000 ? 4 : -1;
        if (why >= 0 && speed > 10.0f) steerRateExempt[why]++;
        if (why < 0 && speed > 10.0f) {
            const float tau = Lerp(0.0f, 0.08f, std::clamp((speed - 10.0f) / 20.0f, 0.0f, 1.0f));
            const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
            const float smoothed = xdata.lastSteerOut + (*steer - xdata.lastSteerOut) * (dt / (tau + dt));
            if (std::abs(smoothed - *steer) > 0.005f) steerRateLimitedFrames++;
            *steer = smoothed;
        }
        xdata.lastSteerOut = *steer;
        xdata.lastSteerFrame = frameCounter;
    }
    if (handbrakeTurn) {
        *handbrake = true;
        *brake = 0.0f;
        *gas = std::max(*gas, 0.3f);
        float maxSteer = plugin::CallAndReturn<float, 0x427FE0, CVehicle*>(veh); // full lock into the turn
        *steer = std::copysign(maxSteer, *steer);
    }
    xdata.dbgGas = *gas;
    xdata.dbgBrake = *brake;
}

// Route planning: CCarCtrl::PickNextNodeRandomly tries the junction exits in the order given by
// CCarCtrl::InitSequence, starting at SequenceRandomOffset, and takes the first one that passes its checks
// (lanes, one-way, etc). We make it try our planned exit first; if it's not legal the game goes on as usual
// The exit the route (or the junction plan) takes at the junction the vehicle has just reached
static CNodeAddress PlannedExit(CVehicle* veh, ExtendedData& xdata) {
    const CAutoPilot& ap = veh->m_autoPilot;
    if (cfgDestinations) {
        int last = static_cast<int>(xdata.route.size()) - 1;
        for (int i = std::max(xdata.routePos, 1); i < last && i <= xdata.routePos + 8; i++)
            if (xdata.route[i] == ap.m_currentAddress && xdata.route[i - 1] == ap.field_8) return xdata.route[i + 1];
    }
    for (int p = 0; p < xdata.planCount; p++)
        if (xdata.plans[p].junction == ap.m_currentAddress && xdata.plans[p].from == ap.field_8) return xdata.plans[p].exit;
    return CNodeAddress();
}

static void __cdecl InitSequenceForVehicle(int numElements, CVehicle* veh) {
    plugin::Call<0x421740, int>(numElements); // CCarCtrl::InitSequence
    if (!cfgRoutePlanning || !veh) return;
    ExtendedData& xdata = vehExData.Get(veh);
    xdata.forcedExit = CNodeAddress();
    if (CTimer::m_snTimeInMilliseconds - xdata.lastProcessed > 500) return; // not driven by the mod

    const CAutoPilot& ap = veh->m_autoPilot; // already shifted: current = the junction, field_8 = where we came from
    CPathNode* junctionNode = GetNode(ap.m_currentAddress);
    if (!junctionNode || junctionNode->NumberAdjNodes != numElements) return;
    xdata.forcedExit = PlannedExit(veh, xdata);
    auto force = [&](const CNodeAddress& exit) {
        for (int k = 0; k < numElements; k++) {
            if (GetAdjacentNode(junctionNode, ap.m_currentAddress, k) == exit) {
                CCarCtrl::SequenceRandomOffset = k; // first index tried is SequenceRandomOffset % numElements
                seqPlanApplied++;
                return true;
            }
        }
        return false;
    };
    // The route: its node after this junction (when we came from its node before it)
    if (cfgDestinations) {
        int last = static_cast<int>(xdata.route.size()) - 1;
        for (int i = std::max(xdata.routePos, 1); i < last && i <= xdata.routePos + 8; i++) {
            if (xdata.route[i] == ap.m_currentAddress && xdata.route[i - 1] == ap.field_8) { if (force(xdata.route[i + 1])) return; break; }
        }
    }
    for (int p = 0; p < xdata.planCount; p++) {
        if (xdata.plans[p].junction != ap.m_currentAddress || xdata.plans[p].from != ap.field_8) continue;
        CPathNode* junction = GetNode(ap.m_currentAddress);
        if (!junction || junction->NumberAdjNodes != numElements) return;
        for (int k = 0; k < numElements; k++) {
            if (GetAdjacentNode(junction, ap.m_currentAddress, k) == xdata.plans[p].exit) {
                CCarCtrl::SequenceRandomOffset = k; // first index tried is SequenceRandomOffset % numElements
                seqPlanApplied++;
                return;
            }
        }
        return;
    }
    if (numElements > 2) seqNoPlan++;
}

// The game's checks for each exit (0x42DAB0 "appropriate node": "don't wander here", unused roads, special nodes,
// vehicle type...) refused the route's exit and sent the car another way, lost. The route's exit is taken whenever it's
// a legal way to drive: lanes towards it, not a U-turn, not into water. Called instead of 0x42DAB0 at 0x42E18B
static int forcedExitCount = 0;
static bool __cdecl ForceRouteExit(CVehicle* veh, uint32_t candidateRaw) {
    if (!cfgRoutePlanning || !veh) return false;
    ExtendedData& xdata = vehExData.Get(veh);
    if (CTimer::m_snTimeInMilliseconds - xdata.lastProcessed > 500 || xdata.forcedExit.IsEmpty()) return false;
    CNodeAddress candidate;
    memcpy(&candidate, &candidateRaw, sizeof(candidate));
    if (!(candidate == xdata.forcedExit)) return false;
    const CAutoPilot& ap = veh->m_autoPilot;
    CPathNode* junction = GetNode(ap.m_currentAddress);
    CPathNode* exitNode = GetNode(candidate);
    if (!junction || !exitNode || candidate == ap.field_8 || exitNode->WaterNode != junction->WaterNode) return false;
    CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, junction, candidate);
    if (!link || LanesToward(link, candidate) <= 0) return false;
    forcedExitCount++;
    return true;
}
static uintptr_t gameExitCheck = 0x42DAB0, gameExitTaken = 0x42E468;
static void __declspec(naked) ExitCheckHook() {
    __asm {
        push dword ptr [esp + 10h] // the exit tried (4th argument)
        push dword ptr [esp + 8]   // the vehicle (1st argument)
        call ForceRouteExit
        add esp, 8
        test al, al
        jnz taken
        jmp dword ptr [gameExitCheck] // the game's own check, same arguments and return address
    taken:
        add esp, 1Ch                  // return address + the 6 arguments
        jmp dword ptr [gameExitTaken] // where PickNextNodeRandomly goes with the exit it chose
    }
}

// Call @ 0x42E039 inside PickNextNodeRandomly; the vehicle is in esi there
static void __declspec(naked) InitSequenceHook() {
    __asm {
        push esi
        push dword ptr [esp + 8]
        call InitSequenceForVehicle
        add esp, 8
        ret
    }
}

static float CurveSpeedMultiplierHook(float angle, float minAngle, float maxAngle, float minMult) {
    if (followPathVehicle && vehExData.Get(followPathVehicle).valid) return 1.0f;
    return plugin::CallAndReturn<float, 0x4224E0, float, float, float, float>(angle, minAngle, maxAngle, minMult);
}

///////////////////////////////////////////////////////////////////////////////////////////////////
// Horns

static void __fastcall CustomPlayHornIfNecessary(CAutomobile* _this) {
    if (CGeneral::GetRandomNumberInRange(0, cfgHornsThreshold) == 0) {
        if (_this->m_autoPilot.m_nCarCtrlFlags & 3) {
            if (cfgNoBicycleHorns && _this->m_nVehicleSubClass == VEHICLE_BMX) return;
            if (!_this->HasCarStoppedBecauseOfLight()) _this->PlayCarHorn();
        }
    }
}

struct MoreCustomPlayHornIfNecessary {
    void operator()(injector::reg_pack& regs) {
        if (CGeneral::GetRandomNumberInRange(0, cfgHornsThreshold) == 0) {
            auto bike = reinterpret_cast<CVehicle*>(regs.esi);
            if (cfgNoBicycleHorns && bike->m_nVehicleSubClass == VEHICLE_BMX) return;
            bike->PlayCarHorn();
        }
    }
};

///////////////////////////////////////////////////////////////////////////////////////////////////
// Missing keys keep the default value

static void ReadIniFloat(CIniReader& ini, const char* key, float& value) {
    value = ini.ReadFloat("Settings", key, value);
    lg << key << " = " << std::fixed << value << "\n";
}

static void ReadIniInt(CIniReader& ini, const char* key, int& value) {
    value = ini.ReadInteger("Settings", key, value);
    lg << key << " = " << value << "\n";
}

static void ReadIniBool(CIniReader& ini, const char* key, bool& value) {
    value = ini.ReadInteger("Settings", key, value ? 1 : 0) == 1;
    lg << key << " = " << (value ? "true" : "false") << "\n";
}

// One section per profile, [Profile.Calm] ... [Profile.MaxPerformance]
static void ReadProfiles(CIniReader& ini) {
    for (int i = 0; i < NUM_PROFILES; i++) {
        DriverProfile& p = profiles[i];
        const char* sec = profileSections[i];
        p.chance = std::max(ini.ReadInteger(sec, "Chance", p.chance), 0);
        p.speedMult = std::max(ini.ReadFloat(sec, "SpeedMult", p.speedMult), 0.2f);
        p.accel = std::max(ini.ReadFloat(sec, "Acceleration", p.accel), 0.3f);
        p.decel = std::max(ini.ReadFloat(sec, "Deceleration", p.decel), 0.5f);
        p.timeGap = std::max(ini.ReadFloat(sec, "TimeGap", p.timeGap), 0.2f);
        p.minGap = std::max(ini.ReadFloat(sec, "MinGap", p.minGap), 0.3f);
        p.cornerGrip = std::clamp(ini.ReadFloat(sec, "CornerGrip", p.cornerGrip), 0.1f, 1.5f);
        p.topSpeedUse = std::clamp(ini.ReadFloat(sec, "TopSpeedUse", p.topSpeedUse), 0.2f, 1.0f);
        p.overtakeRatio = std::clamp(ini.ReadFloat(sec, "OvertakeSpeedRatio", p.overtakeRatio), 0.0f, 1.0f);
        p.laneChangeInterval = std::max(ini.ReadFloat(sec, "LaneChangeInterval", p.laneChangeInterval), 1.0f);
        p.aggression = std::clamp(ini.ReadFloat(sec, "Aggression", p.aggression), 0.0f, 1.0f);
        p.keepRight = std::clamp(ini.ReadInteger(sec, "KeepRight", p.keepRight), -1, 2);
        p.lightApproach = ini.ReadFloat(sec, "LightApproachSpeed", p.lightApproach);
        p.racingLogic = ini.ReadInteger(sec, "RacingLogic", p.racingLogic ? 1 : 0) == 1;
        p.ignoreRoadLimit = ini.ReadInteger(sec, "IgnoreRoadSpeed", p.ignoreRoadLimit ? 1 : 0) == 1;
        p.runRedLights = ini.ReadInteger(sec, "RunRedLights", p.runRedLights ? 1 : 0) == 1;
        lg << Format("[%s] chance %d speed x%.2f accel %.1f decel %.1f gap %.1fs/%.1fm grip %.2f top %.2f overtake %.2f "
            "interval %.0fs aggr %.2f keepRight %d light %.0f racing %d ignoreRoad %d redLights %d\n", sec, p.chance, p.speedMult,
            p.accel, p.decel, p.timeGap, p.minGap, p.cornerGrip, p.topSpeedUse, p.overtakeRatio, p.laneChangeInterval, p.aggression,
            p.keepRight, p.lightApproach, p.racingLogic, p.ignoreRoadLimit, p.runRedLights);
    }
}
///////////////////////////////////////////////////////////////////////////////////////////////////

static std::string DriverTypeName(CVehicle* veh) { return profileNames[vehExData.Get(veh).profile]; }

#include "AutoTest.h"
#include "ProvingGround.h"
#include "TownDraw.h"
static std::string townFile;

class RealTrafficFix {
public:
    RealTrafficFix() {
        std::string dir = GetModuleDir();
        lg.open(dir + "RealTrafficFix.log", std::fstream::out | std::fstream::trunc);
        lg << MOD_VERSION << std::endl;

        unsigned int gameVersion = GetGameVersion();
        if (gameVersion != GAME_10US_COMPACT && gameVersion != GAME_10US_HOODLUM) {
            lg << "Unsupported game version (" << gameVersion << "). Only GTA SA 1.0 US is supported. Mod disabled.\n";
            lg.flush();
            return;
        }

        CIniReader ini(dir + "RealTrafficFix.ini");
        ReadIniBool(ini, "TestMode", cfgTestMode);
        ReadIniInt(ini, "DebugLevel", cfgDebugLevel);
        cfgDebugLevel = std::clamp(cfgDebugLevel, 1, 2);
        AutoTest::Init(dir);
        ProvingGround::Init(dir);
        ReadIniInt(ini, "DebugToggleKey", cfgDebugToggleKey);
        ReadIniFloat(ini, "DebugDistance", cfgDebugDistance);
        ReadIniBool(ini, "OnlyInNormal", cfgOnlyInNormal);
        ReadIniBool(ini, "FixGroundStuck", cfgFixGroundStuck);
        ReadIniInt(ini, "GroundStuckAttempts", cfgGroundStuckAttempts);
        ReadIniBool(ini, "UseBikeLogicOnCars", cfgUseBikeLogicOnCars);
        ReadIniBool(ini, "UseBikeLogicOnBicycles", cfgUseBikeLogicOnBicycles);
        ReadIniBool(ini, "BicyclesDontStopForRed", cfgBicyclesDontStopForRed);
        ReadIniBool(ini, "NoBicycleHorns", cfgNoBicycleHorns);
        ReadIniBool(ini, "CheckObjects", cfgCheckObjects);
        ReadIniBool(ini, "SlowVehiclesSlowLane", cfgSlowVehiclesSlowLane);
        ReadIniBool(ini, "AvoidVehiclesChangingLane", cfgAvoidVehiclesChangingLane);

        ReadIniFloat(ini, "TurningSpeedDecrease", cfgTurningSpeedDecrease);
        ReadIniFloat(ini, "CruiseMinSpeed", cfgCruiseMinSpeed);
        ReadIniFloat(ini, "CruiseMaxSpeed", cfgCruiseMaxSpeed);
        ReadIniFloat(ini, "FrontMultDist", cfgFrontMultDist);
        ReadIniFloat(ini, "SidesSpeedOffsetDiv", cfgSidesSpeedOffsetDiv);
        ReadIniFloat(ini, "CheckGroundHeight", cfgCheckGroundHeight);
        ReadIniFloat(ini, "FinalGroundHeight", cfgFinalGroundHeight);
        ReadIniFloat(ini, "HeightDiffLimit", cfgHeightDiffLimit);
        ReadIniInt(ini, "HornsThreshold", cfgHornsThreshold);
        ReadIniFloat(ini, "BicycleSpeedMult", cfgBicycleSpeedMult);
        ReadIniFloat(ini, "BicycleCruiseMaxSpeed", cfgBicycleCruiseMaxSpeed);
        ReadIniFloat(ini, "BumpSearchRadius", cfgBumpSearchRadius);
        ReadIniFloat(ini, "BumpSearchDistMult", cfgBumpSearchDistMult);
        ReadIniFloat(ini, "BumpSpeedDiv", cfgBumpSpeedDiv);
        ReadIniInt(ini, "BumpModelStart", cfgBumpModelStart);
        ReadIniInt(ini, "BumpModelEnd", cfgBumpModelEnd);
        ReadIniInt(ini, "SearchBumpFramesDelay", cfgSearchBumpFramesDelay);

        ReadIniInt(ini, "SensorInterval", cfgSensorInterval);
        ReadIniInt(ini, "SensorIntervalFar", cfgSensorIntervalFar);
        ReadIniFloat(ini, "SensorFarDistance", cfgSensorFarDistance);


        ReadIniBool(ini, "ReplaceGameCurveBraking", cfgReplaceGameCurveBraking);
        ReadIniBool(ini, "HeadingLimiter", cfgHeadingLimiter);
        ReadIniBool(ini, "TrafficLightDetection", cfgTrafficLightDetection);
        ReadIniFloat(ini, "LightStopMargin", cfgLightStopMargin);
        ReadIniFloat(ini, "BikeGapExtra", cfgBikeGapExtra);
        ReadIniFloat(ini, "HeadingGripMargin", cfgHeadingGripMargin);
        ReadIniFloat(ini, "PassRequestMinDiff", cfgPassRequestMinDiff);
        ReadIniBool(ini, "HandbrakeTurns", cfgHandbrakeTurns);
        ReadIniFloat(ini, "RejoinRouteFactor", cfgRejoinRouteFactor);
        ReadIniBool(ini, "RouteFixes", cfgRouteFixes);
        ReadIniBool(ini, "AmbientSpawn", cfgAmbientSpawn);
        ReadIniFloat(ini, "AmbientSpawnMinDist", cfgAmbientMinDist);
        ReadIniFloat(ini, "AmbientSpawnMaxDist", cfgAmbientMaxDist);
        ReadIniFloat(ini, "AmbientSpawnFill", cfgAmbientFill);
        cfgAmbientTarget = ini.ReadInteger("Settings", "AmbientSpawnTarget", cfgAmbientTarget);
        ReadIniFloat(ini, "AmbientLaneSpacing", cfgAmbientLaneSpacing);
        ReadIniFloat(ini, "AmbientKeepDist", cfgAmbientKeepDist);
        ReadIniFloat(ini, "DespawnOffScreen", cfgDespawnOffScreen);
        ReadIniFloat(ini, "DespawnOnScreen", cfgDespawnOnScreen);
        cfgAmbientInterval = ini.ReadInteger("Settings", "AmbientSpawnInterval", cfgAmbientInterval);
        ReadIniFloat(ini, "HandbrakeEntryBoost", cfgHandbrakeEntryBoost);
        ReadIniFloat(ini, "JunctionGripFactor", cfgJunctionGripFactor);
        ReadIniBool(ini, "TurnSideGuard", cfgTurnSideGuard);
        ReadIniBool(ini, "V2VOvertakes", cfgV2VOvertakes);
        ReadIniBool(ini, "JunctionFirstCome", cfgJunctionFirstCome);
        ReadIniFloat(ini, "UnplannedJunctionSpeed", cfgUnplannedJunctionSpeed);
        ReadIniFloat(ini, "CurveGripUseMin", cfgCurveUseMin);
        ReadIniFloat(ini, "CurveGripUseMax", cfgCurveUseMax);
        ReadIniFloat(ini, "CurveBrakeUseMin", cfgCurveBrakeUseMin);
        ReadIniFloat(ini, "CurveBrakeUseMax", cfgCurveBrakeUseMax);

        ReadIniFloat(ini, "SensorHeight", cfgSensorHeight);
        ReadIniFloat(ini, "WallNormalZ", cfgWallNormalZ);
        ReadIniBool(ini, "RoutePlanning", cfgRoutePlanning);
        ReadIniBool(ini, "RacingLine", cfgRacingLine);
        ReadIniFloat(ini, "RacingLineMargin", cfgRacingLineMargin);
        ReadIniBool(ini, "AdaptiveLimits", cfgAdaptiveLimits);
        ReadIniFloat(ini, "LearnedDecelUse", cfgLearnedDecelUse);
        ReadIniBool(ini, "ABS", cfgABS);
        ReadIniBool(ini, "TractionControl", cfgTractionControl);
        ReadIniBool(ini, "JerkLimit", cfgJerkLimit);
        ReadIniBool(ini, "StopAndGo", cfgStopAndGo);
        ReadIniBool(ini, "SteerModel", cfgSteerModel);
        ReadIniBool(ini, "SteerRateLimit", cfgSteerRateLimit);
        ReadIniBool(ini, "LaneKeep", cfgLaneKeep);
        ReadIniBool(ini, "KinematicSteer", cfgKinematicSteer);
        ReadIniBool(ini, "Brain", Brain::enabled);
        ReadIniFloat(ini, "BrainPoliteness", Brain::cfgPoliteness);
        ReadIniFloat(ini, "BrainChangeThreshold", Brain::cfgChangeThreshold);
        ReadIniFloat(ini, "BrainMinChangeInterval", Brain::cfgMinChangeInterval);
        ReadIniFloat(ini, "BrainReturnBlock", Brain::cfgReturnBlock);
        ReadIniFloat(ini, "BrainHeadwayCalm", Brain::cfgHeadwayCalm);
        ReadIniFloat(ini, "BrainHeadwayAggressive", Brain::cfgHeadwayAggressive);
        ReadIniFloat(ini, "BrainCornerUse", Brain::cfgCornerUse);
        ReadIniFloat(ini, "BrainSideClearance", Brain::cfgSideClearance);
        ReadIniBool(ini, "NeuralDriver", cfgNeuralDriver);
        ReadIniFloat(ini, "NeuralResidual", NeuralDriver::residual);
        ReadIniFloat(ini, "NeuralPedal", NeuralDriver::pedalResidual);
        ReadIniFloat(ini, "NeuralLookaheadTime", NeuralDriver::lookTime);
        ReadIniFloat(ini, "NeuralLookaheadMin", NeuralDriver::lookMin);
        ReadIniFloat(ini, "NeuralLookaheadMax", NeuralDriver::lookMax);
        ReadIniFloat(ini, "NeuralGain", NeuralDriver::gain);
        ReadIniFloat(ini, "NeuralCounterSteer", NeuralDriver::counterSteer);
        ReadIniBool(ini, "HoldUntilCollision", cfgHoldUntilCollision);
        ReadIniBool(ini, "AmbientSpawnAhead", cfgAmbientSpawnAhead);
        ReadIniFloat(ini, "SteerBandwidth", cfgSteerBandwidth);
        ReadIniBool(ini, "AiABS", cfgAiAbs);
        ReadIniFloat(ini, "RacerGripShare", cfgRacerGripShare);
        ReadIniBool(ini, "NoRandomLaneChanges", cfgNoRandomLaneChanges);
        ReadIniBool(ini, "RoadEdges", cfgRoadEdges);
        ReadIniBool(ini, "LeadAccel", cfgLeadAccel);
        ReadIniBool(ini, "AccelBySpeed", cfgAccelBySpeed);
        ReadIniBool(ini, "ListLaneChange", cfgListLaneChange);
        ReadIniFloat(ini, "LaneChangeMaxBackDecel", cfgLaneChangeMaxBackDecel);
        ReadIniInt(ini, "RouteLeader", cfgRouteLeader);
        ReadIniBool(ini, "Crashout", cfgCrashout);
        ReadIniFloat(ini, "CrashoutTime", cfgCrashoutTime);
        ReadIniFloat(ini, "CrashoutLightTime", cfgCrashoutLightTime);
        ReadIniFloat(ini, "CrashoutQueueTime", cfgCrashoutQueueTime);
        ReadIniBool(ini, "SmoothLanes", cfgSmoothLanes);
        ReadIniBool(ini, "ActuatedLights", cfgActuatedLights);
        ReadIniFloat(ini, "SignalMinGreen", cfgSignalMinGreen);
        ReadIniFloat(ini, "SignalMaxGreen", cfgSignalMaxGreen);
        ReadIniFloat(ini, "SignalYellow", cfgSignalYellow);
        ReadIniFloat(ini, "SignalAllRed", cfgSignalAllRed);
        ReadIniFloat(ini, "SignalGap", cfgSignalGap);
        ReadIniBool(ini, "UseUnusedRoads", cfgUseUnusedRoads);
        ReadIniFloat(ini, "FastCurveGripBoost", cfgFastCurveGripBoost);
        ReadIniFloat(ini, "HighwayGapFactor", cfgHighwayGapFactor);
        ReadIniFloat(ini, "CityGapFactor", cfgCityGapFactor);
        ReadIniBool(ini, "StabilityControl", cfgStabilityControl);
        ReadIniBool(ini, "CounterSteer", cfgCounterSteer);
        ReadIniBool(ini, "PedalControl", cfgPedalControl);
        ReadIniBool(ini, "FrictionCircle", cfgFrictionCircle);
        ReadIniBool(ini, "SlopeAware", cfgSlopeAware);
        ReadIniFloat(ini, "CrestFactor", cfgCrestFactor);
        ReadIniBool(ini, "SurfaceGrip", cfgSurfaceGrip);
        ReadIniFloat(ini, "RainGripLoss", cfgRainGripLoss);
        ReadIniBool(ini, "DamageAware", cfgDamageAware);
        ReadIniBool(ini, "Profiles", cfgProfiles);
        ReadIniFloat(ini, "PersonalitySpread", cfgPersonalitySpread);
        ReadIniBool(ini, "JunctionProtection", cfgJunctionProtection);
        ReadIniBool(ini, "CrashRecovery", cfgCrashRecovery);
        ReadIniFloat(ini, "StuckTime", cfgStuckTime);
        ReadIniFloat(ini, "FlipResetTime", cfgFlipResetTime);

        ReadIniBool(ini, "CurveLookahead", cfgCurveLookahead);
        ReadIniFloat(ini, "MaxLookaheadDist", cfgMaxLookaheadDist);

        ReadIniFloat(ini, "RacerMaxSpeed", cfgRacerMaxSpeed);
        ReadIniFloat(ini, "RacerJunctionSpeed", cfgRacerJunctionSpeed);
        ReadIniFloat(ini, "RacerSideRayLength", cfgRacerSideRayLength);
        ReadIniInt(ini, "RacerDrivingStyle", cfgRacerDrivingStyle);
        ReadIniInt(ini, "RacerBikeDrivingStyle", cfgRacerBikeDrivingStyle);
        ReadIniBool(ini, "Overtaking", cfgOvertaking);
        ReadIniFloat(ini, "OvertakeRearTime", cfgOvertakeRearTime);
        ReadIniBool(ini, "KeepRight", cfgKeepRight);
        ReadIniBool(ini, "LaneDiscipline", cfgLaneDiscipline);
        ReadIniBool(ini, "LaneChangeCoordination", cfgLaneBoard);
        ReadIniBool(ini, "Destinations", cfgDestinations);
        ReadIniBool(ini, "TurnSignals", cfgTurnSignals);
        ReadIniBool(ini, "YieldToSignals", cfgYieldToSignals);
        ReadIniFloat(ini, "LanePrepareTime", cfgLanePrepareTime);
        ReadIniInt(ini, "DestinationWideRoads", cfgDestinationWideRoads);
        ReadIniBool(ini, "LoadAllPathNodes", cfgLoadAllPathNodes);
        ReadIniBool(ini, "BypassBlocked", cfgBypassBlocked);
        ReadIniFloat(ini, "BypassWait", cfgBypassWait);
        ReadIniFloat(ini, "BypassSpeed", cfgBypassSpeed);
        ReadIniBool(ini, "RoadSpeedLimits", cfgRoadSpeedLimits);
        ReadIniFloat(ini, "RoadSpeedHighway", cfgRoadSpeedHighway);
        ReadIniFloat(ini, "RoadSpeedFastRoad", cfgRoadSpeedFastRoad);
        ReadIniFloat(ini, "RoadSpeedAvenue", cfgRoadSpeedAvenue);
        ReadIniFloat(ini, "RoadSpeedRural", cfgRoadSpeedRural);
        ReadIniFloat(ini, "RuralJunctionDist", cfgRuralJunctionDist);
        ReadIniFloat(ini, "RoadSpeedStreet", cfgRoadSpeedStreet);
        ReadIniFloat(ini, "RoadSpeedNarrow", cfgRoadSpeedNarrow);
        ReadIniFloat(ini, "RoadSpeedDirt", cfgRoadSpeedDirt);
        ReadIniFloat(ini, "RoadSpeedBigMult", cfgRoadSpeedBigMult);
        ReadIniFloat(ini, "AccelHighway", cfgAccelHighway);
        ReadIniFloat(ini, "AccelFastRoad", cfgAccelFastRoad);
        ReadIniFloat(ini, "AccelRural", cfgAccelRural);
        ReadIniFloat(ini, "AccelAvenue", cfgAccelAvenue);
        ReadIniFloat(ini, "AccelNarrow", cfgAccelNarrow);
        ReadIniFloat(ini, "AccelDirt", cfgAccelDirt);
        ReadIniBool(ini, "OvertakeBoost", cfgOvertakeBoost);
        ReadIniFloat(ini, "FastRoadCornerGrip", cfgFastRoadCornerGrip);
        ReadIniBool(ini, "GreenLightFullSpeed", cfgGreenLightFullSpeed);
        ReadIniFloat(ini, "OvertakeSpeedBoost", cfgOvertakeSpeedBoost);
        ReadIniBool(ini, "OvertakeFullThrottle", cfgOvertakeFullThrottle);
        ReadIniBool(ini, "CloseUpInQueues", cfgCloseUpInQueues);
        float fullGapKmh = cfgFullGapSpeed * MPS_TO_KMH;
        ReadIniFloat(ini, "FullGapSpeed", fullGapKmh);
        cfgFullGapSpeed = std::max(fullGapKmh / MPS_TO_KMH, 1.0f);
        ReadIniFloat(ini, "LowSpeedGapFactor", cfgMinGapFactor);
        ReadIniFloat(ini, "OvertakeAccelMult", cfgOvertakeAccelMult);
        ReadIniFloat(ini, "OvertakeMinAccel", cfgOvertakeMinAccel);
        ReadProfiles(ini);
        lg.flush();

        cfgHornsThreshold = std::max(cfgHornsThreshold, 1);
        cfgSensorInterval = std::max(cfgSensorInterval, 1);
        cfgSensorIntervalFar = std::max(cfgSensorIntervalFar, 1);

        // Horns
        patch::RedirectCall(0x6B5275, CustomPlayHornIfNecessary, true);
        patch::RedirectCall(0x6B52B8, CustomPlayHornIfNecessary, true);
        patch::RedirectCall(0x6C1C22, CustomPlayHornIfNecessary, true);
        patch::RedirectCall(0x6C1C6B, CustomPlayHornIfNecessary, true);
        injector::MakeInline<MoreCustomPlayHornIfNecessary>(0x6BCD3A, 0x6BCD3A + 6);
        injector::MakeInline<MoreCustomPlayHornIfNecessary>(0x6BCD97, 0x6BCD97 + 6);
        injector::MakeInline<MoreCustomPlayHornIfNecessary>(0x41FD30, 0x41FD30 + 6);

        // CCarCtrl::PickNextNodeRandomly changes lane at random every 4-7 nodes (countdown at CAutoPilot +0x50, 0x42E95C),
        // without looking at the lane it goes to. Vehicles driven by the mod only change lanes when the mod decides
        if (cfgAvoidVehiclesChangingLane || cfgLaneDiscipline) {
            injector::MakeInline<0x0042E98B, 0x0042E98B + 6>([](injector::reg_pack& regs) {
                auto veh = reinterpret_cast<CVehicle*>(regs.esi);
                if (cfgLaneDiscipline && CTimer::m_snTimeInMilliseconds - vehExData.Get(veh).lastProcessed < 500) return;
                if (cfgAvoidVehiclesChangingLane && playerPed && playerPed->m_pVehicle) {
                    float playerCarSpeed = playerPed->m_pVehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * MPS_TO_KMH;
                    if (playerCarSpeed > 80.0f || veh->GetPosition().Distance(playerPed->m_pVehicle->GetPosition()) <= 20.0f) {
                        return;
                    }
                }
                veh->m_autoPilot.m_nNextLane = static_cast<char>(regs.eax); // mov [esi+3B8h], al
            });
        }

        // Lane of a vehicle being created (CCarCtrl::GenerateOneRandomCar: random lane = edx, number of lanes = ecx)
        if (cfgSlowVehiclesSlowLane) {
            injector::MakeInline<0x004308C9, 0x004308C9 + 12>([](injector::reg_pack& regs) {
                auto veh = reinterpret_cast<CVehicle*>(regs.esi);
                if (IsBigOrSlow(veh) && !IsEmergency(veh)) {
                    // Rightmost lane; flag 0x10 keeps it there at every node (0x42E9CB)
                    veh->m_autoPilot.m_nCurrentLane = static_cast<char>(std::max(static_cast<int>(regs.ecx) - 1, 0));
                    veh->m_autoPilot.m_nNextLane = veh->m_autoPilot.m_nCurrentLane;
                    veh->m_autoPilot.m_nCarCtrlFlags |= 0x10;
                }
                else {
                    veh->m_autoPilot.m_nCurrentLane = static_cast<char>(regs.edx);
                    veh->m_autoPilot.m_nNextLane = static_cast<char>(regs.edx);
                }
            });
        }

        if (cfgReplaceGameCurveBraking || cfgRacingLine || cfgABS || cfgTractionControl || cfgStabilityControl) {
            patch::RedirectCall(0x4374D8, FollowPathHook, true);
            // SteerAICarWithPhysics' call sites (automobile, bike, two more classes), each checked first
            if (Brain::enabled) {
                // A call another mod already took (the automobile's was) is chained: ours first, then its function
                static constexpr uintptr_t sites[4] = { 0x6B52A8u, 0x6BCD81u, 0x6C1C61u, 0x6F197Fu };
                static constexpr void(__cdecl* hooks[4])(CVehicle*) = { SteerAICarHookAt<0>, SteerAICarHookAt<1>, SteerAICarHookAt<2>, SteerAICarHookAt<3> };
                int hooked = 0;
                for (int k = 0; k < 4; k++) {
                    const uintptr_t site = sites[k];
                    if (*reinterpret_cast<unsigned char*>(site) != 0xE8) {
                        lg << "Brain: call site 0x" << std::hex << site << std::dec << " is no longer a call: not hooked" << std::endl;
                        continue;
                    }
                    steerNext[k] = site + 5 + *reinterpret_cast<int*>(site + 1);
                    if (steerNext[k] != 0x437C20)
                        lg << "Brain: call site 0x" << std::hex << site << " already goes to 0x" << steerNext[k] << std::dec << " (another mod): chained" << std::endl;
                    patch::RedirectCall(site, hooks[k], true);
                    hooked++;
                }
                lg << "Brain: SteerAICarWithPhysics hooked at " << hooked << " of 4 call sites\n";
            }
        }
        if (cfgNoRandomLaneChanges) {
            // jne -> jmp over the random lane change (the counter / dice), the lane is then only clamped to the road's lanes
            patch::SetUChar(0x427655, 0xEB);
            patch::SetUChar(0x42E962, 0xEB);
            patch::SetUChar(0x427C7C, 0xEB);
        }
        if (cfgReplaceGameCurveBraking) {
            patch::RedirectCall(0x435461, CurveSpeedMultiplierHook, true);
            patch::RedirectCall(0x4354A8, CurveSpeedMultiplierHook, true);
        }
        if (cfgRoutePlanning) {
            patch::RedirectCall(0x42E039, InitSequenceHook, true);
            if (cfgActuatedLights) {
                struct { uintptr_t at, target; void* hook; } sites[] = {
                    { 0x49D6D4, 0x49D2D0, SignalVehicle1 }, { 0x49D6EC, 0x49D310, SignalVehicle2 },
                    { 0x49D84A, 0x49D2D0, SignalVehicle1 }, { 0x49D862, 0x49D310, SignalVehicle2 },
                    { 0x49D9CD, 0x49D2D0, SignalVehicle1 }, { 0x49D9E3, 0x49D310, SignalVehicle2 },
                    { 0x49DB5F, 0x49D350, SignalPole1 }, { 0x49DB6D, 0x49D3A0, SignalPole2 } };
                int patched = 0;
                for (auto& site : sites) {
                    if (*reinterpret_cast<unsigned char*>(site.at) == 0xE8 &&
                        site.at + 5 + *reinterpret_cast<int*>(site.at + 1) == site.target) {
                        patch::RedirectCall(site.at, site.hook, true);
                        patched++;
                    }
                }
                lg << "Actuated traffic lights: " << patched << " of 8 call sites patched\n";
            }
            // The exit checks: only patched where the game's code is what we expect (call 0x42DAB0)
            if (*reinterpret_cast<unsigned char*>(0x42E18B) == 0xE8 && 0x42E190 + *reinterpret_cast<int*>(0x42E18C) == 0x42DAB0)
                patch::RedirectCall(0x42E18B, ExitCheckHook, true);
            else lg << "PickNextNodeRandomly: unexpected code at 0x42E18B, the route's exits are not forced\n";
        }

        // The game only keeps the road nodes around the player loaded (CPathFind::UpdateStreaming @ 0x450A60: clears
        // ToBeStreamed[8][8] @ 0x96EFD0, marks the areas near the player, then loads/unloads by reading it at 0x450D00).
        // Making that read see "all areas" keeps the whole map's nodes loaded, so a route can go anywhere (the same
        // idea as GTA GPS Redux by juicermv). Only if the instruction is the expected one: mov al, [esi+ebp*8+96EFD0h]
        // How far random cars are kept (CCarCtrl::PossiblyRemoveVehicle @ 0x424F80): out of sight 45 m, an immediate in
        // "mov [esp+34h], 45.0" @ 0x4250DE; in sight 170 m x the generation multiplier, "fmul [858F98h]" @ 0x4250EE
        // (that constant is shared: the instruction is pointed at our own). Cars created around the player out of sight
        // were removed as soon as they were made
        if (cfgDespawnOffScreen > 0.0f) {
            const unsigned char offExpected[] = { 0xC7, 0x44, 0x24, 0x34, 0x00, 0x00, 0x34, 0x42 };
            const unsigned char onExpected[] = { 0xD8, 0x0D, 0x98, 0x8F, 0x85, 0x00 };
            if (memcmp(reinterpret_cast<void*>(0x4250DE), offExpected, sizeof(offExpected)) == 0 &&
                memcmp(reinterpret_cast<void*>(0x4250EE), onExpected, sizeof(onExpected)) == 0) {
                patch::SetFloat(0x4250E2, cfgDespawnOffScreen);
                patch::SetPointer(0x4250F0, &cfgDespawnOnScreen);
                lg << "Vehicle despawn distances: " << cfgDespawnOffScreen << " m out of sight, " << cfgDespawnOnScreen << " m in sight\n";
            }
            else lg << "Despawn distances: unexpected code at 0x4250DE/0x4250EE (another mod?), not patched\n";
        }

        if (cfgLoadAllPathNodes) {
            const unsigned char expected[] = { 0x8A, 0x84, 0xEE, 0xD0, 0xEF, 0x96, 0x00 };
            if (memcmp(reinterpret_cast<void*>(0x450D00), expected, sizeof(expected)) == 0) {
                memset(allPathAreas, 1, sizeof(allPathAreas));
                patch::SetPointer(0x450D03, allPathAreas);
                lg << "All path node areas kept loaded" << std::endl;
            }
            else lg << "LoadAllPathNodes: unexpected code at 0x450D00, not patched\n";
        }

        if (cfgRouteFixes) LoadRouteFixes(dir + "RealTrafficFix.routefixes.txt");
        if (cfgRoadEdges) LoadRoadEdges(dir + "RealTrafficFix.roadedges.txt");
        wdPath = dir + "RealTrafficFix.watchdog.txt";
        CreateThread(nullptr, 0, WatchdogThread, nullptr, 0, nullptr);
        crashPath = dir + "RealTrafficFix.crash";
        AddVectoredExceptionHandler(1, CrashHandler); // first: CrashInfo ends the game from its own handler
        HookTerminateProcess();
        std::set_terminate([] {
            FILE* f = nullptr;
            if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
                fprintf(f, "std::terminate (an exception not caught), stage '%s', vehicle pool index %d, frame %u\n",
                    const_cast<const char*>(wdStage), static_cast<int>(wdVeh), frameCounter);
                fclose(f);
            }
            std::abort();
        });
        // and the exits nobody asked for: where the game ends from
        atexit([] {
            FILE* f = nullptr;
            if (fopen_s(&f, (crashPath + ".txt").c_str(), "a") == 0 && f) {
                fprintf(f, "exit, stage '%s', frame %u\n", const_cast<const char*>(wdStage), frameCounter);
                fclose(f);
            }
        });
        townFile = dir + "RealTrafficFix.town.txt";
        learnedFile = dir + "RealTrafficFix.limits.txt"; // v2 measurement (the old .learned.txt values were inflated);
        if (cfgAdaptiveLimits) LoadLearnedLimits();
        steerFile = dir + "RealTrafficFix.steer.txt";
        if (cfgSteerModel) LoadSteerModel();
        if (cfgNeuralDriver) {
            NeuralDriver::Load(dir + "RealTrafficFix.neural.txt");
            lg << (NeuralDriver::ready ? "NeuralDriver: the proving ground's driver loaded\n" : "NeuralDriver: RealTrafficFix.neural.txt missing or wrong size, kinematic steering instead\n");
        }

        // Runs once per game frame, before CWorld::Process (where the AI reads the cruise speed),
        // for every vehicle, not only the ones being rendered
        Events::processScriptsEvent.after += [] {
            playerPed = FindPlayerPed();
            frameCounter++;
            wdBeat++;
            LARGE_INTEGER frameT0, frameT1, freq;
            QueryPerformanceCounter(&frameT0);
            routeExpansionsFrame = 0;
            WdStage("BreakDeadlocks");
            BreakDeadlocks();
            WdStage("RemoveBrokenDown");
            RemoveBrokenDown();
            WdStage("RemoveBadSpawns");
            RemoveBadSpawns();
            WdStage("HoldUntilCollision");
            HoldUntilCollision();
            // MixSets writes its own out-of-sight despawn distance (0.6 x VehDespawnOffScr) after us: set ours again once
            // every mod has loaded. Only the opcode is checked ("mov dword ptr [esp+34h], imm32")
            if (frameCounter == 60 && cfgDespawnOffScreen > 0.0f) {
                const unsigned char op[] = { 0xC7, 0x44, 0x24, 0x34 };
                if (memcmp(reinterpret_cast<void*>(0x4250DE), op, sizeof(op)) == 0) {
                    float was = *reinterpret_cast<float*>(0x4250E2);
                    patch::SetFloat(0x4250E2, cfgDespawnOffScreen);
                    lg << "Out-of-sight despawn distance " << was << " m (set by another mod) -> " << cfgDespawnOffScreen << " m\n";
                }
            }
            // Who removes the random cars: the code as it is once every mod has loaded (another one may hook it)
            if (frameCounter == 300) {
                auto dump = [](const char* what, unsigned int addr, int n) {
                    lg << what << " @ 0x" << std::hex << addr << ":";
                    for (int i = 0; i < n; i++) lg << " " << std::setw(2) << std::setfill('0') << (int)*reinterpret_cast<unsigned char*>(addr + i);
                    lg << std::dec << std::setfill(' ') << "\n";
                };
                dump("PossiblyRemoveVehicle", 0x424F80, 8);
                dump("off-screen despawn", 0x4250DE, 8);
                dump("on-screen despawn", 0x4250EE, 6);
                dump("RemoveDistantCars", 0x42CD10, 8);
                dump("RemoveDistantCars call site scan", 0x42CD10, 64);
            }
            // The game's random car limit comes from its population cycle (~17 here, MixSets' VehLimit didn't apply): over
            // it, it thins the random cars out. Room for the ambient traffic
            if (cfgAmbientSpawn && CCarCtrl::MaxNumberOfCarsInUse < static_cast<unsigned int>(cfgAmbientTarget + 30))
                CCarCtrl::MaxNumberOfCarsInUse = cfgAmbientTarget + 30;
            WdStage("UpdateAmbientSpawn");
            UpdateAmbientSpawn();
            WdStage("ApplyRouteFixes");
            if (cfgRouteFixes && frameCounter % 120 == 1) ApplyRouteFixes(); // ~2 s, and right after the road data loads
            WdStage("UpdatePassMeasures");
            UpdatePassMeasures();
            if (frameCounter % 3000 == 0) { SaveLearnedLimits(); SaveSteerModel(); } // ~1 min

            if (checkBumps == -1) {
                checkBumps = 0;
                if (cfgBumpModelStart > 0 && cfgBumpModelEnd > cfgBumpModelStart && cfgBumpSearchRadius > 0.0f &&
                    cfgBumpSearchDistMult > 0.0f && cfgBumpSpeedDiv > 0.0f)
                {
                    if (CStreaming::IsObjectInCdImage(cfgBumpModelStart) && CStreaming::IsObjectInCdImage(cfgBumpModelEnd)) {
                        checkBumps = 1;
                        lg << "Bumps is installed and will be checked\n";
                        lg.flush();
                    }
                }
            }

            // Debug toggle (edge triggered)
            static bool keyWasDown = false;
            bool keyDown = cfgDebugToggleKey > 0 && KeyPressed(cfgDebugToggleKey);
            if (keyDown && !keyWasDown) {
                // off -> compact -> full -> off
                if (!cfgTestMode) { cfgTestMode = true; cfgDebugLevel = 1; }
                else if (cfgDebugLevel == 1) cfgDebugLevel = 2;
                else cfgTestMode = false;
                lg << "Debug " << (cfgTestMode ? (cfgDebugLevel == 1 ? "compact" : "full") : "off") << "\n";
                lg.flush();
            }
            keyWasDown = keyDown;

            debugVehiclesProcessed = 0;
            debugRacers = 0;
            routesThisFrame = 0;
            WdStage("Brain::BuildWorld");
            if (Brain::enabled) Brain::BuildWorld();
            for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
                if (CVehicle* vehicle = CPools::ms_pVehiclePool->GetAt(i)) {
                    WdStage("ProcessVehicle", i);
                    ProcessVehicle(vehicle, i);
                }
            }
            WdStage("DrawIndicators");
            DrawIndicators();
            WdStage("AutoTest::Update");
            AutoTest::Update();
            WdStage("ProvingGround::Update");
            ProvingGround::Update();
            WdStage("game");
            // The mod's own time this frame: over 50 ms is a stutter (logged with what it did), the A* searches above all
            QueryPerformanceCounter(&frameT1);
            QueryPerformanceFrequency(&freq);
            const float modMs = static_cast<float>(frameT1.QuadPart - frameT0.QuadPart) * 1000.0f / static_cast<float>(freq.QuadPart);
            modFrameMsMax = std::max(modFrameMsMax, modMs);
            if (modMs > 50.0f) {
                modSlowFrames++;
                if (modSlowFrames <= 30)
                    lg << "Slow mod frame: " << modMs << " ms, routes " << routesThisFrame << ", A* steps " << routeExpansionsFrame
                       << ", vehicles processed " << debugVehiclesProcessed << "\n";
            }
        };

        Events::drawingEvent += DrawDebug;
        Events::drawingEvent += AutoTest::Draw;
        Events::drawingEvent += ProvingGround::Draw;
        Events::drawingEvent += [] { TownDraw::Draw(townFile); };
        Events::menuDrawingEvent += [] { AutoTest::Menu(&FrontEndMenuManager); };

        Events::onPauseAllSounds += [] {
            lg.flush();
            SaveLearnedLimits();
            SaveSteerModel();
        };
    }

    static void ProcessVehicle(CVehicle* vehicle, int poolIndex) {
        ExtendedData& xdata = vehExData.Get(vehicle);
        xdata.valid = false;
        xdata.accelLimit = 0.0f; // set again below if the mod drives it this frame

        if (!vehicle->m_pDriver || (vehicle->m_nCreatedBy == MISSION_VEHICLE && !xdata.forceDrive) || vehicle->m_nStatus == STATUS_WRECKED) return;
        bool isPlayerDriving = vehicle->m_pDriver->IsPlayer();
        if (isPlayerDriving && !playerAutoDrive) return;
        if (AutoTest::vanilla) return; // A/B test: the game drives

        int subClass = vehicle->m_nVehicleSubClass;
        if (subClass != VEHICLE_AUTOMOBILE && subClass != VEHICLE_BIKE && subClass != VEHICLE_BMX &&
            subClass != VEHICLE_MTRUCK && subClass != VEHICLE_QUAD)
        {
            return;
        }

        InitVehicle(xdata, vehicle);
        if (!xdata.spawnChecked && xdata.bInitialized) { xdata.spawnChecked = true; MatchSpawnSpeed(vehicle); }
        UpdateDestination(xdata, vehicle);
        {
            UInt16 nextLink = *reinterpret_cast<const UInt16*>(&vehicle->m_autoPilot.m_nNextPathNodeInfo);
            if (nextLink != xdata.lastNextLink) {
                bool first = xdata.lastNextLink == 0xFFFF;
                xdata.lastNextLink = nextLink;
                xdata.newLinkTime = CTimer::m_snTimeInMilliseconds;
                if (!first && !xdata.brainOn && cfgLaneDiscipline && subClass != VEHICLE_BIKE && subClass != VEHICLE_BMX && !(vehicle->m_autoPilot.m_nCarCtrlFlags & 0x18)) OnNewSegment(vehicle, xdata);
            }
        }
        xdata.lastProcessed = CTimer::m_snTimeInMilliseconds;
        const bool racer = xdata.bRacer;
        const bool isBike = (subClass == VEHICLE_BIKE || subClass == VEHICLE_BMX);
        CAutoPilot& ap = vehicle->m_autoPilot;
        const float aggr = xdata.aggression;

        // Use real physics, once the ground under it is there: a car created where the collision isn't loaded yet fell
        // through it (from the stacked freeways of Mulholland to the street below)
        if (!xdata.bPhysics && !isPlayerDriving &&
            (subClass == VEHICLE_AUTOMOBILE || subClass == VEHICLE_BMX || subClass == VEHICLE_MTRUCK))
        {
            const CVector pos = vehicle->GetPosition();
            bool groundFound = false;
            float groundZ = FindGroundZ({ pos.x, pos.y, pos.z + 2.5f }, &groundFound);
            if (groundFound && pos.z - groundZ < 3.0f && pos.z - groundZ > -2.5f) {
                // Sunk into the road (created at the path node's height, or the ground streamed in after it): put it on its
                // wheels first. Switched to real physics as it was, it stayed stuck in the tarmac
                if (subClass == VEHICLE_AUTOMOBILE || subClass == VEHICLE_MTRUCK) {
                    float base = GetVehicleBaseZ(vehicle);
                    if (base < groundZ - 0.15f) {
                        reinterpret_cast<CAutomobile*>(vehicle)->PlaceOnRoadProperly();
                        sunkSpawnFixCount++;
                    }
                }
                CCarCtrl::SwitchVehicleToRealPhysics(vehicle);
                xdata.bPhysics = true;
            }
        }

        float distanceToCam = TheCamera.GetPosition().Distance(vehicle->GetPosition());

        CVector modelMin, modelMax;
        GetEntityDimensions(vehicle, modelMin, modelMax);

        if (xdata.bRunGroundStuckFix && cfgFixGroundStuck && !isPlayerDriving) {
            if ((vehicle->m_fMovingSpeed * (CTimer::ms_fTimeStep * MAGIC)) < 0.5f) {
                FixGroundStuck(vehicle, modelMin, modelMax);
            }
        }

        const float dt = CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS;
        if (cfgCrashRecovery && !isPlayerDriving && !ap.m_pTargetCar) UpdateCrashRecovery(vehicle, xdata, isBike, dt);

        // What the tyres are on, and how damaged the vehicle is
        float ground = 1.0f;
        xdata.surfaceFactor = cfgSurfaceGrip ? GetSurfaceGripFactor(vehicle, ground) : 1.0f;
        xdata.groundGrip += (ground - xdata.groundGrip) * std::min(0.05f * CTimer::ms_fTimeStep, 1.0f);
        float damageGrip = 1.0f;
        xdata.damageFactor = cfgDamageAware ? GetDamageFactor(vehicle, damageGrip) : 1.0f;

        int interval = distanceToCam > cfgSensorFarDistance ? cfgSensorIntervalFar : cfgSensorInterval;
        bool sensorTick = (frameCounter + poolIndex) % interval == 0;

        const DriverProfile& prof = profiles[xdata.profile];

        // Road type and what this vehicle can do: the max speed is the lower of both
        if (sensorTick || !xdata.bRoadChecked) {
            xdata.bRoadChecked = true;
            xdata.roadType = cfgRoadSpeedLimits ? GetRoadType(vehicle, xdata.groundGrip, xdata.distToJunctionAhead) : ROAD_UNKNOWN;
            float roadSpeed = cfgRoadSpeedLimits ? GetRoadSpeed(xdata.roadType) : cfgCruiseMaxSpeed / MPS_TO_CRUISE;
            if (roadSpeed < 1000.0f && IsBigOrSlow(vehicle)) roadSpeed *= cfgRoadSpeedBigMult;
            xdata.roadLimit = roadSpeed;
            // Gearbox top speed (the real one may be a bit lower because of drag); calm drivers don't push the engine
            xdata.carTopSpeed = GetVehicleTopSpeed(vehicle) * prof.topSpeedUse;
        }

        // Driver behaviour: its profile, with its own small variation. It wants the road's speed times the profile's
        // multiplier (calm drivers below it, aggressive ones above), never more than the car can do
        float desired; // m/s
        eSpeedLimiter desiredLimiter = LIMIT_ROAD;
        if (prof.ignoreRoadLimit || xdata.roadLimit >= 1000.0f) {
            desired = cfgRacerMaxSpeed / MPS_TO_KMH;
            desiredLimiter = LIMIT_DESIRED;
        }
        else desired = xdata.roadLimit * prof.speedMult * xdata.speedVariation;
        if (xdata.carTopSpeed < desired) { desired = xdata.carTopSpeed; desiredLimiter = LIMIT_CAR_TOP; }
        // Drivers accelerate harder on fast roads (merging onto a freeway, out of a curve) than in streets and alleys
        const float roadAccel = RoadAccelFactor(xdata.roadType);
        float accel = std::min(prof.accel * roadAccel, FULL_THROTTLE_ACCEL); // IDM
        float decel = prof.decel;
        // The gap to the vehicle ahead shrinks at low speed (stop-and-go: cars close up), full above ~55 km/h
        const float speedNow = vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;
        const float timeGap = prof.timeGap * std::clamp(speedNow / cfgFullGapSpeed, cfgMinGapFactor, 1.0f);
        // Behind a motorbike or bicycle more room: they wobble at low speed, stop short and fall over, and cars
        // closing up to the car gap touched them at lights
        float minGap = prof.minGap;
        if (xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderVeh && CPools::ms_pVehiclePool->IsObjectValid(xdata.leaderVeh) &&
            (xdata.leaderVeh->m_nVehicleSubClass == VEHICLE_BIKE || xdata.leaderVeh->m_nVehicleSubClass == VEHICLE_BMX))
            minGap += cfgBikeGapExtra;
        // Pedal control keeps the acceleration at the profile's (0 = no limit, full throttle)
        xdata.accelLimit = prof.accel < FULL_THROTTLE_ACCEL ? prof.accel * roadAccel * xdata.speedVariation : 0.0f;
        // Overtaking: get it done quickly. Faster than it wanted (the road's limit too) and harder on the gas, as long
        // as the car can
        const bool overtaking = xdata.laneState == LANE_SIGNAL_OVERTAKE || xdata.laneState == LANE_OVERTAKING ||
            (xdata.laneState == LANE_CHANGING && xdata.changeAfter == LANE_OVERTAKING);
        if (overtaking && cfgOvertakeBoost) {
            // Passing: no road limit, no profile share of the top speed: all the car has. Curves, the one ahead and the
            // rest still limit it further on
            float carLimit = GetVehicleTopSpeed(vehicle);
            if (carLimit > desired) { desired = carLimit; desiredLimiter = LIMIT_OVERTAKE; }
            // Flooring it to pass: everything the car has (no profile limit) until the overtake is done
            if (cfgOvertakeFullThrottle) {
                accel = FULL_THROTTLE_ACCEL;
                xdata.accelLimit = 0.0f;
            }
            else {
                accel = std::min(std::max(accel * cfgOvertakeAccelMult, cfgOvertakeMinAccel), FULL_THROTTLE_ACCEL);
                if (xdata.accelLimit > 0.0f) xdata.accelLimit = std::max(xdata.accelLimit * cfgOvertakeAccelMult, cfgOvertakeMinAccel);
            }
        }
        // The ceiling falls with speed (openpilot's A_CRUISE_MAX): x1 up to 12 m/s, 0.75 at 25, 0.5 at 35, 0.35 at 45. The
        // edited Cadrona went past 150 km/h in seconds, faster than the sensors could react. Overtaking above 22 m/s: at
        // most 1.6 x that (3.5 m/s2), never flat out
        // (not for racing drivers: as hard as the car and its traction control allow)
        if (cfgAccelBySpeed && speedNow > 12.0f && !prof.racingLogic) {
            const float f = speedNow < 25.0f ? Lerp(1.0f, 0.75f, (speedNow - 12.0f) / 13.0f) :
                (speedNow < 35.0f ? Lerp(0.75f, 0.5f, (speedNow - 25.0f) / 10.0f) : Lerp(0.5f, 0.35f, std::min((speedNow - 35.0f) / 10.0f, 1.0f)));
            const float base = std::min(prof.accel, FULL_THROTTLE_ACCEL) * roadAccel;
            if (overtaking && speedNow > 22.0f) xdata.accelLimit = std::min(1.6f * base * f, 3.5f);
            else if (!overtaking) xdata.accelLimit = (xdata.accelLimit > 0.0f ? xdata.accelLimit : base) * f;
            accel = std::min(accel, std::max(base * f * (overtaking ? 1.6f : 1.0f), 0.5f));
        }
        bool damageLimited = xdata.damageFactor < 1.0f;
        if (damageLimited) desiredLimiter = LIMIT_DAMAGE;
        desired *= xdata.damageFactor;
        desired = std::max(desired, cfgCruiseMinSpeed / MPS_TO_CRUISE);
        if (xdata.speedCap > 0.0f) desired = std::min(desired, xdata.speedCap);
        xdata.desiredSpeed = desired;
        // Queue: the vehicle ahead is stopped a few metres away. The game's own logic stops ~5 m behind it; the driver
        // creeps up to its minimum gap instead (slower and slower), see ApplyCloseUp
        xdata.closeUpTarget = -1.0f;
        if (cfgCloseUpInQueues && xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderSpeed < 1.0f && xdata.gap < 12.0f) {
            float room = xdata.gap - minGap - 0.3f;
            // At most 2.5 m/s: at 4 m/s a car creeping up behind one that started and stopped again bumped into it
            xdata.closeUpTarget = room > 0.0f ? std::min(std::sqrt(2.0f * 1.2f * room), 2.5f) : 0.0f;
        }
        // Stop and go (openpilot E): stopped close behind a vehicle, it stays stopped until the one ahead has been moving
        // for 0.25 s and the gap opened 1 m past the minimum. The game set off as soon as the one ahead twitched
        if (cfgStopAndGo) {
            const unsigned int nowMs = CTimer::m_snTimeInMilliseconds;
            const bool behindVehicle = xdata.obstacle == OBSTACLE_VEHICLE && xdata.gap < 12.0f;
            if (behindVehicle && xdata.leaderSpeed > 1.0f) { if (!xdata.leaderMovingSince) xdata.leaderMovingSince = nowMs; }
            else xdata.leaderMovingSince = 0;
            if (speedNow < 0.3f && behindVehicle && xdata.gap < minGap + 2.0f) xdata.queueStopped = true;
            if (xdata.queueStopped) {
                const bool release = !behindVehicle ||
                    (xdata.leaderMovingSince && nowMs - xdata.leaderMovingSince > 250 && xdata.gap > minGap + 1.0f);
                if (release) xdata.queueStopped = false;
                else if (xdata.leaderSpeed >= 1.0f || xdata.gap < minGap + 1.3f) {
                    // The one ahead is only just moving, or there's under 1 m to creep into: hold
                    xdata.closeUpTarget = 0.0f;
                    queueHolds++;
                }
            }
        }
        else xdata.queueStopped = false;

        float traction = std::clamp(vehicle->m_pHandlingData->m_fTractionMultiplier, 0.5f, 1.5f);
        float grip = prof.cornerGrip * traction;
        // Freeways and fast roads are built for speed (wide, banked, long curves): drivers take their curves harder
        if (!racer && (xdata.roadType == ROAD_HIGHWAY || xdata.roadType == ROAD_FAST || xdata.roadType == ROAD_RURAL)) grip *= cfgFastRoadCornerGrip;
        if (racer && cfgAdaptiveLimits) {
            // Drive at what this model has shown it can do (the profile's grip is the fraction of it that's used)
            const ModelLimits& limits = GetModelLimits(vehicle);
            grip = limits.grip * std::min(prof.cornerGrip, 0.98f);
            decel = limits.decel * std::min(cfgLearnedDecelUse * Lerp(0.92f, 1.08f, aggr), 0.95f);
            // The AI's own grip (proving ground): the learned values came from the player's laps (2.6 g in an Infernus,
            // the player's load-sensitive grip); an AI car's front axle gives way well before
            if (cfgRacerGripShare > 0.0f) grip = cfgRacerGripShare * AiGripG(vehicle);
        }
        curGripCeiling = racer && cfgAdaptiveLimits ? grip * xdata.surfaceFactor * damageGrip : 1000.0f;
        // Dirt, grass, rain and burst tyres
        grip *= xdata.surfaceFactor * damageGrip;
        // Not past what tips it over
        curRollGrip = GetRollGrip(vehicle);
        SetCurrentSteerModel(vehicle);
        grip = std::min(grip, curRollGrip);
        decel *= xdata.surfaceFactor * damageGrip;
        // Curves and the braking before them: a share of what this car can really do (learned per model), not only the
        // profile's fixed g. With 0.4-0.6 g and 2-3 m/s2 cars crawled through curves they can take far faster and
        // started braking for them far too early
        float curveDecel = decel;
        if (!racer && cfgAdaptiveLimits) {
            const ModelLimits& limits = GetModelLimits(vehicle);
            const bool fastRoad = xdata.roadType == ROAD_HIGHWAY || xdata.roadType == ROAD_FAST || xdata.roadType == ROAD_RURAL;
            float use = std::min(Lerp(cfgCurveUseMin, cfgCurveUseMax, aggr) * (fastRoad ? 1.1f : 1.0f), 0.92f);
            grip = std::max(grip, limits.grip * use * xdata.surfaceFactor * damageGrip);
            curveDecel = std::max(decel, limits.decel * Lerp(cfgCurveBrakeUseMin, cfgCurveBrakeUseMax, aggr) * xdata.surfaceFactor * damageGrip);
        }
        grip = std::min(grip, curRollGrip); // the learned grip neither: tall vehicles roll first

        // Friction circle: the tyres' grip is shared between turning and braking. While cornering hard there's
        // less left to brake with, so the braking points move earlier
        if (cfgFrictionCircle) {
            float latG = std::abs(vehicle->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS) * (vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS) / GRAVITY;
            float usage = std::min(latG / std::max(grip, 0.1f), 1.0f);
            decel *= std::sqrt(std::max(1.0f - usage * usage, 0.2f));
        }
        const float halfWidth = std::max(modelMax.x, -modelMin.x);
        auto refreshRoute = [&](float speed) {
            if (!cfgCurveLookahead && !cfgTrafficLightDetection) return;
            // Drivers that run red lights (fleeing) still see them: through a red one at RED_LIGHT_RUN_SPEED at most
            bool obeysLights = cfgTrafficLightDetection && (DrivingStyleObeysLights(ap.m_nCarDrivingStyle) || prof.runRedLights);
            float lightApproach = obeysLights ? prof.lightApproach / MPS_TO_KMH : 0.0f;
            xdata.runsRedLights = prof.runRedLights;
            UpdateRouteLimits(vehicle, xdata, speed, curveDecel, grip, (racer ? cfgRacerJunctionSpeed : cfgUnplannedJunctionSpeed) / MPS_TO_KMH, lightApproach,
                desired, halfWidth);
        };

        // Chasing/ramming/blocking someone: that's the game's mission logic, leave it alone. Before anything else: setting
        // the cruise speed of a stopped police car in a block mission made it reverse into walls over and over
        if (ap.m_pTargetCar) { xdata.accelLimit = 0.0f; xdata.brainOn = false; return; }

        // The brain (Brain.h) drives it: speed, lanes, wheel and pedals
        if (Brain::Eligible(vehicle, xdata)) {
            // the game's style decides whether the lights are seen at all (style 2 ran every red: its stop line never read)
            ap.m_nCarDrivingStyle = prof.runRedLights || CTimer::m_snTimeInMilliseconds < xdata.ignoreLightsUntil ?
                DRIVINGSTYLE_AVOID_CARS : DRIVINGSTYLE_STOP_FOR_CARS;
            if (sensorTick || !xdata.brainOn) refreshRoute(speedNow);
            xdata.accelLimit = 0.0f;
            Brain::Plan(vehicle, xdata, desired, accel, curveDecel, grip);
            if (xdata.brainOn) {
                if (cfgTestMode) debugVehiclesProcessed++;
                return;
            }
        }
        else xdata.brainOn = false;

        // Is valid driving
        bool moving = (vehicle->m_fMovingSpeed * (CTimer::ms_fTimeStep * MAGIC)) > 0.01f &&
            (isBike || vehicle->GetNumContactWheels() > 2);
        if (!moving) {
            // Stopped (lights, jam, parked...): the game decides when to go, we only set how fast.
            // Keep watching the light we stopped for, so we go as soon as it turns green
            xdata.headingSpeed = 1000.0f;
            if (sensorTick) {
                refreshRoute(0.0f);
                if (xdata.turnSide != 0 && xdata.turnDist < 40.0f) SetIndicator(xdata, xdata.turnSide, 400);
            }
            float target = std::min(desired, xdata.curveSpeed);
            bool holdForLight = cfgTrafficLightDetection && xdata.lightColor != LIGHT_NONE && xdata.lightColor != LIGHT_GREEN &&
                xdata.lightSpeed < target;
            if (holdForLight) target = xdata.lightSpeed;
            if (cfgJunctionProtection && xdata.crossSpeed < target) { target = xdata.crossSpeed; holdForLight = true; }
            // Queued behind a stopped vehicle: cruise 0 until it moves. With cruise > 0 the game keeps pushing it and,
            // pressed against it for 1 s, CCarAI::UpdateCarAI (0x41FA99) reverses it into the car behind (TempAction 3)
            if (sensorTick) UpdateObstacles(vehicle, xdata, modelMin, modelMax, isBike, racer, 0.0f, timeGap, decel);
            xdata.stillTime += dt;
            const bool queued = IsQueuedBehind(xdata, minGap);
            xdata.waitState = holdForLight ? 1 : (queued ? 2 : 0);
            if (UpdateBypass(vehicle, xdata, queued, dt)) {
                // Going around a vehicle that blocks the lane: the bike logic steers around it
                target = std::min(target, cfgBypassSpeed / MPS_TO_KMH);
                if (xdata.waitState != 1) holdForLight = false; // a red light still holds it
                xdata.limiter = LIMIT_BYPASS;
                // Style 6 here too: stopped with style 0 (set while crawling at a light) the game held it behind the
                // blocker for minutes, "bypassing" at 0 km/h
                ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
            }
            else if (queued) {
                target = 0.0f;
                holdForLight = true;
                xdata.limiter = LIMIT_LEADER;
            }
            else if (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED) {
                // The car ahead is pulling away: follow it, don't floor it
                float stopCap = xdata.leaderSpeed + std::sqrt(2.0f * std::min(decel, 4.0f) * std::max(xdata.gap - minGap, 0.0f));
                if (stopCap < target) { target = stopCap; holdForLight = true; xdata.limiter = LIMIT_LEADER; }
            }
            // Stopped 25 s with nothing in front, no cross traffic and no reason of ours, the game still holding the brake: a
            // light that doesn't turn green for it (Bayside: red for 60-90 s with the road clear, a whole queue behind).
            // Treated as broken for 8 s: the light-ignoring driving style, crawling through, the cross traffic check on
            const unsigned int nowMs = CTimer::m_snTimeInMilliseconds;
            if (!holdForLight && !queued && xdata.obstacle == OBSTACLE_NONE && xdata.stillTime > 25.0f && nowMs >= xdata.ignoreLightsUntil &&
                xdata.crossSpeed >= 999.0f && !xdata.bypassUntil) {
                xdata.ignoreLightsUntil = nowMs + 8000;
                xdata.stillTime = 0.0f;
                brokenLightCount++;
            }
            // Crashout: stopped too long, it goes, hitting what's in the way (a gridlock at Grove held the whole street for
            // minutes, the test car wedged against its leader). Pushes 4 s ignoring the car ahead; every other try it first
            // backs out 2 s, the nose swinging to a side, to get a new angle
            const bool atRed = xdata.waitState == 1 && xdata.lightColor != LIGHT_NONE && xdata.lightColor != LIGHT_GREEN;
            if (cfgCrashout && !isBike && nowMs >= xdata.crashoutUntil + 1000 &&
                xdata.stillTime > (atRed ? cfgCrashoutLightTime : queued ? cfgCrashoutQueueTime : cfgCrashoutTime) + xdata.crashoutTries * 6.0f) {
                const bool backFirst = (xdata.crashoutTries & 1) != 0;
                xdata.crashoutTries++;
                xdata.crashoutUntil = nowMs + (backFirst ? 6500 : 4000);
                if (backFirst) {
                    ap.m_nTempAction = (xdata.crashoutTries & 2) ? TEMPACT_REVERSE_LEFT : TEMPACT_REVERSE_RIGHT;
                    ap.m_nTempActionTime = nowMs + 2500;
                }
                xdata.deadlockIgnore = xdata.leaderVeh;
                xdata.deadlockUntil = xdata.crashoutUntil;
                xdata.memObstacle = OBSTACLE_NONE;
                xdata.memLeaderVeh = nullptr;
                crashoutCount++;
                if (crashoutCount <= 40)
                    lg << "Crashout: veh " << CPools::GetVehicleRef(vehicle) << " stopped " << xdata.stillTime << " s ("
                       << (atRed ? "red light" : queued ? "queued" : "no reason") << "), try " << (int)xdata.crashoutTries
                       << (backFirst ? ", backing out first" : "") << "\n";
            }
            if (nowMs < xdata.crashoutUntil) {
                ap.m_nCarDrivingStyle = DRIVINGSTYLE_PLOUGH_THROUGH;
                target = std::max(target, 20.0f / MPS_TO_KMH);
                holdForLight = false;
                xdata.waitState = 0;
            }
            if (nowMs < xdata.ignoreLightsUntil) {
                ap.m_nCarDrivingStyle = DRIVINGSTYLE_AVOID_CARS;
                target = std::min(target, 15.0f / MPS_TO_KMH);
            }
            if (holdForLight) KeepGameStuckTimersFresh(ap);
            xdata.targetSpeed = target;
            ap.m_nCruiseSpeed = static_cast<char>(std::clamp(target * MPS_TO_CRUISE, holdForLight ? 0.0f : cfgCruiseMinSpeed, 127.0f));
            return;
        }

        // Siren on (going to an emergency): drive it as a racer, but keep the game's driving style (ignores lights)
        const bool onEmergencyCall = vehicle->bSirenOrAlarm && vehicle->m_nModelIndex != MODEL_MRWHOOP;
        if (onEmergencyCall && !racer) { xdata.accelLimit = 0.0f; return; }

        float speed = vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS; // m/s
        if (speed > 1.0f) xdata.stillTime = 0.0f;
        if (speed > 3.0f && CTimer::m_snTimeInMilliseconds > xdata.crashoutUntil + 3000) xdata.crashoutTries = 0; // out of it
        const bool bypassing = UpdateBypass(vehicle, xdata, false, dt);

        // Looks like it isn't stuck on the ground
        if (speed * MPS_TO_KMH > 10.0f && distanceToCam < 30.0f) xdata.bRunGroundStuckFix = false;

        // Disable exaggerated driving style
        if (ap.m_nCarDrivingStyle == DRIVINGSTYLE_PLOUGH_THROUGH && !vehicle->IsLawEnforcementVehicle()) {
            ap.m_nCarDrivingStyle = DRIVINGSTYLE_AVOID_CARS;
        }

        // Racers: cars don't weave through traffic like bikes (they overtake by changing lanes, see UpdateOvertaking);
        // bikes do. Both obey traffic lights
        const int racerStyle = isBike ? cfgRacerBikeDrivingStyle : cfgRacerDrivingStyle;
        if (prof.runRedLights && !onEmergencyCall && ap.m_nCarDrivingStyle != DRIVINGSTYLE_PLOUGH_THROUGH) {
            // Doesn't stop at lights (the cross traffic check still slows it down before a junction with someone crossing)
            ap.m_nCarDrivingStyle = DRIVINGSTYLE_AVOID_CARS;
        }
        else if (racer && racerStyle >= 0 && !onEmergencyCall && ap.m_nCarDrivingStyle != DRIVINGSTYLE_PLOUGH_THROUGH) {
            ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(racerStyle);
        }
        // Make use of driving style "6" for cars and bicycles
        else if (ap.m_nCarDrivingStyle <= 2 || ap.m_nCarDrivingStyle == 4) {
            if (!isBike) {
                if (cfgUseBikeLogicOnCars) {
                    if (!bypassing && subClass == VEHICLE_AUTOMOBILE && reinterpret_cast<CAutomobile*>(vehicle)->HasCarStoppedBecauseOfLight())
                        ap.m_nCarDrivingStyle = DRIVINGSTYLE_STOP_FOR_CARS;
                    else
                        ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
                }
            }
            else if (subClass == VEHICLE_BMX) {
                if (cfgUseBikeLogicOnBicycles) ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
                if (cfgBicyclesDontStopForRed) ap.m_nCarDrivingStyle = DRIVINGSTYLE_PLOUGH_THROUGH;
            }
        }

        if (bypassing) ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
        if (CTimer::m_snTimeInMilliseconds < xdata.ignoreLightsUntil) ap.m_nCarDrivingStyle = DRIVINGSTYLE_AVOID_CARS; // see the broken light

        // Only in normal behaviour
        if (cfgOnlyInNormal && ap.m_nCarDrivingStyle != DRIVINGSTYLE_STOP_FOR_CARS) return;

        // Check reverse gear
        if (vehicle->m_nCurrentGear <= 0) return;

        xdata.valid = true;
        UpdateLearnedLimits(vehicle, xdata, speed, CTimer::ms_fTimeStep / GAME_SPEED_TO_MPS);
        UpdateSteerModel(vehicle, xdata, speed, modelMin, modelMax);
        if (cfgTestMode) {
            debugVehiclesProcessed++;
            if (racer) debugRacers++;
        }

        // Normal drivers slow down while steering. Racers rely on the curve lookahead instead
        if (!racer) {
            float absSteerAngle = std::max(std::abs(vehicle->m_fSteerAngle) - 0.14f, 0.0f);
            if (absSteerAngle > 0.001f) {
                desired = std::max(desired - (cfgTurningSpeedDecrease * absSteerAngle) / MPS_TO_CRUISE, cfgCruiseMinSpeed / MPS_TO_CRUISE);
            }
        }

        // Turn being made right now. Drops instantly, recovers smoothly (no brake/throttle pumping)
        if (cfgHeadingLimiter) {
            float headingSpeed = GetHeadingLimit(vehicle, xdata, modelMin, modelMax, speed, grip * cfgHeadingGripMargin);
            if (headingSpeed < xdata.headingSpeed) xdata.headingSpeed = headingSpeed;
            else xdata.headingSpeed += (headingSpeed - xdata.headingSpeed) * std::min(0.08f * CTimer::ms_fTimeStep, 1.0f);
        }

        // Sensors, staggered between vehicles and less often far from the camera
        if (sensorTick) {
            WdStage("UpdateObstacles", poolIndex);
            UpdateObstacles(vehicle, xdata, modelMin, modelMax, isBike, racer, speed, timeGap, decel);
            refreshRoute(speed);
            FindPathLeader(vehicle, xdata, modelMax.y, std::clamp(speed * timeGap + speed * speed / (2.0f * decel) + 15.0f, 30.0f, 160.0f));
            PredictConflict(vehicle, xdata, speed, std::max(modelMax.x, -modelMin.x));
            UpdateBumps(vehicle, xdata, modelMin, modelMax, isBike, speed);
            // Lane changes: not for bikes (they weave), vehicles on a call, or big ones the game keeps in the right lane
            WdStage("UpdateLanes", poolIndex);
            UpdateLanes(vehicle, xdata, modelMax.y, speed, desired, isBike || onEmergencyCall || (ap.m_nCarCtrlFlags & 0x10));
            if (isBike) UpdateBikeWeaving(vehicle, xdata, speed);
            if (xdata.turnSide != 0 && xdata.turnDist < std::max(40.0f, speed * 4.0f)) SetIndicator(xdata, xdata.turnSide, 400);
        }
        else if (xdata.obstacle != OBSTACLE_NONE) {
            xdata.gap = std::max(xdata.gap - (speed - xdata.leaderSpeed) * dt, 0.1f);
        }

        // The leader's acceleration (openpilot radard): its speed differentiated over time, smoothed; reset when the leader
        // changes, physics spikes (crashes) ignored. Braking projected ~1 s ahead with openpilot's decay (tau 1.5 s:
        // a * tau * (1 - e^(-1/tau)) = 0.73 a): we react to a hard brake before the speed difference shows it
        float leaderSpeedEff = xdata.leaderSpeed;
        if (cfgLeadAccel && xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderVeh) {
            const unsigned int nowMs = CTimer::m_snTimeInMilliseconds;
            if (xdata.leaderVeh != xdata.accLeader || nowMs - xdata.accLeaderTime > 500) {
                xdata.accLeader = xdata.leaderVeh;
                xdata.leaderAccel = 0.0f;
                xdata.fcwTicks = 0;
            }
            else if (nowMs - xdata.accLeaderTime >= 50) {
                const float a = (xdata.leaderSpeed - xdata.accLeaderSpeed) / ((nowMs - xdata.accLeaderTime) / 1000.0f);
                if (std::abs(a) < 12.0f) xdata.leaderAccel += (a - xdata.leaderAccel) * 0.25f;
            }
            if (nowMs - xdata.accLeaderTime >= 50 || xdata.accLeader != xdata.leaderVeh) {
                xdata.accLeaderSpeed = xdata.leaderSpeed;
                xdata.accLeaderTime = nowMs;
            }
            if (xdata.leaderAccel < -0.5f) leaderSpeedEff = std::max(xdata.leaderSpeed + xdata.leaderAccel * 0.73f, 0.0f);
        }
        else xdata.accLeader = nullptr;

        // Intelligent Driver Model: acceleration wanted for the free road plus the interaction with the obstacle ahead
        float v = speed;
        float accelWanted = accel * (1.0f - std::pow(std::min(v / desired, 2.0f), 4.0f));
        if (xdata.obstacle != OBSTACLE_NONE) {
            float dv = v - leaderSpeedEff;
            // Freeways and fast roads: closer (HighwayGapFactor of the time gap, at least 0.3 s), as on real freeways
            const bool fastRoadGap = xdata.roadType == ROAD_HIGHWAY || xdata.roadType == ROAD_FAST;
            // Getting ready to overtake: 40-60% of the following gap (at least 0.25 s), like a driver closing up before
            // pulling out to pass
            float tg = fastRoadGap ? std::max(timeGap * cfgHighwayGapFactor, 0.25f) : std::max(timeGap * cfgCityGapFactor, 0.3f);
            if (CTimer::m_snTimeInMilliseconds < xdata.overtakePrepUntil && xdata.leaderSpeed > 1.5f)
                tg = std::max(tg * Lerp(0.6f, 0.4f, xdata.aggression), 0.25f);
            float sStar = minGap + std::max(0.0f, v * tg + (v * dv) / (2.0f * std::sqrt(accel * decel)));
            // IDM+: the lower of the free-road and the following accelerations. Plain IDM subtracts one from the other:
            // behind a car going about the speed it wants, the free-road term is ~0 and it settled far behind (the gap
            // grows as 1/sqrt(1 - (v/v0)^4)); IDM+ settles at the gap it wants
            // Far behind it: free road for as long as there's room to slow to its speed at the gap it wants with 60% of the
            // comfortable braking (and 5 m spare). IDM's approach term (v * dv) held cars at ~75 km/h 200 m behind one at
            // 70: they closed up like snails. Within that braking distance IDM+ takes over and brings it down to the gap
            const float room = xdata.gap - (minGap + v * tg);
            const bool farBehind = dv <= 0.0f ? room > 0.0f : room > dv * dv / (2.0f * decel * 0.6f) + 5.0f;
            if (farBehind) accelWanted = accel * (1.0f - std::pow(std::min(v / desired, 2.0f), 4.0f));
            else accelWanted = accel * std::min(1.0f - std::pow(std::min(v / desired, 2.0f), 4.0f),
                1.0f - std::pow(sStar / std::max(xdata.gap, 0.1f), 2.0f));
        }

        // Making room for a vehicle that signals into our lane: follow it as if it were already in front, with a shorter
        // gap and gentle braking (letting someone in is never an emergency stop)
        bool yielding = false;
        if (xdata.yieldTo && CTimer::m_snTimeInMilliseconds - xdata.yieldTime < 600) {
            float dv = v - xdata.yieldSpeed;
            float sStar = minGap * 0.7f + std::max(0.0f, v * timeGap * 0.6f + (v * dv) / (2.0f * std::sqrt(accel * decel)));
            float yieldAccel = accel * (1.0f - std::pow(std::min(v / desired, 2.0f), 4.0f)) -
                accel * std::pow(sStar / std::max(xdata.yieldGap, 0.1f), 2.0f);
            yieldAccel = std::max(yieldAccel, -decel * 0.8f);
            if (yieldAccel < accelWanted) { accelWanted = yieldAccel; yielding = true; }
        }

        // The AI doses its gas by how far it is from the cruise speed. So when we want to speed up we ask for the
        // full desired speed (full throttle); only when we must slow down we ask for the speed wanted in ~1s
        float target = desired;
        xdata.limiter = desiredLimiter;
        if (accelWanted < 0.0f) {
            target = std::clamp(v + accelWanted * 1.0f, 0.0f, desired);
            if (yielding) xdata.limiter = LIMIT_YIELD;
            else if (xdata.obstacle != OBSTACLE_NONE) xdata.limiter = LIMIT_LEADER;
        }
        if (IsQueuedBehind(xdata, minGap)) {
            target = 0.0f;
            xdata.limiter = LIMIT_LEADER;
        }
        // Never faster than what still stops at minGap behind a real vehicle/ped. Close behind a stopped car the IDM
        // wants ~0 acceleration, and asking the full desired speed there made the game floor it into the car ahead
        // Also if the one ahead brakes hard (~6 m/s2, it brakes later and harder for curves and lights now): our stopping
        // distance within the gap plus its own (it was "its speed + what stops in the gap", rear-ends when it braked)
        // Both brake the same (ours: 1.2 x comfortable, at most 4.5 m/s2), 0.2 s to react. It assumed the one ahead braking at
        // 8 m/s2 and us at 3.5: right behind it the cap was 66% of its speed, and keeping its speed needed 0.08 v^2 of gap
        // (32 m at 72 km/h, 72 m at 108): cars hung far back. At the same speed this allows following close (the IDM sets
        // the distance); towards a stopped one it's as before (assuming 6 m/s2 there, cars rear-ended queues at lights)
        if (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED) {
            const float b = std::min(decel * 1.2f, 4.5f), vL = std::max(leaderSpeedEff, 0.0f);
            float stopCap = std::sqrt(vL * vL + 2.0f * b * std::max(xdata.gap - minGap - v * 0.2f, 0.0f));
            if (stopCap < target) {
                target = stopCap;
                xdata.limiter = LIMIT_LEADER;
            }
            // Forward collision warning (openpilot: crash_cnt > 2, "radar is glitchy"): the leader braking over 3 m/s2 and
            // less than 1.8 s to reach it, seen on 2 readings in a row: down to its projected speed right away
            const float closing = v - std::max(xdata.leaderSpeed, 0.0f);
            const bool fcwNow = cfgLeadAccel && xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderAccel < -3.0f && closing > 0.5f &&
                xdata.gap / closing < 1.8f;
            xdata.fcwTicks = fcwNow ? static_cast<unsigned char>(std::min(xdata.fcwTicks + 1, 10)) : 0;
            if (xdata.fcwTicks >= 2) {
                if (xdata.fcwTicks == 2) fcwCount++;
                target = std::min(target, std::max(vL - 1.0f, 0.0f));
                xdata.limiter = LIMIT_LEADER;
            }
        }

        // On the racing line the corners are wider than in the lane center
        bool onRacingLine = racer && cfgRacingLine && xdata.lineCount >= 2 && xdata.lineBlend > 0.5f;
        float curveSpeed = onRacingLine ? xdata.lineCurveSpeed : xdata.curveSpeed;
        // On the player's line: the player's speeds there instead of the curve estimates (see UpdateGhost)
        if (racer) UpdateGhost(vehicle, xdata, decel);
        else xdata.onGhost = false;
        if (xdata.onGhost) {
            curveSpeed = xdata.ghostSpeed;
            ghostFrames++;
            if (vehicle == weaveWatch) ghostWatchedFrames++;
        }
        if (cfgCurveLookahead && curveSpeed < target) {
            target = curveSpeed;
            xdata.limiter = (!onRacingLine && xdata.curveIsJunction) ? LIMIT_JUNCTION : LIMIT_CURVE;
        }
        // Crests are on the lane center path; they apply on the racing line too
        if (onRacingLine && xdata.curveIsCrest && xdata.curveSpeed < target) {
            target = xdata.curveSpeed;
            xdata.limiter = LIMIT_CREST;
        }
        else if (xdata.limiter == LIMIT_CURVE && xdata.curveIsCrest && !onRacingLine) {
            xdata.limiter = LIMIT_CREST;
        }

        if (cfgHeadingLimiter && xdata.headingSpeed < target && !xdata.onGhost) {
            target = xdata.headingSpeed;
            xdata.limiter = LIMIT_HEADING;
        }

        bool stoppingForLight = false;
        if (cfgTrafficLightDetection && xdata.lightSpeed < target) {
            target = xdata.lightSpeed;
            xdata.limiter = LIMIT_LIGHT;
            stoppingForLight = xdata.lightColor != LIGHT_GREEN;
        }

        if (cfgJunctionProtection && xdata.crossSpeed < target) {
            target = xdata.crossSpeed;
            xdata.limiter = LIMIT_CROSS_TRAFFIC;
            stoppingForLight = true; // allowed to stop completely before the junction
        }

        if (xdata.bFoundBump && checkBumps == 1) {
            float bumpSpeed = desired / cfgBumpSpeedDiv;
            if (bumpSpeed < target) { target = bumpSpeed; xdata.limiter = LIMIT_BUMP; }
        }

        // The minimum speed keeps cars from getting stuck on false obstacles (walls, objects). A red light and a real
        // vehicle/ped ahead are allowed to stop them: with the minimum the car creeps into the one ahead and the game
        // then reverses it (see IsQueuedBehind)
        if (bypassing) {
            // Slowly around the blocking vehicle (still stopping for red lights and cross traffic)
            target = std::min({ desired, cfgBypassSpeed / MPS_TO_KMH, xdata.lightSpeed, xdata.crossSpeed });
            xdata.limiter = LIMIT_BYPASS;
        }
        bool realLeader = xdata.limiter == LIMIT_LEADER && (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED);
        xdata.waitState = stoppingForLight ? 1 : ((realLeader && target < 0.5f) ? 2 : 0);
        float cruise = std::max(target * MPS_TO_CRUISE, (stoppingForLight || realLeader) ? 0.0f : cfgCruiseMinSpeed);
        if (stoppingForLight || realLeader) KeepGameStuckTimersFresh(ap);
        if (subClass == VEHICLE_BMX) {
            float bmxCruise = std::min(cruise * cfgBicycleSpeedMult, cfgBicycleCruiseMaxSpeed);
            if (bmxCruise < cruise) xdata.limiter = LIMIT_BICYCLE;
            cruise = bmxCruise;
        }
        cruise = std::min(cruise, 127.0f);
        xdata.targetSpeed = cruise / MPS_TO_CRUISE;
        // Rounded up: truncated, the game's own speed control braked down to just under our target, and we let its brake
        // through (it looked like braking for a reason): a gas/brake loop at the target speed
        ap.m_nCruiseSpeed = static_cast<char>(std::min(std::ceil(cruise), 127.0f));
    }

    // Stopped/slow vehicle or ped right in front. CCarAI::UpdateCarAI (0x41FA99) reverses a car whose cruise speed isn't 0,
    // that is almost stopped and has been colliding for 1 s (driving styles 1/2/3/5/6; 20+ s for 0/4), so a car waiting
    // behind another must have cruise 0, not just a low one
    // While this mod holds a car (cruise 0) CCarAI::UpdateCarAI skips its stuck check before resetting the stuck timer
    // (CAutoPilot +0x1C) and the "not moving" time (+0x20). They went stale while waiting, so the frame the car was
    // allowed to go again the game found it "stuck" and reversed it at once. Waiting is not being stuck
    static void KeepGameStuckTimersFresh(CAutoPilot& ap) {
        ap.m_nTimeToStartMission = CTimer::m_snTimeInMilliseconds;
        ap.m_nTimeSwitchedToRealPhysics = CTimer::m_snTimeInMilliseconds;
    }

    // Is the stopped vehicle ahead blocking the lane, instead of just waiting in traffic?
    // A vehicle (moving or not) right in front of 'veh': it's in a queue, not stopped on its own. Unless the one in front
    // of it is the abandoned/wrecked one
    static bool InQueue(CVehicle* veh) {
        CVector mn, mx;
        GetEntityDimensions(veh, mn, mx);
        CColPoint colPoint;
        CEntity* entity = nullptr;
        CWorld::pIgnoreEntity = veh;
        bool hit = CWorld::ProcessLineOfSight(GetWorldCoordWithOffset(veh, { 0.0f, mx.y - 0.3f, (mn.z + mx.z) * 0.5f }),
            GetWorldCoordWithOffset(veh, { 0.0f, mx.y + 8.0f, (mn.z + mx.z) * 0.5f }), colPoint, entity,
            false, true, false, false, false, false, false, false);
        CWorld::pIgnoreEntity = nullptr;
        if (!hit || !entity || entity->m_nType != ENTITY_TYPE_VEHICLE) return false;
        CVehicle* ahead = static_cast<CVehicle*>(entity);
        return ahead->m_pDriver && ahead->m_nStatus != STATUS_WRECKED && ahead->m_fHealth > 0.0f;
    }

    // The road it's on has lanes one way only (going round something can't take it into oncoming traffic)
    static bool OneWayHere(CVehicle* veh) {
        const CAutoPilot& ap = veh->m_autoPilot;
        CPathNode* curr = GetNode(ap.m_currentAddress);
        CPathNode* next = GetNode(ap.m_startingRouteNode);
        if (!curr || !next) return false;
        CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode);
        return link && LanesToward(link, ap.m_currentAddress) == 0;
    }

    static bool LeaderIsBlocking(CVehicle* me, CVehicle* leader, float queuedTime) {
        if (!leader->m_pDriver || leader->m_nStatus == STATUS_WRECKED) return true; // abandoned / wrecked
        // Waiting behind someone itself: a queue (in a turn the cars stand across our way). Going round it squeezed past
        // the whole queue scraping it
        const ExtendedData& lx = vehExData.Get(leader);
        // In a queue (someone in front of it): never round it. In long queues the ones stopped 25 s counted as stuck and
        // cars behind went round them into the oncoming lane
        if (InQueue(leader)) return false;
        // At the head of a queue for a red light or cross traffic (its own sensors say so, the light still red): waiting,
        // however long (the test town's actuated reds last up to ~35 s, and the cars behind went round the queue through
        // the junction with the game's weaving style)
        if (CTimer::m_snTimeInMilliseconds - lx.lastProcessed < 500 && lx.waitState == 1 &&
            (lx.lightColor == LIGHT_RED || lx.lightColor == LIGHT_YELLOW || lx.limiter == LIMIT_CROSS_TRAFFIC)) return false;
        // Stopped this long, whatever for: stuck (no light holds anyone 25 s). A bike wedged against a wall at the head of a
        // queue, "waiting for the light", held the whole street
        if (lx.stillTime > 25.0f && queuedTime > 10.0f) return true;
        // Stopped across our way (not a queue: a queue points the same way) for a while: stuck in the junction, a gridlock
        if (std::abs(CVector2D::Dot(leader->GetForward().To2D(), me->GetForward().To2D())) < 0.7f && lx.stillTime > 6.0f) return true;
        if (CTimer::m_snTimeInMilliseconds - lx.lastProcessed > 500) return queuedTime > 8.0f; // not ours (mission, player...)
        if (lx.bypassUntil) return false;                // it's getting around something itself, it'll move
        return lx.waitState == 0 && lx.stillTime > 5.0f; // stopped for no traffic reason: crashed, stuck
    }

    // A lane change round a vehicle blocking ours, on a road with 2+ lanes our way: the next lane (left first) when it's
    // clear beside us and nobody is coming up fast in it (within ~4 s)
    static bool BypassByLaneChange(CVehicle* veh, ExtendedData& xdata, CVehicle* blocker, unsigned int now) {
        CAutoPilot& ap = veh->m_autoPilot;
        CPathNode* curr = GetNode(ap.m_currentAddress);
        CPathNode* next = GetNode(ap.m_startingRouteNode);
        if (!curr || !next || xdata.laneState == LANE_CHANGING) return false;
        CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode);
        if (!link) return false;
        int lanes = std::min(LanesToward(link, ap.m_startingRouteNode), 7);
        if (lanes < 2) return false;
        CVector2D d = (GetNodePos(next) - GetNodePos(curr)).To2D();
        float len = d.Magnitude();
        if (len < 0.5f) return false;
        d *= 1.0f / len;
        const CVector2D r(d.y, -d.x);
        const CVector2D lp(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        const float ow = link->OneWayLaneOffset();
        const CVector2D pos = veh->GetPosition().To2D();
        float laneF = CVector2D::Dot(pos - lp, r) / LANE_WIDTH - ow;
        int myLane = std::clamp(static_cast<int>(std::floor(laneF + 0.5f)), 0, lanes - 1);
        for (int target : { myLane - 1, myLane + 1 }) {
            if (target < 0 || target >= lanes) continue;
            int side = target > myLane ? 1 : -1;
            if (!SideClear(veh, xdata, side, 0.0f)) continue;
            bool fastBehind = false;
            for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && !fastBehind; k++) {
                CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                if (!o || o == veh || o == blocker || std::abs(o->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
                CVector2D op = o->GetPosition().To2D();
                float lon = CVector2D::Dot(op - pos, d);
                int oLane = static_cast<int>(std::floor(CVector2D::Dot(op - lp, r) / LANE_WIDTH - ow + 0.5f));
                if (oLane != target || lon > 12.0f || lon < -120.0f) continue;
                float vo = CVector2D::Dot(o->m_vecMoveSpeed.To2D(), d) * GAME_SPEED_TO_MPS;
                fastBehind = lon > -10.0f || (vo > 2.0f && -lon / vo < 4.0f); // beside us, or arriving within 4 s
            }
            if (fastBehind) continue;
            xdata.changeTarget = target;
            xdata.changeOrigin = myLane;
            xdata.changeFromF = laneF;
            xdata.changeStart = now;
            xdata.changeDuration = 2.8f;
            xdata.changeArrived = false;
            xdata.changeAfter = LANE_KEEP;
            xdata.laneState = LANE_CHANGING;
            xdata.lastLaneChange = now;
            xdata.pendingLane = -1;
            xdata.indicator = side;
            xdata.indicatorUntil = now + 3200;
            return true;
        }
        return false;
    }

    // Queued for a while behind a vehicle that blocks the lane: go around it with the bike logic (driving style 6,
    // which in FollowPath skips the "car ahead" speed multiplier, table @ 0x43580C) until it's behind us
    static bool UpdateBypass(CVehicle* vehicle, ExtendedData& xdata, bool queued, float dt) {
        CAutoPilot& ap = vehicle->m_autoPilot;
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        if (xdata.bypassUntil) {
            CVehicle* blocker = xdata.bypassBlocker;
            bool passed = !blocker || !CPools::ms_pVehiclePool->IsObjectValid(blocker) ||
                CVector::Dot(blocker->GetPosition() - vehicle->GetPosition(), vehicle->GetForward()) < -2.0f;
            // It's moving again: no longer blocking, just follow it (the bike logic ignores the car ahead and kept
            // squeezing past it at half a metre until it hit a wall)
            bool moving = !passed && blocker->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS > 3.0f;
            // Rubbing against a vehicle while squeezing past: give up and wait (one scraped along a stopped car at 2 km/h
            // for seconds, six contacts)
            bool scraping = now - vehicle->m_nLastCollisionTime < 300 && vehicle->m_pDamageEntity &&
                vehicle->m_pDamageEntity->m_nType == ENTITY_TYPE_VEHICLE;
            if (scraping) { xdata.noBypassUntil = now + 10000; bypassScrapeCount++; }
            if (!passed && !moving && !scraping && now < xdata.bypassUntil) return true;
            ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(xdata.savedStyle);
            xdata.bypassUntil = 0;
            xdata.bypassBlocker = nullptr;
            lg << "Bypass " << (passed ? "done" : "timed out") << " (veh " << CPools::GetVehicleRef(vehicle) << ")\n";
            return false;
        }
        if (!cfgBypassBlocked || !queued || xdata.waitState != 2) { xdata.queuedTime = 0.0f; return false; }
        if (now < xdata.noBypassUntil) return false;
        // A red light ahead: the queue is waiting for it, nobody is blocking
        if (xdata.lightColor == LIGHT_RED || xdata.lightColor == LIGHT_YELLOW) { xdata.queuedTime = 0.0f; return false; }
        // Not in or near a junction: going round a car there means going through the junction across everyone
        {
            CPathNode* nextNode = GetNode(vehicle->m_autoPilot.m_startingRouteNode);
            CPathNode* currNode = GetNode(vehicle->m_autoPilot.m_currentAddress);
            if ((nextNode && nextNode->NumberAdjNodes > 2 && (GetNodePos(nextNode) - vehicle->GetPosition()).Magnitude2D() < 25.0f) ||
                (currNode && currNode->NumberAdjNodes > 2 && (GetNodePos(currNode) - vehicle->GetPosition()).Magnitude2D() < 25.0f))
                return false;
        }
        xdata.queuedTime += dt;
        CVehicle* leader = xdata.leaderVeh;
        if (!leader || !CPools::ms_pVehiclePool->IsObjectValid(leader)) return false;
        // Wrecked (exploded) or without a driver: it will never move. Go around it right away, always
        const bool dead = !leader->m_pDriver || leader->m_nStatus == STATUS_WRECKED || leader->m_fHealth <= 0.0f;
        if (xdata.queuedTime < (dead ? 1.5f : cfgBypassWait)) return false;
        if (!dead && !LeaderIsBlocking(vehicle, leader, xdata.queuedTime)) return false;
        // Two or more lanes our way: round it by changing lanes (indicator, the smooth S, side sensors), like passing a car.
        // The bike logic squeezed past broken-down cars on freeways scraping them and the barrier, and gave up
        if (BypassByLaneChange(vehicle, xdata, leader, now)) {
            xdata.savedStyle = static_cast<unsigned char>(ap.m_nCarDrivingStyle);
            // Style 6 only so the game doesn't hold it behind the blocker (car-ahead multiplier); the lane change steers
            ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
            xdata.bypassUntil = now + 12000;
            xdata.bypassBlocker = leader;
            xdata.queuedTime = 0.0f;
            bypassCount++;
            bypassLaneCount++;
            lg << "Bypass by lane change (veh " << CPools::GetVehicleRef(vehicle) << " around veh " << CPools::GetVehicleRef(leader) << ")\n";
            return true;
        }
        // Never through the oncoming lanes: the bike logic squeezes past only on one-way roads. On two-way roads it went
        // round queues into the cars coming the other way (the Bayside gridlock). A dead car there is removed out of sight
        if (!OneWayHere(vehicle)) {
            if (dead && leader->m_nCreatedBy == RANDOM_VEHICLE && !leader->GetIsOnScreen() &&
                std::find(spawnRemovals.begin(), spawnRemovals.end(), leader) == spawnRemovals.end()) {
                spawnRemovals.push_back(leader);
                brokenRemovedCount++;
            }
            noOncomingBypassCount++;
            xdata.noBypassUntil = now + 5000;
            return false;
        }
        // Otherwise only with room beside it to go around (the side sensors, one side or the other)
        if (!dead && !SideClear(vehicle, xdata, -1, 0.0f) && !SideClear(vehicle, xdata, 1, 0.0f)) return false;
        xdata.savedStyle = static_cast<unsigned char>(ap.m_nCarDrivingStyle);
        ap.m_nCarDrivingStyle = static_cast<eCarDrivingStyle>(6);
        xdata.bypassUntil = now + 12000;
        xdata.bypassBlocker = leader;
        xdata.queuedTime = 0.0f;
        bypassCount++;
        lg << "Bypass started (veh " << CPools::GetVehicleRef(vehicle) << " around veh " << CPools::GetVehicleRef(leader) << ")\n";
        return true;
    }

    static bool IsQueuedBehind(const ExtendedData& xdata, float minGap) {
        if (xdata.queueStopped && xdata.obstacle == OBSTACLE_VEHICLE) return true; // held by stop-and-go: queued for the game too
        return (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED) && xdata.leaderSpeed < 1.5f &&
            xdata.gap < minGap + 0.3f; // stops close behind (it was minGap + 5 m: queues at lights were far apart)
    }

    // Where a point is along the route ahead (m from the current node) and across it (lanes of that segment). With 'links',
    // only on those road links (another vehicle must be on our road, not on a ramp or a road running close beside it)
    static bool ProjectOnRoute(const ExtendedData& xdata, const float* cum, const CVector2D& p, CCarPathLink* const* links,
        float& along, float& laneF, CVector2D& dirOut)
    {
        float best = 20.0f; // 4 lanes of 5.4 m and a median: lanes far from the node line
        bool found = false;
        // From the piece before the current node (previous -> current): the car is often still on it, the route data
        // counts from the current node (negative 'along' there)
        for (int seg = 0; seg + 1 < xdata.pathCount; seg++) {
            if (!xdata.pathLinkOk[seg]) continue;
            if (links && xdata.pathLink[seg] != links[0] && xdata.pathLink[seg] != links[1]) continue;
            CVector2D a = xdata.path[seg].To2D(), d = xdata.path[seg + 1].To2D() - a;
            float len2 = d.MagnitudeSqr();
            if (len2 < 0.25f) continue;
            float len = std::sqrt(len2);
            // Past the segment's ends by more than 2 m: another segment's (at a corner the clamped end read the lanes of
            // the segment before it)
            const float tRaw = CVector2D::Dot(p - a, d) / len2;
            // The first piece reaches back 40 m: the car is often still coming up to path[0] (the log: 3-8 m before it)
            if (tRaw * len < (seg == 0 ? -40.0f : -2.0f) || (tRaw - 1.0f) * len > 2.0f) continue;
            float t = std::clamp(tRaw, 0.0f, 1.0f);
            float dist = (a + d * t - p).Magnitude();
            if (dist >= best) continue;
            CVector2D dir = d * (1.0f / len);
            best = dist;
            found = true;
            along = seg == 0 ? (t - 1.0f) * len : cum[seg] + t * len;
            laneF = CVector2D::Dot(p - xdata.pathLinkPos[seg], CVector2D(dir.y, -dir.x)) / LANE_WIDTH - xdata.pathLaneOffset[seg];
            dirOut = dir;
        }
        return found;
    }

    // Lanes the car will be in 's' metres ahead: from where it really is now (it may sit between lanes) to the lane it steers
    // for, over ~1.5 s. Both lanes while changing lanes
    static void RouteLaneRefs(CVehicle* veh, const ExtendedData& xdata, float myLaneF, float s, float speed, float& refA, float& refB) {
        const CAutoPilot& ap = veh->m_autoPilot;
        const float laneB = static_cast<float>(xdata.laneState == LANE_CHANGING ? xdata.changeTarget : ap.m_nNextLane);
        const bool pullingOut = xdata.laneState == LANE_CHANGING && xdata.laneAction == 1 && std::abs(myLaneF - ap.m_nNextLane) > 0.45f;
        const float laneA = pullingOut ? laneB : static_cast<float>(ap.m_nNextLane);
        const float blend = std::clamp(s / std::max(15.0f, speed * 1.5f), 0.0f, 1.0f);
        refA = myLaneF + (laneA - myLaneF) * blend;
        refB = myLaneF + (laneB - myLaneF) * blend;
    }

    // Is 'other' ahead of us in the path we'll drive? Its body and ours overlapping sideways (+0.5 m) along the route, the
    // curve and our lane change taken into account. Unknown for vehicles off the road network, across the road (crashed) or
    // not ahead on our route: the rays judge those
    static eRouteVerdict JudgeOnRoute(CVehicle* veh, const ExtendedData& xdata, CVehicle* other, float speed, float myHalfWidth,
        float& lateralGap, float& ahead)
    {
        const int n = xdata.pathCount;
        if (n < 3) { routeUnknownWhy[0]++; return ROUTE_UNKNOWN; }
        CCarPathLink* links[2] = { LinkFromAddress(other->m_autoPilot.m_nCurrentPathNodeInfo),
            LinkFromAddress(other->m_autoPilot.m_nNextPathNodeInfo) };
        if (other->m_nStatus == STATUS_WRECKED || (!links[0] && !links[1])) { routeUnknownWhy[1]++; return ROUTE_UNKNOWN; }
        float cum[MAX_LOOKAHEAD_NODES + 1] = {};
        for (int i = 2; i < n; i++) cum[i] = cum[i - 1] + (xdata.path[i] - xdata.path[i - 1]).Magnitude2D();
        float myAlong, myLaneF, oAlong, oLaneF;
        CVector2D myDir, oDir;
        if (!ProjectOnRoute(xdata, cum, veh->GetPosition().To2D(), nullptr, myAlong, myLaneF, myDir)) {
            routeUnknownWhy[2]++;
            static int offRouteLogged = 0;
            if (offRouteLogged++ < 25) {
                const CVector2D p = veh->GetPosition().To2D();
                lg << "Route leader: veh " << CPools::GetVehicleRef(veh) << " not on its own route: pathCount " << n << ", links ok "
                   << xdata.pathLinkOk[0] << xdata.pathLinkOk[1] << (n > 3 ? xdata.pathLinkOk[2] : 9) << ", dist to path[0] "
                   << (xdata.path[0].To2D() - p).Magnitude() << " [1] " << (xdata.path[1].To2D() - p).Magnitude() << " [2] "
                   << (xdata.path[2].To2D() - p).Magnitude() << ", seg 1 len " << (xdata.path[2] - xdata.path[1]).Magnitude2D()
                   << ", processed " << CTimer::m_snTimeInMilliseconds - xdata.lastProcessed << " ms ago\n";
            }
            return ROUTE_UNKNOWN;
        }
        if (!ProjectOnRoute(xdata, cum, other->GetPosition().To2D(), links, oAlong, oLaneF, oDir)) { routeUnknownWhy[3]++; return ROUTE_UNKNOWN; }
        // Across the road (crashed, turning across): the rays'. Coming the other way it's judged too: in its own lanes not
        // ours to brake for (the rays braked for oncoming cars 11 m to the side in curves), in our path an obstacle
        if (std::abs(CVector2D::Dot(other->GetForward().To2D(), oDir)) < 0.7f) { routeUnknownWhy[5]++; return ROUTE_UNKNOWN; }
        {
            CVector oMin, oMax;
            GetEntityDimensions(other, oMin, oMax);
            if (oAlong + oMax.y <= myAlong) { routeUnknownWhy[4]++; return ROUTE_UNKNOWN; } // all of it behind our centre
        }
        ahead = oAlong - myAlong;
        float refA, refB;
        RouteLaneRefs(veh, xdata, myLaneF, ahead, speed, refA, refB);
        const float dLanes = std::max({ std::min(refA, refB) - oLaneF, oLaneF - std::max(refA, refB), 0.0f });
        // Its width across the road: a long vehicle at an angle (turning, changing lanes, half across after a knock) covers
        // more of it than its width
        CVector oMin, oMax;
        GetEntityDimensions(other, oMin, oMax);
        const float c = std::abs(CVector2D::Dot(other->GetForward().To2D(), oDir));
        const float oHalfWidth = std::max(oMax.x, -oMin.x) * c + std::max(oMax.y, -oMin.y) * std::sqrt(std::max(1.0f - c * c, 0.0f));
        lateralGap = dLanes * LANE_WIDTH - myHalfWidth - oHalfWidth;
        // Much slower or stopped: a wider margin before calling it the next lane (a wrong guess there is a hard rear-end)
        const float otherSpeed = CVector::Dot(other->m_vecMoveSpeed, veh->GetForward()) * GAME_SPEED_TO_MPS;
        return lateralGap < (otherSpeed < speed - 5.0f ? 1.2f : 0.5f) ? ROUTE_IN_LANE : ROUTE_OTHER_LANE;
    }

    static void UpdateObstacles(CVehicle* vehicle, ExtendedData& xdata, const CVector& modelMin, const CVector& modelMax,
        bool isBike, bool racer, float speed, float timeGap, float decel)
    {
        float speedKmh = speed * MPS_TO_KMH;
        float speedFactor = std::min(speedKmh / 40.0f, 1.0f);
        // Original look distance
        float shortDist = std::max(speed * (cfgFrontMultDist / GAME_SPEED_TO_MPS), 1.0f);
        // Center line looks as far as needed to stop comfortably, and never less than 10 m: cars wait ~3 m behind the
        // one ahead, and with a ~3 m range at standstill that car blinked in/out of view and the car lurched forward
        float longDist = std::clamp(speed * timeGap + (speed * speed) / (2.0f * decel) + 3.0f, std::max(shortDist, 10.0f), 150.0f);
        // Side lines are for things right in front of the corners. Racers keep them short and narrow,
        // otherwise at high speed they "see" cars in other lanes and parked cars and brake for nothing
        float sideDist = racer ? std::min(shortDist, cfgRacerSideRayLength) : shortDist;
        float sideSpread = racer ? 0.0f : speedKmh / cfgSidesSpeedOffsetDiv;

        float steerOffset = vehicle->m_fSteerAngle * (20.0f * speedFactor) * -1.0f;
        float frontHeight = std::clamp(modelMin.z * 0.4f, -1.0f, 1.0f);
        float frontHeightBonus = isBike ? 0.5f : 0.15f;
        float heightDiffLimit = isBike ? cfgHeightDiffLimit * 2.0f : cfgHeightDiffLimit;

        // A real drop/wall only: ground not found (not streamed in) is not an obstacle,
        // and up to a 35% grade over the line length is just a slope
        bool forceObstacle = false;
        // A drop/wall is only one on the way the car is going: the side rays reach past the edge of bridges and elevated
        // roads (the ground far below, the water) and a point on the planned route is road. Both made "walls" that braked
        // racers on bridges with nothing ahead
        auto onRoute = [&](const CVector& coord) {
            for (int i = 1; i + 1 < std::min(xdata.pathCount, 10); i++) {
                const CVector2D a = xdata.path[i].To2D(), d = xdata.path[i + 1].To2D() - a;
                const float l2 = d.MagnitudeSqr();
                const float u = l2 > 0.01f ? std::clamp(CVector2D::Dot(coord.To2D() - a, d) / l2, 0.0f, 1.0f) : 0.0f;
                if ((a + d * u - coord.To2D()).Magnitude() < 5.0f) return true;
            }
            return false;
        };
        auto snapToGround = [&](CVector& coord, float dist, float height, bool side = false) {
            bool found = false;
            float newZ = FindGroundZ({ coord.x, coord.y, coord.z + cfgCheckGroundHeight + 2.0f }, &found);
            if (!found) return;
            if (std::abs(newZ - coord.z) > std::max(heightDiffLimit, dist * 0.35f)) {
                if (!side && !onRoute(coord)) forceObstacle = true;
            }
            else coord.z = newZ + height;
        };

        CVector* a = xdata.rayA;
        CVector* b = xdata.rayB;
        int numRays = 0;

        // C: follows the terrain in ~25m pieces, so crests, dips and bumps of the road itself aren't seen as walls
        // At body height: near the bottom it passed right at the height of the bumper edge of the car ahead and,
        // depending on how both cars pitched, hit it or went under it
        const float centerHeight = std::max(frontHeight + frontHeightBonus, 0.0f);
        CVector start = GetWorldCoordWithOffset(vehicle, { 0.0f, modelMax.y, centerHeight });
        int pieces = std::clamp(static_cast<int>(std::ceil(longDist / 25.0f)), 1, MAX_RAYS - 3);
        float centerOffset = steerOffset * (longDist / shortDist);
        for (int p = 1; p <= pieces; p++) {
            float f = static_cast<float>(p) / pieces;
            CVector end = GetWorldCoordWithOffset(vehicle, { centerOffset * f, modelMax.y + longDist * f, centerHeight });
            snapToGround(end, longDist * f, std::max(cfgSensorHeight, frontHeightBonus * 2.0f));
            a[numRays] = start;
            b[numRays] = end;
            numRays++;
            start = end;
        }
        const int centerRays = numRays;

        if (!isBike) {
            float sideSteerOffset = steerOffset * (sideDist / shortDist);
            // L
            float steerBackOffset = std::max(modelMax.y * vehicle->m_fSteerAngle, 0.0f);
            a[numRays] = GetWorldCoordWithOffset(vehicle, { modelMin.x, modelMax.y - steerBackOffset, frontHeight + frontHeightBonus });
            b[numRays] = GetWorldCoordWithOffset(vehicle, { modelMin.x - sideSpread + sideSteerOffset, modelMax.y + sideDist, frontHeight / 1.5f });
            snapToGround(b[numRays], sideDist, cfgFinalGroundHeight, true);
            numRays++;

            // R
            steerBackOffset = std::min(modelMax.y * vehicle->m_fSteerAngle, 0.0f);
            a[numRays] = GetWorldCoordWithOffset(vehicle, { modelMax.x, modelMax.y + steerBackOffset, frontHeight + frontHeightBonus });
            b[numRays] = GetWorldCoordWithOffset(vehicle, { modelMax.x + sideSpread + sideSteerOffset, modelMax.y + sideDist, frontHeight / 1.5f });
            snapToGround(b[numRays], sideDist, cfgFinalGroundHeight, true);
            numRays++;
        }
        xdata.numRays = numRays;

        for (int i = 0; i < numRays; i++) xdata.rayColor[i] = { 0, 255, 0, 255 };

        xdata.obstacle = OBSTACLE_NONE;
        xdata.gap = 1000.0f;
        xdata.leaderSpeed = 0.0f;
        xdata.leaderVeh = nullptr;

        if (forceObstacle) {
            forcedObstacleFrames++;
            xdata.obstacle = OBSTACLE_FORCED;
            xdata.gap = shortDist;
            for (int i = 0; i < numRays; i++) xdata.rayColor[i] = { 255, 0, 0, 255 };
            return;
        }

        const CVector forward = vehicle->GetForward();
        float centerDistSoFar = 0.0f;
        bool centerBlocked = false;
        CWorld::pIgnoreEntity = vehicle;
        for (int i = 0; i < numRays; i++) {
            bool isCenter = i < centerRays;
            float rayStartDist = isCenter ? centerDistSoFar : 0.0f;
            if (isCenter) centerDistSoFar += a[i].Distance(b[i]);
            if (isCenter && centerBlocked) { xdata.rayColor[i] = { 90, 90, 90, 255 }; continue; } // behind an obstacle

            CColPoint colPoint;
            CEntity* entity = nullptr;
            if (!CWorld::ProcessLineOfSight(a[i], b[i], colPoint, entity, true, true, true, cfgCheckObjects, false, false, false, false)) continue;
            if (entity && entity == xdata.deadlockIgnore && CTimer::m_snTimeInMilliseconds < xdata.deadlockUntil) continue;

            float gap = rayStartDist + a[i].Distance(colPoint.m_vecPoint);
            eObstacleType type = OBSTACLE_BUILDING;
            float leaderSpeed = 0.0f;
            if (entity) {
                switch (entity->m_nType) {
                case ENTITY_TYPE_VEHICLE: {
                    // In another lane: beside our path (the curve we're on taken into account), its body not overlapping
                    // ours sideways, going our way. Not the one ahead: cars braked for one in the next lane with theirs free
                    // (the side rays open out with speed into the next lane, and in curves the centre one points at it)
                    CVehicle* hitVeh = static_cast<CVehicle*>(entity);
                    CVector2D rel = (hitVeh->GetPosition() - vehicle->GetPosition()).To2D();
                    CVector2D f2 = forward.To2D();
                    float lon = CVector2D::Dot(rel, f2);
                    float curv = speed > 3.0f ? xdata.filtYawRate / speed : 0.0f;  // > 0: turning left
                    float lat = f2.x * rel.y - f2.y * rel.x - 0.5f * curv * lon * lon; // left of our path
                    CVector oMin, oMax;
                    GetEntityDimensions(hitVeh, oMin, oMax);
                    bool parallel = CVector2D::Dot(hitVeh->GetForward().To2D(), f2) > 0.85f;
                    // Only within 40 m (a margin of 1 m): further on the curve estimate is metres off and a car stopped in
                    // our lane at 50-66 m read as "the next lane" (one at 129 km/h hit it, seen again at 22 m)
                    // And only one going about our speed (within 5 m/s): a stopped or much slower one always counts, a
                    // wrong guess there is a hard rear-end (the Cadrona at 108 km/h lost a stopped car at 37 m in a curve)
                    const float hitFwdSpeed = CVector::Dot(hitVeh->m_vecMoveSpeed, forward) * GAME_SPEED_TO_MPS;
                    const bool raysSayOtherLane = parallel && lon > 0.0f && lon < 40.0f && hitFwdSpeed > speed - 5.0f &&
                        std::abs(lat) > modelMax.x + std::max(oMax.x, -oMin.x) + 1.0f;
                    if (cfgRouteLeader > 0 && !isBike) {
                        float latGap = 0.0f, ahead = 0.0f;
                        const eRouteVerdict rv = JudgeOnRoute(vehicle, xdata, hitVeh, speed, std::max(modelMax.x, -modelMin.x), latGap, ahead);
                        if (rv == ROUTE_UNKNOWN) routeUnknownCount++;
                        else if ((rv == ROUTE_OTHER_LANE) == raysSayOtherLane) routeAgreeCount++;
                        else {
                            if (rv == ROUTE_OTHER_LANE) routeOtherLaneRaysWouldBrake++;
                            else routeInLaneRaysWouldIgnore++;
                            if (routeLogged++ < 40)
                                lg << "Route leader: veh " << CPools::GetVehicleRef(vehicle) << " at " << speedKmh << " km/h, veh "
                                   << CPools::GetVehicleRef(hitVeh) << " " << ahead << " m ahead on the route at " << hitFwdSpeed * MPS_TO_KMH
                                   << " km/h: route says " << (rv == ROUTE_OTHER_LANE ? "other lane" : "our lane") << " (side gap "
                                   << latGap << " m), the rays " << (raysSayOtherLane ? "other lane" : "our lane") << " (lat " << lat
                                   << " m)" << (cfgRouteLeader == 2 ? ", route used" : "") << "\n";
                        }
                        if (cfgRouteLeader == 2 && rv != ROUTE_UNKNOWN) {
                            if (rv == ROUTE_OTHER_LANE) {
                                xdata.rayColor[i] = { 255, 0, 255, 255 };
                                otherLaneHitCount++;
                                continue;
                            }
                            type = OBSTACLE_VEHICLE;
                            leaderSpeed = std::max(hitFwdSpeed, 0.0f);
                            break;
                        }
                    }
                    if (raysSayOtherLane) {
                        xdata.rayColor[i] = { 255, 140, 0, 255 };
                        otherLaneHitCount++;
                        continue;
                    }
                    type = OBSTACLE_VEHICLE;
                    leaderSpeed = std::max(CVector::Dot(hitVeh->m_vecMoveSpeed, forward) * GAME_SPEED_TO_MPS, 0.0f);
                    break;
                }
                case ENTITY_TYPE_PED: type = OBSTACLE_PED; break;
                case ENTITY_TYPE_OBJECT: type = OBSTACLE_OBJECT; break;
                default: break;
                }
            }

            if (type == OBSTACLE_BUILDING) {
                // Roads are buildings too: a surface facing up is ground (bump, ramp, crest), not a wall
                if (colPoint.m_vecNormal.z > cfgWallNormalZ) {
                    xdata.rayColor[i] = { 0, 160, 255, 255 };
                    continue;
                }
                // Far walls are what curves look like when looking straight; the curve lookahead handles those
                if (gap > shortDist + 3.0f) {
                    xdata.rayColor[i] = { 255, 255, 0, 255 };
                    continue;
                }
            }

            xdata.rayColor[i] = { 255, 0, 0, 255 };
            if (isCenter) centerBlocked = true;
            if (gap < xdata.gap) {
                xdata.gap = gap;
                xdata.obstacle = type;
                xdata.leaderSpeed = leaderSpeed;
                xdata.leaderVeh = type == OBSTACLE_VEHICLE ? static_cast<CVehicle*>(entity) : nullptr;
            }
        }

        // The ray hits where it hits (a sloped rear window, the top of a truck bed): close up that read metres more than
        // the real gap, and a car creeping up in a queue touched the one ahead. Bumper to bumper from both bodies
        if (xdata.obstacle == OBSTACLE_VEHICLE && xdata.leaderVeh) xdata.gap = std::max(std::min(xdata.gap, BodyGap(vehicle, xdata.leaderVeh)), 0.1f);

        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        if (xdata.obstacle == OBSTACLE_VEHICLE || xdata.obstacle == OBSTACLE_PED) {
            xdata.memObstacle = xdata.obstacle;
            xdata.memGap = xdata.gap;
            xdata.memLeaderSpeed = xdata.leaderSpeed;
            xdata.memLeaderVeh = xdata.leaderVeh;
            xdata.memTime = now;
        }
        // A stopped vehicle close ahead doesn't vanish: remembered longer (missing it for an instant made queued cars floor
        // it and brake again, rocking)
        else if (xdata.obstacle == OBSTACLE_NONE && xdata.memObstacle != OBSTACLE_NONE && xdata.memGap < 15.0f &&
            now - xdata.memTime < ((xdata.memGap < 8.0f && xdata.memLeaderSpeed < 1.5f) ? 1500u : 500u)) {
            float elapsed = (now - xdata.memTime) / 1000.0f;
            xdata.obstacle = xdata.memObstacle;
            xdata.leaderSpeed = xdata.memLeaderSpeed;
            xdata.leaderVeh = xdata.memLeaderVeh;
            xdata.gap = std::max(xdata.memGap - (speed - xdata.memLeaderSpeed) * elapsed, 0.1f);
        }
        CWorld::pIgnoreEntity = nullptr;
    }

    // Car following along the road: the vehicle ahead in our lane on the route, segment by segment, not only on the
    // straight sensor line. In a curve the one ahead isn't on that line: a racer at 140 km/h saw a car at 30 km/h only
    // 9 m before hitting it. While changing lanes both lanes count
    static void FindPathLeader(CVehicle* veh, ExtendedData& xdata, float halfLength, float range) {
        const int n = xdata.pathCount;
        if (n < 3) return;
        float cum[MAX_LOOKAHEAD_NODES + 1] = {};
        for (int i = 2; i < n; i++) cum[i] = cum[i - 1] + (xdata.path[i] - xdata.path[i - 1]).Magnitude2D();

        auto project = [&](const CVector2D& p, float& along, float& laneF, CVector2D& dirOut, CCarPathLink* const* links) {
            return ProjectOnRoute(xdata, cum, p, links, along, laneF, dirOut);
        };
        CVector myMin, myMax;
        GetEntityDimensions(veh, myMin, myMax);
        const float myHalfWidth = std::max(myMax.x, -myMin.x);
        const float mySpeed = veh->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;

        const CVector pos = veh->GetPosition();
        float myAlong, myLaneF;
        CVector2D myDir;
        if (!project(pos.To2D(), myAlong, myLaneF, myDir, nullptr)) return;
        const CAutoPilot& ap = veh->m_autoPilot;
        const int laneB = xdata.laneState == LANE_CHANGING ? xdata.changeTarget : ap.m_nNextLane;
        // Pulling out to overtake, past half way: only the new lane counts (it braked for the car it was passing and lost the
        // momentum it closed up for)
        const bool pullingOut = xdata.laneState == LANE_CHANGING && xdata.laneAction == 1 &&
            std::abs(myLaneF - ap.m_nNextLane) > 0.45f;
        const int laneA = pullingOut ? laneB : ap.m_nNextLane;

        float bestGap = range;
        CVehicle* best = nullptr;
        float bestSpeed = 0.0f;
        for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize; k++) {
            CVehicle* other = CPools::ms_pVehiclePool->GetAt(k);
            if (!other || other == veh || other == veh->m_pTrailer || other == veh->m_pTractor) continue;
            if (other == xdata.deadlockIgnore && CTimer::m_snTimeInMilliseconds < xdata.deadlockUntil) continue;
            if (std::abs(other->GetPosition().z - pos.z) > 4.0f) continue; // another level of the road
            if ((other->GetPosition() - pos).Magnitude2D() > range + 15.0f) continue;
            CCarPathLink* links[2] = { LinkFromAddress(other->m_autoPilot.m_nCurrentPathNodeInfo),
                LinkFromAddress(other->m_autoPilot.m_nNextPathNodeInfo) };
            if (!links[0] && !links[1]) continue; // not following roads (parked, mission...): the sensors see those
            float along, laneF;
            CVector2D dir;
            if (!project(other->GetPosition().To2D(), along, laneF, dir, links) || along <= myAlong) continue;
            if (cfgRouteLeader == 2) {
                // Bodies overlapping sideways along the path we'll drive (0.6 of a 5.4 m lane let in cars in the next lane
                // on wide roads, and the game's lane number isn't where the car is)
                float refA, refB;
                RouteLaneRefs(veh, xdata, myLaneF, along - myAlong, mySpeed, refA, refB);
                CVector oMin, oMax;
                GetEntityDimensions(other, oMin, oMax);
                const float dLanes = std::max({ std::min(refA, refB) - laneF, laneF - std::max(refA, refB), 0.0f });
                const float c = std::abs(CVector2D::Dot(other->GetForward().To2D(), dir));
                const float oHalfWidth = std::max(oMax.x, -oMin.x) * c + std::max(oMax.y, -oMin.y) * std::sqrt(std::max(1.0f - c * c, 0.0f));
                if (dLanes * LANE_WIDTH - myHalfWidth - oHalfWidth >= 0.5f) continue;
            }
            else if (std::abs(laneF - laneA) > 0.6f && std::abs(laneF - laneB) > 0.6f) continue;
            CVector2D vel = other->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
            if (CVector2D::Dot(other->GetForward().To2D(), dir) < -0.3f && vel.Magnitude() > 2.0f) continue; // coming the other way
            CVector otherMin, otherMax;
            GetEntityDimensions(other, otherMin, otherMax);
            float gap = along - myAlong - halfLength - otherMax.y;
            if (gap < -1.0f || gap >= bestGap) continue; // beside us, or not the closest
            bestGap = std::max(gap, 0.1f);
            best = other;
            bestSpeed = std::max(CVector2D::Dot(vel, dir), 0.0f);
        }
        if (!best) return;
        if (xdata.obstacle != OBSTACLE_NONE && xdata.gap <= bestGap + 0.5f) return; // the sensors already see something closer
        xdata.obstacle = OBSTACLE_VEHICLE;
        xdata.gap = bestGap;
        xdata.leaderSpeed = bestSpeed;
        xdata.leaderVeh = best;
        xdata.memObstacle = OBSTACLE_VEHICLE;
        xdata.memGap = bestGap;
        xdata.memLeaderSpeed = bestSpeed;
        xdata.memLeaderVeh = best;
        xdata.memTime = CTimer::m_snTimeInMilliseconds;
        pathLeaderCount++;
    }

    // Slow manoeuvres (turning at a junction, pulling out): where will we be in the next 1.2 s following the turn we're
    // making, and will another vehicle be there? The straight sensor line points out of the turn and missed a car
    // stopped just around the corner
    static void PredictConflict(CVehicle* veh, ExtendedData& xdata, float speed, float halfWidth) {
        if (speed < 1.0f || speed > 12.5f) return;
        const CVector pos = veh->GetPosition();
        CVector2D p = pos.To2D();
        CVector2D fwd = veh->GetForward().To2D();
        float heading = CGeneral::GetATanOfXY(fwd.x, fwd.y);
        const float yawRate = veh->m_vecTurnSpeed.z * GAME_SPEED_TO_MPS;
        const float myRadius = halfWidth + 0.3f;
        CVector2D mine[6];
        // 6 steps of 0.2 s, but at least ~1.5 m each: crawling round a corner 1.2 s is only a couple of metres, and the
        // car stopped just after the corner was hit before it was "in the future"
        const float step = std::min(std::max(0.2f, 1.5f / std::max(speed, 0.5f)), 1.0f);
        for (int i = 0; i < 6; i++) {
            heading += yawRate * step;
            p += CVector2D(std::cos(heading), std::sin(heading)) * (speed * step);
            mine[i] = p;
        }
        float bestTime = 1000.0f;
        CVehicle* best = nullptr;
        for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize; k++) {
            CVehicle* other = CPools::ms_pVehiclePool->GetAt(k);
            if (!other || other == veh || other == veh->m_pTrailer || other == veh->m_pTractor) continue;
            if (other == xdata.deadlockIgnore && CTimer::m_snTimeInMilliseconds < xdata.deadlockUntil) continue;
            CVector2D op = other->GetPosition().To2D();
            if ((op - pos.To2D()).Magnitude() > 25.0f || std::abs(other->GetPosition().z - pos.z) > 3.0f) continue;
            CVector omin, omax;
            GetEntityDimensions(other, omin, omax);
            // The other car as two circles along its length (front and rear half)
            CVector2D ofwd = other->GetForward().To2D();
            CVector2D ovel = other->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS;
            float oRadius = std::max(omax.x, -omin.x) + 0.2f;
            float oOffset = std::max(omax.y - oRadius, 0.0f);
            const bool otherStopped = ovel.Magnitude() < 1.0f;
            for (int i = 0; i < 6; i++) {
                CVector2D oc = op + ovel * (step * (i + 1));
                bool hit = false;
                for (float side : { -oOffset, 0.0f, oOffset }) hit |= (oc + ofwd * side - mine[i]).Magnitude() < myRadius + oRadius;
                if (hit) {
                    // Who goes first: the one closer to where the paths meet (it got there first). Both waiting for the
                    // other froze whole junctions; a tie is broken the same way by both, so one of them always goes
                    float myDist = (mine[i] - pos.To2D()).Magnitude();
                    float otherDist = (mine[i] - op).Magnitude();
                    bool iGoFirst = myDist < otherDist - 1.0f || (std::abs(myDist - otherDist) <= 1.0f && veh < other);
                    // A stopped vehicle in our way (the queue just around the corner we're turning) always stops us;
                    // who-goes-first is only between vehicles that are both moving
                    if (iGoFirst && !otherStopped) break;
                    if (step * (i + 1) < bestTime) { bestTime = step * (i + 1); best = other; }
                    break;
                }
            }
        }
        if (!best) return;
        float gap = std::max(speed * bestTime - 0.5f, 0.1f);
        if (xdata.obstacle != OBSTACLE_NONE && xdata.gap <= gap) return;
        xdata.obstacle = OBSTACLE_VEHICLE;
        xdata.gap = gap;
        xdata.leaderSpeed = std::max(CVector2D::Dot(best->m_vecMoveSpeed.To2D() * GAME_SPEED_TO_MPS, veh->GetForward().To2D()), 0.0f);
        xdata.leaderVeh = best;
        predictedConflictCount++;
    }

    static void UpdateBumps(CVehicle* vehicle, ExtendedData& xdata, const CVector& modelMin, const CVector& modelMax, bool isBike, float speed) {
        if (checkBumps != 1) return;
        xdata.framesDelayCountSearchBump += std::max(cfgSensorInterval, 1);
        if (xdata.framesDelayCountSearchBump < cfgSearchBumpFramesDelay) return;
        xdata.framesDelayCountSearchBump = 0;

        float dist = std::max(speed, 1.0f);
        CVector bumpSearchCoord = GetWorldCoordWithOffset(vehicle, { 0.0f, modelMax.y + (dist * cfgBumpSearchDistMult), 0.0f });
        float bumpSearchRadius = (isBike ? cfgBumpSearchRadius * 0.8f : cfgBumpSearchRadius) + std::abs(modelMin.y);
        xdata.bFoundBump = ThereIsObjectHere(bumpSearchCoord, bumpSearchRadius, cfgBumpModelStart, cfgBumpModelEnd);
    }

    static bool IsDrivenByMod(const ExtendedData& x) { return CTimer::m_snTimeInMilliseconds - x.lastProcessed < 500; }

    // A new road segment after a junction. The game keeps the lane NUMBER (CCarCtrl::PickNextNodeRandomly, 0x42E63B), so a
    // car coming from an on-ramp on the right in its lane 0 crossed the whole road to the leftmost lane, cutting across
    // the others. Instead: the lane it's really in
    static void OnNewSegment(CVehicle* veh, ExtendedData& xdata) {
        CAutoPilot& ap = veh->m_autoPilot;
        CPathNode* prev = GetNode(ap.field_8);
        CPathNode* curr = GetNode(ap.m_currentAddress);
        CPathNode* next = GetNode(ap.m_startingRouteNode);
        if (!prev || !curr || !next || curr->NumberAdjNodes <= 2) return; // plain road: the game's lane is right
        CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode);
        if (!link) return;
        int lanes = std::min(LanesToward(link, ap.m_startingRouteNode), 7);
        if (lanes <= 1) return;
        CVector2D d = (GetNodePos(next) - GetNodePos(curr)).To2D();
        CVector2D in = (GetNodePos(curr) - GetNodePos(prev)).To2D();
        float len = d.Magnitude();
        if (len < 0.5f || in.Magnitude() < 0.5f) return;
        d *= 1.0f / len;
        // The lane it's in (moving to another one is a lane change, with indicator and checks, see UpdateLanes).
        // Putting a car that turned right straight into the right lane cut across whoever was there
        const CVector2D r(d.y, -d.x);
        const CVector2D linkPos(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        float laneF = CVector2D::Dot(veh->GetPosition().To2D() - linkPos, r) / LANE_WIDTH - link->OneWayLaneOffset();
        int lane = std::clamp(static_cast<int>(std::floor(laneF + 0.5f)), 0, lanes - 1);
        float turn = WrapAngle(CGeneral::GetATanOfXY(d.x, d.y) - CGeneral::GetATanOfXY(in.x, in.y)); // > 0 = left
        // Turning: the position across the new road is how far into the junction the car is, not its lane (two cars turning
        // right side by side were both put in the same lane and steered into each other). Lanes keep their order instead:
        // turning right counted from the right (rightmost -> rightmost), turning left from the left
        CCarPathLink* inLink = GetLinkBetween(ap.field_8, prev, ap.m_currentAddress);
        int inLanes = inLink ? LanesToward(inLink, ap.m_currentAddress) : 0;
        if (std::abs(turn) > 0.6f) {
            if (inLanes > 0) {
                int oldLane = std::clamp(static_cast<int>(ap.m_nCurrentLane), 0, inLanes - 1);
                lane = std::clamp(turn < 0.0f ? lanes - inLanes + oldLane : oldLane, 0, lanes - 1);
            }
        }
        // Going on (freeway forks and ramps: 7-22 degrees): the car isn't lined up with the new link yet, and seen from its
        // line it was 10-18 m "to the left" -> always lane 0, a lane change for nothing (9 of the 10 the road scan found).
        // Same number of lanes: same lane. Otherwise the lane it's in on the link it's lined up with, carried over to the new
        // one where both meet (at the junction node)
        else if (inLink && inLanes > 0) {
            if (inLanes == lanes) lane = std::clamp(static_cast<int>(ap.m_nCurrentLane), 0, lanes - 1);
            else {
                CVector2D din = in * (1.0f / in.Magnitude());
                const CVector2D rin(din.y, -din.x);
                const CVector2D inPos(inLink->m_vecPosn.x / 8.0f, inLink->m_vecPosn.y / 8.0f);
                const CVector2D node = GetNodePos(curr).To2D();
                float laneIn = CVector2D::Dot(veh->GetPosition().To2D() - inPos, rin) / LANE_WIDTH - inLink->OneWayLaneOffset();
                CVector2D lane0In = inPos + din * CVector2D::Dot(node - inPos, din) + rin * (inLink->OneWayLaneOffset() * LANE_WIDTH);
                CVector2D lane0Out = linkPos + d * CVector2D::Dot(node - linkPos, d) + r * (link->OneWayLaneOffset() * LANE_WIDTH);
                float laneOut = laneIn + CVector2D::Dot(lane0In - lane0Out, r) / LANE_WIDTH;
                lane = std::clamp(static_cast<int>(std::floor(laneOut + 0.5f)), 0, lanes - 1);
            }
        }
        if (lane != ap.m_nNextLane) {
            ap.m_nNextLane = static_cast<char>(lane);
            junctionLaneCount++;
        }
        // Going on along the same road (freeway ramps join and leave at junction nodes all the time): an overtake or a lane
        // change in progress goes on. After a turn, whatever it was signalling/overtaking for was on the old road
        if (std::abs(turn) < 0.6f) return;
        if (xdata.laneState == LANE_CHANGING) ap.m_nCurrentLane = static_cast<char>(std::clamp(xdata.changeTarget, 0, 7));
        if (xdata.laneState == LANE_OVERTAKING || (xdata.laneState == LANE_CHANGING && xdata.changeAfter == LANE_OVERTAKING)) overtakeEndTurn++;
        xdata.laneState = LANE_KEEP;
        xdata.pendingLane = -1;
        xdata.returnLane = -1;
        xdata.overtakeTarget = nullptr;
    }

    // Side sensors: three lines from the side of the vehicle (front corner forward, middle, rear corner backwards), one
    // lane wide towards 'side'. A vehicle there = that lane isn't free beside us
    // 'passing': the vehicle being overtaken, not counted while it's still ahead (the diagonal front ray crossed its rear
    // corner when pulling out from close behind it: most overtakes were given up as "someone beside")
    static bool SideClear(CVehicle* veh, ExtendedData& xdata, int side, float speed, float lanes = 0.9f, CVehicle* passing = nullptr) {
        CVector mn, mx;
        GetEntityDimensions(veh, mn, mx);
        const float x0 = (side > 0 ? mx.x : mn.x) - side * 0.4f; // from inside the body: something already touching counts
        // 'lanes' wide: during a lane change only what's left to the target lane (a full lane from halfway across reached
        // into the lane beyond it, and cars there aborted most overtakes)
        const float reach = side * (LANE_WIDTH * lanes + 0.4f);
        const float z = (mn.z + mx.z) * 0.5f;
        const float yFrom[3] = { mx.y * 0.9f, 0.0f, mn.y * 0.9f };
        // Backwards far enough for someone fast coming up behind (a slow car only looked ~6 m back)
        const float yTo[3] = { mx.y + std::min(speed * 0.6f, 15.0f), 0.0f, mn.y - std::clamp(speed * 0.8f, 15.0f, 25.0f) };
        bool clear = true;
        CWorld::pIgnoreEntity = veh;
        for (int i = 0; i < 3; i++) {
            CVector a = GetWorldCoordWithOffset(veh, { x0, yFrom[i], z });
            CVector b = GetWorldCoordWithOffset(veh, { x0 + reach, yTo[i], z });
            CColPoint colPoint;
            CEntity* entity = nullptr;
            // Vehicles only: that the lane exists comes from the road data, and a barrier beside the lane (the diagonal lines
            // reach it in curves) isn't someone in it
            bool hit = CWorld::ProcessLineOfSight(a, b, colPoint, entity, false, true, false, false, false, false, false, false);
            if (hit && entity == veh->m_pTrailer) hit = false;
            if (hit && passing && entity == passing &&
                CVector2D::Dot((passing->GetPosition() - veh->GetPosition()).To2D(), veh->GetForward().To2D()) > mx.y) hit = false;
            clear &= !hit;
            xdata.sideRayA[i] = a;
            xdata.sideRayB[i] = b;
            xdata.sideRayColor[i] = hit ? CRGBA(255, 0, 0, 255) : CRGBA(0, 255, 255, 255);
        }
        CWorld::pIgnoreEntity = nullptr;
        xdata.numSideRays = 3;
        xdata.sideRayTime = CTimer::m_snTimeInMilliseconds;
        // Every vehicle's body in the strip we move into, from the vehicle list: a car between two of the rays (a short one
        // level with our doors, the nose of one just behind) wasn't seen, and side contacts in lane changes were the
        // second most common collision. The strip follows the curve we're on
        if (cfgListLaneChange) {
            const float halfWidth = std::max(mx.x, -mn.x);
            const float stripIn = halfWidth - 0.4f, stripOut = halfWidth + LANE_WIDTH * lanes + 0.4f;
            const float lonFrom = mn.y - std::clamp(speed * 0.8f, 15.0f, 25.0f), lonTo = mx.y + std::min(speed * 0.6f, 15.0f);
            const CVector2D f = veh->GetForward().To2D(), rgt = veh->GetRight().To2D();
            const float curv = speed > 3.0f ? -xdata.filtYawRate / speed : 0.0f; // > 0: curving right
            bool listClear = true;
            for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && listClear; k++) {
                CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                if (!o || o == veh || o == veh->m_pTrailer || o == veh->m_pTractor) continue;
                if (std::abs(o->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
                const CVector2D rel = (o->GetPosition() - veh->GetPosition()).To2D();
                if (rel.MagnitudeSqr() > 40.0f * 40.0f) continue;
                const float lon = CVector2D::Dot(rel, f);
                const float lat = (CVector2D::Dot(rel, rgt) - 0.5f * curv * lon * lon) * side; // > 0: on the side we go to
                if (passing && o == passing && lon > mx.y) continue;
                CVector omn, omx;
                GetEntityDimensions(o, omn, omx);
                const float c = std::abs(CVector2D::Dot(o->GetForward().To2D(), f)), sn = std::sqrt(std::max(1.0f - c * c, 0.0f));
                const float ohw = std::max(omx.x, -omn.x), ohl = std::max(omx.y, -omn.y);
                const float halfAcross = ohw * c + ohl * sn, halfAlong = ohl * c + ohw * sn;
                // Level with us anything reaching our side counts; ahead or behind it must stick out 0.8 m past our side (the
                // car in front of us in our own lane isn't in the way)
                const bool level = lon + halfAlong > mn.y && lon - halfAlong < mx.y;
                const float inner = level ? stripIn : halfWidth + 0.8f;
                if (lat + halfAcross > inner && lat - halfAcross < stripOut && lon + halfAlong > lonFrom && lon - halfAlong < lonTo)
                    listClear = false;
            }
            if (clear && !listClear) sideListOnlyCount++;
            clear &= listClear;
        }
        return clear;
    }

    // Bikes weave through traffic with the game's logic, which doesn't look sideways: one cut diagonally across a lane
    // into a car beside it. Drifting towards a side with a vehicle there: held parallel to the road (FollowPathHook)
    static void UpdateBikeWeaving(CVehicle* veh, ExtendedData& xdata, float speed) {
        if (speed < 5.0f || xdata.pathCount < 3) return;
        CVector2D d = (xdata.path[2] - xdata.path[1]).To2D();
        float len = d.Magnitude();
        if (len < 0.5f) return;
        d *= 1.0f / len;
        float drift = CVector2D::Dot(veh->GetForward().To2D(), CVector2D(d.y, -d.x)); // > 0: towards the right
        if (std::abs(drift) < 0.06f) return;
        if (!SideClear(veh, xdata, drift > 0.0f ? 1 : -1, speed, 0.5f)) {
            xdata.bikeRoadDir = d;
            xdata.bikeHoldUntil = CTimer::m_snTimeInMilliseconds + 300;
            bikeHoldCount++;
        }
    }

    static void SetIndicator(ExtendedData& xdata, int side, unsigned int ms) {
        if (!cfgTurnSignals || side == 0) return;
        xdata.indicator = side;
        xdata.indicatorUntil = std::max(xdata.indicatorUntil, CTimer::m_snTimeInMilliseconds + ms);
    }

    // Lane changes of the mod. The game AI no longer changes lanes at random (see LaneDiscipline): a driver changes lanes
    // only for a reason, in this order:
    //  1. to be in the lane its route needs: right lane before an exit/right turn, left lane before a left turn
    //     (LanePrepareTime s before the junction);
    //  2. to overtake a vehicle clearly slower than it wants to go (OvertakeSpeedRatio of the profile);
    //  3. back to the right after overtaking, or when the right lane is free (KeepRight profiles); to the fast lane when
    //     it's free (profiles that prefer it).
    // Only on roads with 2+ lanes in OUR direction (never through oncoming traffic), into a lane that's clear ahead and
    // behind (also of faster vehicles coming from behind and of vehicles moving into it). Overtaking and keeping right
    // only away from junctions, lights and corners, and at least LaneChangeInterval s apart.
    // Communication: before changing the driver turns the indicator on and waits (0.5-1.5 s, by aggression); it changes
    // only if the lane is still clear. Cooperative drivers (aggression < 0.65) behind it in that lane see the indicator
    // and back off to make room, and a driver that sees the one behind making room accepts a smaller gap.
    // The lane change itself is the game's: m_nNextLane, which the AI reaches by the end of the link
    static void UpdateLanes(CVehicle* veh, ExtendedData& xdata, float halfLength, float speed, float desired, bool laneChangesDisabled) {
        CAutoPilot& ap = veh->m_autoPilot;
        const DriverProfile& prof = profiles[xdata.profile];
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        const float aggr = xdata.aggression;
        xdata.trafficAround = false;
        xdata.lanesHere = 0;
        CVehicle* oldYield = xdata.yieldTo;
        xdata.yieldTo = nullptr;
        xdata.yieldGap = 1000.0f;
        auto stopLaneChanges = [&]() {
            if (xdata.laneState == LANE_OVERTAKING) { overtakeAbortCount++; overtakeAbortWhy[0]++; }
            xdata.laneState = LANE_KEEP;
            xdata.pendingLane = -1;
            xdata.returnLane = -1;
            xdata.overtakeTarget = nullptr;
        };

        CPathNode* curr = GetNode(ap.m_currentAddress);
        CPathNode* next = GetNode(ap.m_startingRouteNode);
        if (!curr || !next) return;
        CCarPathLink* link = GetLinkBetween(ap.m_currentAddress, curr, ap.m_startingRouteNode); // link of m_nNextLane
        if (!link) return;
        int lanes = std::min(LanesToward(link, ap.m_startingRouteNode), 7);
        CVector2D d = (GetNodePos(next) - GetNodePos(curr)).To2D();
        float len = d.Magnitude();
        if (lanes <= 0 || len < 0.5f) return;
        d *= 1.0f / len;
        // The game lays its lanes along the link's own direction, not the line between the nodes: on a road that curves
        // between them the two differ, and lanes measured along the nodes were metres off (on Grove -> Bayside the car read
        // -10 m across a link at its start; the lane sync then moved it out of its lane: a forced lane change)
        {
            CVector2D ld(link->m_nDirX / 100.0f, link->m_nDirY / 100.0f);
            float ll = ld.Magnitude();
            if (ll > 0.5f) {
                ld *= 1.0f / ll;
                d = CVector2D::Dot(ld, d) < 0.0f ? ld * -1.0f : ld;
            }
        }
        const CVector2D r(d.y, -d.x);
        const CVector2D linkPos(link->m_vecPosn.x / 8.0f, link->m_vecPosn.y / 8.0f);
        const float ow = link->OneWayLaneOffset();
        const CVector2D pos = veh->GetPosition().To2D();
        // Across the road is only a lane near the link's point: away from it the game's path curves towards the next link
        const bool nearLinkPoint = std::abs(CVector2D::Dot(pos - linkPos, d)) < 10.0f;
        // The game's lane number and where the car really is disagree (the number is carried over from a road with other
        // lanes, a lane that ended...): the game steered straight across to "its" lane, into whoever was there. The lane
        // it's in is its lane; going somewhere else is a lane change (indicator, side check, board)
        // Not in or just out of a junction, nor while still turning: there the position across the road isn't a lane (a car
        // swinging wide round a right turn was given the lane of the one turning beside it)
        const bool afterJunction = curr->NumberAdjNodes > 2 && (GetNodePos(curr).To2D() - veh->GetPosition().To2D()).Magnitude() < 30.0f;
        const bool beforeJunction = next->NumberAdjNodes > 2 && (GetNodePos(next).To2D() - veh->GetPosition().To2D()).Magnitude() < 15.0f;
        // Only the number carried over onto a new segment (in its first 2 s), held for 0.6 s, and with nobody beside us in
        // the lane we're in: anywhere else a mismatch is the game's avoidance weaving towards the next lane, and making
        // that the car's lane sent it on into whoever was there
        bool mismatch = false;
        if (xdata.laneState != LANE_CHANGING && xdata.limiter != LIMIT_BYPASS && xdata.lineBlend <= 0.0f &&
            !afterJunction && !beforeJunction && std::abs(xdata.filtYawRate) < 0.1f && nearLinkPoint &&
            CTimer::m_snTimeInMilliseconds - xdata.newLinkTime < 4000) {
            float laneNow = CVector2D::Dot(pos - linkPos, r) / LANE_WIDTH - ow;
            int physical = static_cast<int>(std::floor(laneNow + 0.5f));
            if (physical >= 0 && physical < lanes && std::abs(laneNow - veh->m_autoPilot.m_nNextLane) > 0.7f) {
                mismatch = true;
                if (!xdata.laneMismatchSince) xdata.laneMismatchSince = CTimer::m_snTimeInMilliseconds;
                bool someoneBeside = false;
                for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize && !someoneBeside; k++) {
                    CVehicle* other = CPools::ms_pVehiclePool->GetAt(k);
                    if (!other || other == veh || std::abs(other->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
                    CVector2D op = other->GetPosition().To2D();
                    float lon = CVector2D::Dot(op - pos, d);
                    int lane = static_cast<int>(std::floor(CVector2D::Dot(op - linkPos, r) / LANE_WIDTH - ow + 0.5f));
                    someoneBeside = lane == physical && std::abs(lon) < halfLength * 2.0f + 6.0f;
                }
                if (!someoneBeside && CTimer::m_snTimeInMilliseconds - xdata.laneMismatchSince > 600) {
                    veh->m_autoPilot.m_nCurrentLane = veh->m_autoPilot.m_nNextLane = static_cast<char>(physical);
                    laneSyncCount++;
                    mismatch = false;
                }
            }
        }
        if (!mismatch) xdata.laneMismatchSince = 0;
        const int myLane = std::clamp(static_cast<int>(ap.m_nNextLane), 0, lanes - 1);
        const UInt16 myLink = *reinterpret_cast<const UInt16*>(&ap.m_nNextPathNodeInfo);
        xdata.lanesHere = lanes;
        const bool cooperative = cfgYieldToSignals && aggr < 0.65f;
        const bool zipper = xdata.dropLanes > 0 && xdata.dropDist < std::max(60.0f, speed * 4.0f);
        bool zipperYield = false;

        // What's in each of our lanes: closest vehicle ahead and behind
        struct LaneInfo {
            float frontGap = 1e9f, frontSpeed = 0.0f, backGap = 1e9f, backSpeed = 0.0f;
            CVehicle* frontVeh = nullptr;
            CVehicle* backVeh = nullptr;
            bool overtakerBehind = false; // someone behind us is overtaking into this lane (or about to): it goes first
        } laneInfo[7];
        auto addToLane = [&](int lane, float lon, float bodies, float otherSpeed, CVehicle* other) {
            LaneInfo& info = laneInfo[lane];
            if (lon >= 0.0f) {
                float gap = std::max(lon - bodies, 0.0f);
                if (gap < info.frontGap) { info.frontGap = gap; info.frontSpeed = otherSpeed; info.frontVeh = other; }
            }
            else {
                float gap = std::max(-lon - bodies, 0.0f);
                if (gap < info.backGap) { info.backGap = gap; info.backSpeed = otherSpeed; info.backVeh = other; }
            }
        };
        for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize; k++) {
            CVehicle* other = CPools::ms_pVehiclePool->GetAt(k);
            if (!other || other == veh || other == veh->m_pTrailer || other == veh->m_pTractor) continue;
            if (std::abs(other->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
            CVector2D otherPos = other->GetPosition().To2D();
            float lon = CVector2D::Dot(otherPos - pos, d);
            // Ahead 120 m; behind up to 200 m (someone at 165 km/h is 120 m away 2.6 s before it's on us)
            if (lon > 120.0f || lon < -200.0f) continue;
            float lat = CVector2D::Dot(otherPos - linkPos, r);
            float laneF = lat / LANE_WIDTH - ow;
            int lane = static_cast<int>(std::floor(laneF + 0.5f));
            if (lane < 0 || lane >= lanes) continue; // not in one of our lanes

            CVector otherMin, otherMax;
            GetEntityDimensions(other, otherMin, otherMax);
            float bodies = halfLength + otherMax.y;
            float otherSpeed = CVector2D::Dot(other->m_vecMoveSpeed.To2D(), d) * GAME_SPEED_TO_MPS;
            addToLane(lane, lon, bodies, otherSpeed, other);
            // Straddling two lanes (changing lanes, swung wide, crashed at an angle): in both, if more than 0.8 m of it is
            // in the other one. Counted only in the lane of its centre, the other lane looked free
            if (cfgListLaneChange) {
                const float c = std::abs(CVector2D::Dot(other->GetForward().To2D(), d)), sn = std::sqrt(std::max(1.0f - c * c, 0.0f));
                const float halfAcross = (std::max(otherMax.x, -otherMin.x) * c + std::max(otherMax.y, -otherMin.y) * sn) / LANE_WIDTH;
                const int lo = static_cast<int>(std::floor(laneF - halfAcross + 0.15f + 0.5f));
                const int hi = static_cast<int>(std::floor(laneF + halfAcross - 0.15f + 0.5f));
                for (int l = std::max(lo, 0); l <= std::min(hi, lanes - 1); l++) {
                    if (l == lane) continue;
                    addToLane(l, lon, bodies, otherSpeed, other);
                    straddleCount++;
                }
            }
            if (lane != myLane && std::abs(lon) < bodies + 8.0f) xdata.trafficAround = true; // beside us

            bool sameLink = other->m_pDriver && *reinterpret_cast<const UInt16*>(&other->m_autoPilot.m_nNextPathNodeInfo) == myLink;
            if (!sameLink) continue;
            // Moving into another lane of the same link: it's in that one too
            const ExtendedData& ox = vehExData.Get(other);
            bool oxChanging = IsDrivenByMod(ox) && ox.laneState == LANE_CHANGING;
            int target = oxChanging ? ox.changeTarget : other->m_autoPilot.m_nNextLane;
            if (target != lane && target >= 0 && target < lanes) addToLane(target, lon, bodies, otherSpeed, other);
            // Signalling into our lane, ahead of us: make room for it
            bool signalsIntoMine = IsDrivenByMod(ox) && ox.pendingLane == myLane &&
                (ox.laneState == LANE_SIGNAL_OVERTAKE || ox.laneState == LANE_SIGNAL_MOVE);
            bool movingIntoMine = lane != myLane && target == myLane;
            // An overtake behind us into some lane (signalling, moving over, or already passing in it)
            if (IsDrivenByMod(ox) && lon < 0.0f && lon > -80.0f) {
                int overtakeLane = -1;
                if (ox.laneState == LANE_SIGNAL_OVERTAKE) overtakeLane = ox.pendingLane;
                else if (ox.laneState == LANE_CHANGING && ox.changeAfter == LANE_OVERTAKING) overtakeLane = ox.changeTarget;
                else if (ox.laneState == LANE_OVERTAKING) overtakeLane = lane;
                if (overtakeLane >= 0 && overtakeLane < lanes) laneInfo[overtakeLane].overtakerBehind = true;
            }
            // Lane ending ahead: zipper. Whoever is ahead (level or in front) in the lane next to ours goes first, the other
            // one lets it in. Everyone, at any speed (side by side at the end of the lane, the game put both in one lane)
            if (zipper && std::abs(lane - myLane) == 1 && (lane >= xdata.dropLanes || myLane >= xdata.dropLanes) &&
                (lon > halfLength * 0.3f || (lon > -halfLength * 0.3f && other < veh)) && lon < 40.0f) // level: one of them
            {
                float gap = std::max(lon - bodies, 0.1f);
                if (gap < xdata.yieldGap) {
                    xdata.yieldTo = other;
                    xdata.yieldGap = gap;
                    xdata.yieldSpeed = std::max(otherSpeed, 0.0f);
                    zipperYield = true;
                }
            }
            if (cooperative && lane != myLane && (signalsIntoMine || movingIntoMine) && lon > -2.0f && lon < 60.0f) {
                float gap = std::max(lon - bodies, 0.1f);
                if (gap < xdata.yieldGap) {
                    xdata.yieldTo = other;
                    xdata.yieldGap = gap;
                    xdata.yieldSpeed = std::max(otherSpeed, 0.0f);
                }
            }
        }
        if (laneInfo[myLane].frontGap < std::max(25.0f, speed * 2.0f)) xdata.trafficAround = true;
        if (xdata.yieldTo) {
            if (xdata.yieldTo != oldYield) { yieldCount++; if (zipperYield) zipperYieldCount++; }
            xdata.yieldTime = now;
        }

        // Asking for the way: a faster driver behind in our lane, held up by us. We move over for it if it wants to go
        // clearly faster than we do (PassRequestMinDiff, 20 km/h: who wants 200 stays ahead of who wants 180). Only in
        // the left (overtaking) lane: in the others it can overtake by the left. It asks flashing the high beams
        bool passRequested = false;
        const float passDiff = cfgPassRequestMinDiff / MPS_TO_KMH;
        // Moving in the left lane of a road with 2+ lanes, away from junctions: not in queues at lights
        const bool passContext = lanes >= 2 && myLane == 0 && speed > 12.0f && !(next->NumberAdjNodes > 2 &&
            (GetNodePos(next).To2D() - pos).Magnitude() < 60.0f) && !(xdata.lightColor != LIGHT_NONE && xdata.lightDist < 100.0f);
        if (passContext) {
            const LaneInfo& mineInfo = laneInfo[myLane];
            if (mineInfo.backVeh && mineInfo.backGap < std::max(25.0f, speed * 1.5f)) {
                const ExtendedData& bx = vehExData.Get(mineInfo.backVeh);
                if (IsDrivenByMod(bx) && bx.desiredSpeed >= xdata.desiredSpeed + passDiff && bx.desiredSpeed > speed + 1.5f &&
                    bx.leaderVeh == veh) {
                    passRequested = true;
                    xdata.passRequester = mineInfo.backVeh;
                }
            }
            const LaneInfo& ahead = laneInfo[myLane];
            if (ahead.frontVeh && ahead.frontGap < std::max(25.0f, speed * 1.5f) && xdata.leaderVeh == ahead.frontVeh) {
                const ExtendedData& fx = vehExData.Get(ahead.frontVeh);
                if (IsDrivenByMod(fx) && xdata.desiredSpeed >= fx.desiredSpeed + passDiff && xdata.desiredSpeed > ahead.frontSpeed + 1.5f) {
                    if (now - xdata.lastPassRequest > 4000) { passRequestCount++; StartPassMeasure(veh, false); }
                    xdata.lastPassRequest = now;
                    if (xdata.laneState == LANE_KEEP) SetIndicator(xdata, -1, 400);
                }
            }
        }

        // Time stuck behind a slower vehicle: one glimpse of it isn't a reason to overtake
        const LaneInfo& mine = laneInfo[myLane];
        bool blocked = prof.overtakeRatio > 0.0f && mine.frontVeh && mine.frontGap < std::max(30.0f, speed * 3.0f) &&
            mine.frontSpeed < desired * prof.overtakeRatio && mine.frontSpeed > 1.5f;
        float tick = std::min((now - xdata.lastLaneTick) / 1000.0f, 0.5f);
        xdata.lastLaneTick = now;
        xdata.blockedTime = blocked ? xdata.blockedTime + tick : 0.0f;
        // About to overtake: right up behind it (shorter following gap, see the IDM) so it pulls out with momentum
        if (blocked && lanes >= 2 && !laneChangesDisabled && cfgOvertaking) xdata.overtakePrepUntil = now + 600;
        const float myLaneF = CVector2D::Dot(pos - linkPos, r) / LANE_WIDTH - ow; // where it really is, in lanes

        if (passRequested && xdata.laneState != LANE_KEEP) CountPassRefusal(xdata, 5); // signalling, overtaking, moving over
        else if (passRequested && laneChangesDisabled) CountPassRefusal(xdata, 7);
        if (laneChangesDisabled || lanes < 2 || !cfgOvertaking) { stopLaneChanges(); return; }
        if (xdata.returnLane >= lanes) xdata.returnLane = -1;
        if (xdata.pendingLane >= lanes) { xdata.pendingLane = -1; xdata.laneState = LANE_KEEP; }

        // Never right before a junction, a traffic light or the braking zone of a corner
        float distToNext = (GetNodePos(next).To2D() - pos).Magnitude();
        bool nearJunction = next->NumberAdjNodes > 2 && distToNext < 40.0f;
        bool zoneOk = !nearJunction &&
            !(xdata.lightColor != LIGHT_NONE && xdata.lightDist < 80.0f) &&
            !(xdata.curveSpeed < speed * 1.15f && xdata.curveDist < 100.0f) &&
            xdata.crossSpeed >= 999.0f;

        // Lane the route needs soon (the turn/exit is within LanePrepareTime s)
        float prepareDist = std::max(speed * cfgLanePrepareTime, 80.0f);
        int requiredLane = -1;
        if (cfgDestinations && xdata.requiredSide != 0 && xdata.requiredDist < prepareDist && xdata.requiredDist > 20.0f) {
            requiredLane = xdata.requiredSide > 0 ? lanes - 1 : 0;
        }
        if (xdata.dropLanes > 0 && xdata.dropDist < prepareDist && xdata.dropDist > 5.0f) {
            int maxLane = xdata.dropLanes - 1;
            if (requiredLane > maxLane || (requiredLane < 0 && myLane > maxLane)) requiredLane = maxLane;
        }

        auto laneSafe = [&](int lane) {
            const LaneInfo& info = laneInfo[lane];
            float frontNeed = std::max(10.0f, speed * prof.timeGap * 2.4f); // x2: the following gap was halved
            bool frontOk = info.frontGap > frontNeed || (info.frontSpeed > speed + 2.0f && info.frontGap > frontNeed * 0.6f);
            // The one behind is making room for us (it saw the indicator): a smaller gap is enough
            bool backYields = false;
            if (info.backVeh) {
                const ExtendedData& bx = vehExData.Get(info.backVeh);
                backYields = IsDrivenByMod(bx) && bx.yieldTo == veh && now - bx.yieldTime < 1000;
            }
            float backNeed = backYields ? std::max(4.0f, speed * 0.25f) : std::max(8.0f, speed * 0.4f);
            bool backOk = info.backGap > backNeed;
            // The one behind speeds up to what it wants (a slow car moving right in front of one at 70 that went on to 100)
            float backSpeed = info.backSpeed;
            if (info.backVeh && !backYields) {
                const ExtendedData& bx = vehExData.Get(info.backVeh);
                if (IsDrivenByMod(bx)) backSpeed = std::max(backSpeed, std::min(bx.desiredSpeed, backSpeed + 8.0f));
            }
            float closing = backSpeed - speed;
            if (backOk && closing > 0.0f && !backYields) backOk = info.backGap / closing > cfgOvertakeRearTime * Lerp(1.3f, 0.7f, aggr);
            // MOBIL's safety criterion: the braking we'd force on the one behind (to get down to our speed before reaching
            // us, keeping 2 m), at most LaneChangeMaxBackDecel (more for aggressive drivers)
            if (cfgListLaneChange && backOk && info.backVeh && closing > 0.0f) {
                const float needDecel = closing * closing / (2.0f * std::max(info.backGap - 2.0f, 0.5f));
                if (needDecel > cfgLaneChangeMaxBackDecel * Lerp(0.8f, 1.4f, aggr)) {
                    backOk = false;
                    backDecelRefusedCount++;
                }
            }
            return frontOk && backOk;
        };
        // Overtake planned with what the cars tell each other (positions, speeds, the speed each one wants): how long the
        // whole pass takes, and where everyone in that lane will be meanwhile (the ones behind speed up to what they want).
        // Only when the whole manoeuvre fits (and before the route's turn) it goes, without the fixed gap rules
        auto overtakeClear = [&](int lane) {
            const LaneInfo& m = laneInfo[myLane];
            if (!m.frontVeh) return false;
            CVector tmn, tmx;
            GetEntityDimensions(m.frontVeh, tmn, tmx);
            const float vTarget = std::max(m.frontSpeed, 0.0f);
            const float vPass = std::max(std::min(GetVehicleTopSpeed(veh), std::max(desired, vTarget + 6.0f)), speed);
            if (vPass < vTarget + 2.0f) return false;
            const float passAccel = 3.0f;
            // Distance to gain on it: the gap, both bodies, and room to come back in ahead of it
            const float toGain = m.frontGap + halfLength * 2.0f + (tmx.y - tmn.y) + std::max(8.0f, vTarget * 0.8f);
            // Time: accelerating to vPass, then at vPass
            float T = 0.0f, gained = 0.0f, v = speed;
            while (gained < toGain && T < 20.0f) {
                v = std::min(v + passAccel * 0.25f, vPass);
                gained += (v - vTarget) * 0.25f;
                T += 0.25f;
            }
            if (T >= 20.0f) return false;
            T += xdata.changeDuration * 0.5f;
            // The route's turn/exit isn't before the end of it
            float covered = speed * T + 0.5f * passAccel * T * T;
            if (xdata.requiredSide > 0 && xdata.requiredDist < covered + 60.0f) return false;
            // Everyone in that lane over that time
            for (int k = 0; k < CPools::ms_pVehiclePool->m_nSize; k++) {
                CVehicle* o = CPools::ms_pVehiclePool->GetAt(k);
                if (!o || o == veh || o == m.frontVeh || std::abs(o->GetPosition().z - veh->GetPosition().z) > 4.0f) continue;
                CVector2D op = o->GetPosition().To2D();
                float lon0 = CVector2D::Dot(op - pos, d);
                if (lon0 < -250.0f || lon0 > 300.0f) continue;
                int oLane = static_cast<int>(std::floor(CVector2D::Dot(op - linkPos, r) / LANE_WIDTH - ow + 0.5f));
                if (oLane != lane) continue;
                CVector omn, omx;
                GetEntityDimensions(o, omn, omx);
                float vo = CVector2D::Dot(o->m_vecMoveSpeed.To2D(), d) * GAME_SPEED_TO_MPS;
                const ExtendedData& ox = vehExData.Get(o);
                // Behind us: it may speed up to what it wants; ahead: it may slow down (keeps its speed, at best)
                float voMax = lon0 < 0.0f && IsDrivenByMod(ox) ? std::max(vo, ox.desiredSpeed) : vo;
                float bodies = halfLength + omx.y + 2.0f;
                float vMe = speed, lonMe = 0.0f, lonO = lon0, vO = vo;
                for (float t = 0.0f; t <= T; t += 0.25f) {
                    vMe = std::min(vMe + passAccel * 0.25f, vPass);
                    lonMe += vMe * 0.25f;
                    vO = lon0 < 0.0f ? std::min(vO + 2.5f * 0.25f, voMax) : vO;
                    lonO += vO * 0.25f;
                    float gapAhead = lonO - lonMe, rel = vMe - vO;
                    // Ahead of us in that lane: room to brake to its speed; behind: it must not reach us
                    if (gapAhead > 0.0f && gapAhead < bodies + std::max(0.0f, rel) * 1.0f + 4.0f) return false;
                    if (gapAhead <= 0.0f && -gapAhead < bodies + std::max(0.0f, -rel) * 1.2f + 3.0f) return false;
                }
            }
            return true;
        };
        // Moving over to the right to let a faster one by: room to slot in, someone behind in that lane not much faster
        auto yieldSafe = [&](int lane) {
            const LaneInfo& info = laneInfo[lane];
            bool frontOk = info.frontGap > std::max(6.0f, speed * 0.5f) || (info.frontSpeed > speed - 2.0f && info.frontGap > 4.0f);
            float closing = info.backSpeed - speed;
            bool backOk = info.backGap > std::max(5.0f, speed * 0.25f) && (closing <= 0.0f || info.backGap / closing > 2.0f);
            return frontOk && backOk;
        };
        // Overtake: the vehicle ahead is clearly slower than we want to go (and moving: queues at lights/jams aren't
        // overtaken) and we've been behind it for a while
        // Decided quickly (it waited 5 s behind a slow car before): 0.8-2.5 s by aggression
        const bool wantsToOvertake = blocked && xdata.blockedTime >= Lerp(1.5f, 0.4f, aggr);
        // A lane change takes changeDuration s: not if the next junction comes before it's done (except for the route)
        // The smoothstep's peak lateral speed is 1.5 x lane / duration and its peak sideways acceleration 6 x lane /
        // duration^2: from the driver (2.6 - 3.8 m/s, 0.36 - 0.49 g) with the path at most 9 degrees off the road (tan
        // 0.158 of the speed). 2.6 - 3.2 s (it was up to 3.5 s at a 7 degree angle: too slow)
        const float latSpeed = std::max(std::min(Lerp(2.6f, 3.8f, aggr), speed * 0.158f), 0.8f);
        const float latAccel = Lerp(3.5f, 4.8f, aggr);
        const float changeDuration = std::clamp(std::max(1.5f * LANE_WIDTH / latSpeed, std::sqrt(6.0f * LANE_WIDTH / latAccel)), 2.4f, 3.2f);
        // Overtakes: out of the slipstream quickly and decisively, 1.8-2.6 s (1.3 s cut into a car beside it in a freeway
        // curve before the side check could see it)
        const float overtakeLat = std::max(std::min(Lerp(3.1f, 4.5f, aggr), speed * 0.16f), 1.2f);
        const float overtakeDuration = std::clamp(1.5f * LANE_WIDTH / overtakeLat, 1.8f, 2.6f);
        auto durationFor = [&](unsigned char action) { return action == 1 ? overtakeDuration : changeDuration; };
        const bool roomToChange = xdata.requiredDist > speed * changeDuration + 40.0f;
        auto betterThanMine = [&](int lane) {
            return laneInfo[lane].frontGap > mine.frontGap + 15.0f || laneInfo[lane].frontSpeed > mine.frontSpeed + 3.0f;
        };
        // Priority on the board. The route's lane first (missing the exit is worse than a slower lap), then the overtakes:
        // the more it's held up (speed it wants minus the speed of the one ahead), the longer it's been waiting and the
        // more aggressive, the higher. Moving back to the right last
        auto priorityOf = [&](unsigned char action) {
            float pr = 0.0f;
            if (action == 4) pr = 40.0f;                                            // route
            else if (action == 1) pr = 10.0f + std::max(desired - mine.frontSpeed, 0.0f) * MPS_TO_KMH * 0.25f +
                std::min(xdata.blockedTime, 10.0f) + aggr * 5.0f;                  // overtake
            else if (action == 5) pr = 20.0f;                                       // making way for a faster car
            else pr = 2.0f;                                                         // keep right, fast lane
            return pr;
        };
        // Ask the board for the road this lane change needs; signal only if it's granted
        auto signal = [&](eLaneState state, int lane, unsigned char action) {
            // Told no: asks again in a second (it asked on every sensor tick: thousands of "denied" for a hundred waits)
            if (cfgLaneBoard && now - xdata.lastBoardDenied < 1000) return false;
            if (cfgLaneBoard) {
                float lonSelf = CVector2D::Dot(pos - linkPos, d);
                // From ~0.5 s behind it to where it'll be most of the way through the change (a box of the whole manoeuvre
                // at speed was ~110 m long and blocked everyone around it)
                float lonStart = lonSelf - halfLength - std::max(5.0f, speed * 0.5f);
                float lonEnd = lonSelf + halfLength + speed * durationFor(action) * 0.6f + 5.0f;
                float latCenter = (ow + (myLane + lane) * 0.5f) * LANE_WIDTH;
                LaneReservation request;
                request.veh = veh;
                request.center = linkPos + d * ((lonStart + lonEnd) * 0.5f) + r * latCenter;
                request.axis = d;
                request.halfLen = (lonEnd - lonStart) * 0.5f;
                request.halfWid = (std::abs(lane - myLane) + 1) * LANE_WIDTH * 0.5f - 0.6f;
                request.z = veh->GetPosition().z;
                request.expires = now + 2000;
                request.priority = priorityOf(action);
                if (!RequestLaneSpace(request)) { // someone else has that space: not now
                    if (now - xdata.lastBoardDenied > 3000) boardDeniedAttempts++;
                    xdata.lastBoardDenied = now;
                    return false;
                }
            }
            xdata.laneState = state;
            xdata.pendingLane = lane;
            xdata.pendingAction = action;
            xdata.signalStart = now;
            // Indicator on before moving: shorter for overtakes (the others see it, the board already gave it the space)
            // (moving over 1.0 - 0.4 s: 1.5 s made every lane change feel slow)
            xdata.signalUntil = now + static_cast<unsigned int>(action == 1 ? Lerp(600.0f, 300.0f, aggr) : Lerp(1000.0f, 400.0f, aggr));
            SetIndicator(xdata, lane > myLane ? 1 : -1, 6000);
            return true;
        };
        // Starts the lane change: steered smoothly by FollowPathHook, the game's lane is only set when it's done
        auto change = [&](int lane, unsigned char action, eLaneState after) {
            const int k = action == 1 ? 1 : 0;
            if (xdata.signalStart && now - xdata.signalStart < 10000) lcSignalS[k] += (now - xdata.signalStart) / 1000.0;
            lcPlannedS[k] += durationFor(action);
            lcCount[k]++;
            xdata.changeArrived = false;
            xdata.changeArriveMs = 0;
            xdata.changePeakAngle = xdata.changePeakLat = 0.0f;
            xdata.changeTarget = lane;
            xdata.changeOrigin = myLane;
            xdata.changeFromF = myLaneF;
            xdata.changeStart = now;
            xdata.changeDuration = durationFor(action);
            xdata.changeAfter = after;
            xdata.laneState = LANE_CHANGING;
            xdata.lastLaneChange = now;
            CommitLaneSpace(veh);
            xdata.laneAction = action;
            xdata.pendingLane = -1;
            SetIndicator(xdata, lane > myLane ? 1 : -1, static_cast<unsigned int>(durationFor(action) * 1000.0f) + 300); // on while moving over
        };

        switch (xdata.laneState) {
        case LANE_SIGNAL_OVERTAKE:
        case LANE_SIGNAL_MOVE: {
            int lane = xdata.pendingLane;
            bool overtake = xdata.laneState == LANE_SIGNAL_OVERTAKE;
            bool prepare = xdata.pendingAction == 4;
            // Someone with a higher priority took that space: give it up (and ask again a bit later)
            if (TakeBoardEviction(veh)) {
                xdata.laneState = LANE_KEEP;
                xdata.pendingLane = -1;
                xdata.indicatorUntil = now;
                xdata.lastBoardDenied = now;
                signalCancelCount++;
                return;
            }
            SetIndicator(xdata, lane > myLane ? 1 : -1, 500);
            HoldLaneSpace(veh, now + 1500);
            if (now < xdata.signalUntil) return;
            bool stillWanted = lane >= 0 && lane != myLane && (overtake ? blocked && zoneOk : (prepare ? requiredLane >= 0 : zoneOk));
            stillWanted &= speed > (prepare ? (zipper ? 1.5f : MIN_PREPARE_SPEED) : MIN_LANE_CHANGE_SPEED);
            bool safeNow = xdata.pendingAction == 5 ? yieldSafe(lane) :
                (overtake && cfgV2VOvertakes ? overtakeClear(lane) : laneSafe(lane));
            if (stillWanted && safeNow && SideClear(veh, xdata, lane > myLane ? 1 : -1, speed, 0.9f, overtake ? mine.frontVeh : nullptr)) {
                change(lane, xdata.pendingAction, overtake ? LANE_OVERTAKING : LANE_KEEP);
                if (overtake) {
                    xdata.overtakeTarget = mine.frontVeh;
                    xdata.overtakeStart = now;
                    if (prof.keepRight >= 0 && cfgKeepRight && xdata.returnLane < 0) xdata.returnLane = myLane;
                    overtakeCount++;
                }
                else {
                    if (lane == xdata.returnLane || lane > myLane) xdata.returnLane = -1;
                    if (xdata.pendingAction == 2) keepRightCount++;
                    else if (xdata.pendingAction == 5) { passGivenCount++; StartPassMeasure(xdata.passRequester, true); }
                    else if (xdata.pendingAction == 3) fastLaneCount++;
                    else if (prepare) prepareLaneCount++;
                }
                return;
            }
            // Not clear yet: keep signalling a while (the others may make room); a lane the route needs is waited for longer
            if (stillWanted && now - xdata.signalStart < (prepare ? 5000u : 3000u)) return;
            xdata.laneState = LANE_KEEP;
            xdata.pendingLane = -1;
            xdata.indicatorUntil = now;
            signalCancelCount++;
            ReleaseLaneSpace(veh);
            return;
        }
        case LANE_CHANGING: {
            HoldLaneSpace(veh, now + 1500);
            // Almost stopped, or it hit something: the lane change is over, the game's lane (the old one) stays
            bool hitSomething = now - veh->m_nLastCollisionTime < 300 && veh->m_pDamageEntity;
            if (speed < 3.0f || hitSomething) {
                sideAbortCount++;
                if (xdata.changeAfter == LANE_OVERTAKING) { overtakeAbortCount++; overtakeAbortWhy[1]++; }
                xdata.laneState = LANE_KEEP;
                xdata.overtakeTarget = nullptr;
                xdata.indicatorUntil = now;
                xdata.lastLaneChange = now;
                return;
            }
            // Watching the side it's moving to: someone there -> back to the lane it came from. Also someone coming up fast
            // in that lane (less than 1.5 s away) while it's not halfway yet: the side rays only reach 25 m back
            float lanesLeft = std::clamp(std::abs(xdata.changeTarget - myLaneF), 0.25f, 0.9f);
            bool fastBehind = false;
            if (xdata.changeTarget >= 0 && xdata.changeTarget < lanes && lanesLeft > 0.5f) {
                const LaneInfo& target = laneInfo[xdata.changeTarget];
                float closing = target.backSpeed - speed;
                fastBehind = target.backVeh && closing > 3.0f && target.backGap / closing < 1.5f;
            }
            // (0.25 lanes: measured along the link's own direction, the steering aims along the node chord)
            if (!xdata.changeArrived && std::abs(xdata.changeTarget - myLaneF) < 0.25f) {
                xdata.changeArrived = true;
                xdata.changeArriveMs = now - xdata.changeStart;
            }
            {
                const CVector2D vel = veh->m_vecMoveSpeed.To2D();
                if (vel.Magnitude() > 0.05f) {
                    const float angle = std::abs(std::atan2(CVector2D::Dot(vel, r), CVector2D::Dot(vel, d))) * 57.2958f;
                    xdata.changePeakAngle = std::max(xdata.changePeakAngle, angle);
                }
                xdata.changePeakLat = std::max(xdata.changePeakLat, std::abs(xdata.filtLat) / GRAVITY);
            }
            if (xdata.changeTarget != xdata.changeOrigin && (fastBehind ||
                !SideClear(veh, xdata, xdata.changeTarget > xdata.changeOrigin ? 1 : -1, speed, lanesLeft,
                    xdata.changeAfter == LANE_OVERTAKING ? xdata.overtakeTarget : nullptr))) {
                sideAbortCount++;
                if (xdata.changeAfter == LANE_OVERTAKING) { overtakeAbortCount++; overtakeAbortWhy[fastBehind ? 3 : 2]++; }
                xdata.changeTarget = xdata.changeOrigin;
                xdata.changeFromF = myLaneF;
                xdata.changeStart = now;
                xdata.changeDuration = 1.5f;
                xdata.changeArrived = false;
                xdata.changeAfter = LANE_KEEP;
                xdata.overtakeTarget = nullptr;
                xdata.indicatorUntil = now;
            }
            return;
        }
        case LANE_OVERTAKING: {
            CVehicle* target = xdata.overtakeTarget;
            if (!target || !CPools::ms_pVehiclePool->IsObjectValid(target)) { overtakeEndLost++; xdata.laneState = LANE_KEEP; xdata.overtakeTarget = nullptr; return; }
            CVector targetMin, targetMax;
            GetEntityDimensions(target, targetMin, targetMax);
            float lon = CVector2D::Dot(target->GetPosition().To2D() - pos, d);
            if (lon < -(halfLength + targetMax.y + std::max(6.0f, speed * 0.5f))) { // well behind us: passed
                overtakeDoneCount++;
                xdata.laneState = LANE_KEEP;
                xdata.overtakeTarget = nullptr;
            }
            else if (now - xdata.overtakeStart > 30000 || lon > 150.0f) { // it didn't work out (it sped up, we got stuck)
                overtakeAbortCount++;
                overtakeAbortWhy[4]++;
                xdata.laneState = LANE_KEEP;
                xdata.overtakeTarget = nullptr;
            }
            // The route needs another lane: only when it's getting close (it used to end most overtakes halfway)
            if (requiredLane < 0 || xdata.requiredDist > prepareDist * 0.6f) return;
            if (xdata.laneState == LANE_OVERTAKING) overtakeEndRoute++;
            xdata.laneState = LANE_KEEP;
            xdata.overtakeTarget = nullptr;
            break;
        }
        default: break;
        }

        // LANE_KEEP
        const unsigned int sinceChange = now - xdata.lastLaneChange;
        // Lane changes only while driving: at low speed the smooth S needs the wheel turned all the way (a freshly
        // spawned car turned into the wall next to it)
        if (speed < (zipper ? 1.5f : MIN_PREPARE_SPEED) || (requiredLane < 0 && speed < MIN_LANE_CHANGE_SPEED)) return;

        // 1. The route needs another lane: one lane at a time towards it (also close to the junction, not inside it)
        if (requiredLane >= 0) {
            xdata.returnLane = -1;
            bool nearDrop = xdata.dropLanes > 0 && xdata.dropDist < 15.0f && speed > 6.0f; // crawling: merge right there
            if (myLane != requiredLane && sinceChange >= 2500 && !nearJunction && !nearDrop) {
                signal(LANE_SIGNAL_MOVE, myLane + (requiredLane > myLane ? 1 : -1), 4);
            }
            if (passRequested) CountPassRefusal(xdata, 6);
            return; // in the lane it needs: stays there
        }
        // Someone faster asks for the way: move over to the right (if there is a right lane). Into the slower lane a smaller
        // gap is enough, and curves and lights further on don't matter (only ~13% of the requests were answered)
        if (passRequested) {
            int why = -1;
            bool lightClose = xdata.lightColor != LIGHT_NONE && xdata.lightDist < 50.0f;
            if (myLane >= lanes - 1) why = 0;
            else if (nearJunction || lightClose) why = 1;
            else if (sinceChange < 1000) why = 2;
            else if (!yieldSafe(myLane + 1)) why = 3;
            else if (!signal(LANE_SIGNAL_MOVE, myLane + 1, 5)) why = 4;
            else return;
            CountPassRefusal(xdata, why);
        }
        if (!zoneOk) return;
        const unsigned int interval = static_cast<unsigned int>(prof.laneChangeInterval * 1000.0f);

        if (!roomToChange) return;
        // 2. Overtake: by the left (left lane = overtaking, right lane = normal traffic); only fleeing drivers pass on the right
        // Not with the route's turn/exit coming before it can be done (~8 s to pass and get back)
        // A left turn needs the left lane anyway; a right one only when there's no time to pass and get back (it asked
        // for ~500 m at 90 km/h and blocked most overtakes)
        const bool overtakeFits = xdata.requiredSide <= 0 || xdata.requiredDist > prepareDist * 0.5f + speed * 6.0f;
        if (wantsToOvertake && !overtakeFits) overtakeSkippedForRoute++;
        // Always-right drivers don't overtake; asked for the way, they move over (below)
        // Overtakes don't wait the whole lane change interval (that's against weaving, not against passing): 4 s at most
        const unsigned int overtakeInterval = std::min(interval, 4000u);
        if (wantsToOvertake && overtakeFits && prof.keepRight != 2 && sinceChange >= overtakeInterval) {
            const int candidates[2] = { myLane - 1, myLane + 1 };
            for (int cand : candidates) {
                if (cand < 0 || cand >= lanes || (cand > myLane && !prof.runRedLights)) continue; // right: only when fleeing
                // Teamwork: the one behind already started passing (into that lane): let it go by first
                if (laneInfo[cand].overtakerBehind) { overtakeWaitCount++; continue; }
                if (cfgV2VOvertakes ? !overtakeClear(cand) : !laneSafe(cand)) continue;
                if (signal(LANE_SIGNAL_OVERTAKE, cand, 1)) return;
                overtakeWaitCount++; // the board said no: someone else is using that space
            }
        }

        // 3. Back to the lane it left after an overtake, once that lane won't make it overtake again right away
        if (xdata.returnLane >= 0 && xdata.returnLane != myLane && sinceChange >= 3000) {
            const LaneInfo& back = laneInfo[xdata.returnLane];
            bool worthIt = back.frontGap > std::max(40.0f, speed * 3.0f) || back.frontSpeed >= desired * prof.overtakeRatio;
            if (laneSafe(xdata.returnLane) && back.backGap > std::max(12.0f, speed * 0.6f) && worthIt) {
                signal(LANE_SIGNAL_MOVE, xdata.returnLane, 2);
                return;
            }
        }
        if (xdata.returnLane == myLane) xdata.returnLane = -1;

        // 5. Always-right drivers: back to the right whenever it's safe, traffic there or not
        if (cfgKeepRight && prof.keepRight == 2 && myLane < lanes - 1 && sinceChange >= 3000) {
            if (laneSafe(myLane + 1) && laneInfo[myLane + 1].backGap > std::max(15.0f, speed)) signal(LANE_SIGNAL_MOVE, myLane + 1, 2);
            return;
        }

        if (!cfgKeepRight || sinceChange < interval * 3 / 2) return;
        // Keep right: the lane to the right is free for a good while
        if (prof.keepRight == 1 && myLane < lanes - 1) {
            const LaneInfo& right = laneInfo[myLane + 1];
            bool free = right.frontGap > std::max(80.0f, speed * 5.0f) || right.frontSpeed >= desired * 0.95f;
            if (free && laneSafe(myLane + 1) && right.backGap > std::max(15.0f, speed)) signal(LANE_SIGNAL_MOVE, myLane + 1, 2);
        }
        // Fast lane: free and better than ours
        else if (prof.keepRight == -1 && myLane > 0) {
            const LaneInfo& left = laneInfo[myLane - 1];
            bool free = left.frontGap > std::max(80.0f, speed * 5.0f);
            if (free && betterThanMine(myLane - 1) && laneSafe(myLane - 1)) signal(LANE_SIGNAL_MOVE, myLane - 1, 3);
        }
    }

    static bool ThereIsObjectHere(const CVector& coord, float radius, int modelStart, int modelEnd) {
        for (int index = 0; index < CPools::ms_pObjectPool->m_nSize; ++index) {
            if (auto obj = CPools::ms_pObjectPool->GetAt(index)) {
                if (obj->m_nModelIndex >= modelStart && obj->m_nModelIndex <= modelEnd &&
                    obj->GetPosition().Distance(coord) <= radius)
                {
                    return true;
                }
            }
        }
        return false;
    }

    static bool FixGroundStuck(CVehicle* vehicle, const CVector& modelMin, const CVector& modelMax) {
        bool foundGround;
        for (float y : { modelMin.y * 0.9f, modelMax.y * 0.9f }) {
            CVector coord = GetWorldCoordWithOffset(vehicle, { 0.0f, y, 0.0f });
            FindGroundZ(coord, &foundGround);
            if (!foundGround) {
                // Ground found above this point = the vehicle is sunk into it
                FindGroundZ({ coord.x, coord.y, coord.z + modelMax.z }, &foundGround);
                if (foundGround) return ReposVehicle(vehicle);
            }
        }
        return false;
    }

    static void PlaceVehicle(CVehicle* vehicle, const CVector& coord) {
        vehicle->SetPosn(coord);
        vehicle->m_vecMoveSpeed = CVector(0.0f, 0.0f, 0.0f);
        vehicle->m_vecTurnSpeed = CVector(0.0f, 0.0f, 0.0f);
        int subClass = vehicle->m_nVehicleSubClass;
        if (subClass == VEHICLE_AUTOMOBILE || subClass == VEHICLE_MTRUCK || subClass == VEHICLE_QUAD) {
            reinterpret_cast<CAutomobile*>(vehicle)->PlaceOnRoadProperly();
        }
    }

    // Puts the vehicle upright on its current route node, facing the next one
    static bool PutBackOnRoute(CVehicle* vehicle) {
        CPathNode* curr = GetNode(vehicle->m_autoPilot.m_currentAddress);
        CPathNode* next = GetNode(vehicle->m_autoPilot.m_startingRouteNode);
        if (!curr) return false;
        CVector coord = GetNodePos(curr);
        bool foundGround;
        float newZ = FindGroundZ({ coord.x, coord.y, coord.z + 2.0f }, &foundGround);
        if (!foundGround) return false;
        coord.z = newZ + 0.5f;
        if (next) {
            CVector dir = GetNodePos(next) - coord;
            vehicle->SetHeading(CGeneral::GetATanOfXY(dir.x, dir.y) - 1.5707964f); // also makes it upright
        }
        PlaceVehicle(vehicle, coord);
        vehicle->m_autoPilot.m_nTempAction = 0;
        return true;
    }

    static bool IsBlocked(CVehicle* vehicle, const CVector& from, const CVector& to) {
        CColPoint colPoint;
        CEntity* entity = nullptr;
        CWorld::pIgnoreEntity = vehicle;
        bool hit = CWorld::ProcessLineOfSight(from, to, colPoint, entity, true, true, true, true, false, false, false, false);
        CWorld::pIgnoreEntity = nullptr;
        return hit && (entity == nullptr || entity->m_nType != ENTITY_TYPE_BUILDING || colPoint.m_vecNormal.z < cfgWallNormalZ);
    }

    // A vehicle with a driver (or a ped) just in front: we're in a queue, it will move on its own
    static bool IsQueuedBehindTraffic(CVehicle* vehicle) {
        CVector modelMin, modelMax;
        GetEntityDimensions(vehicle, modelMin, modelMax);
        for (float x : { modelMin.x * 0.6f, 0.0f, modelMax.x * 0.6f }) {
            CColPoint colPoint;
            CEntity* entity = nullptr;
            CWorld::pIgnoreEntity = vehicle;
            bool hit = CWorld::ProcessLineOfSight(GetWorldCoordWithOffset(vehicle, { x, modelMax.y, 0.0f }),
                GetWorldCoordWithOffset(vehicle, { x, modelMax.y + 5.0f, 0.0f }), colPoint, entity,
                false, true, true, false, false, false, false, false);
            CWorld::pIgnoreEntity = nullptr;
            if (!hit || !entity) continue;
            if (entity->m_nType == ENTITY_TYPE_PED) return true;
            if (entity->m_nType == ENTITY_TYPE_VEHICLE && static_cast<CVehicle*>(entity)->m_pDriver) return true;
        }
        return false;
    }

    // Crash recovery: back off from what we hit (turning away from it), or put the vehicle back on the road
    // when it's upside down/hopelessly stuck - only when the player can't see it happen
    static void UpdateCrashRecovery(CVehicle* vehicle, ExtendedData& xdata, bool isBike, float dt) {
        CAutoPilot& ap = vehicle->m_autoPilot;
        float speed = vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS;

        // Backing off: never faster than ~14 km/h (the game reverses with 75% gas: 27 km/h after a second, into whatever is behind)
        // Any of the game's temp actions (going round a blocked lane reversed at 27 km/h into the queue behind), and not at
        // all with a vehicle right behind
        const float fwdSpeed = CVector::Dot(vehicle->m_vecMoveSpeed, vehicle->GetForward()) * GAME_SPEED_TO_MPS;
        if (ap.m_nTempAction != 0 && fwdSpeed < -0.5f) {
            bool stop = fwdSpeed < -4.0f;
            if (!stop) {
                CVector mn, mx;
                GetEntityDimensions(vehicle, mn, mx);
                CColPoint colPoint;
                CEntity* entity = nullptr;
                CWorld::pIgnoreEntity = vehicle;
                stop = CWorld::ProcessLineOfSight(GetWorldCoordWithOffset(vehicle, { 0.0f, mn.y + 0.3f, (mn.z + mx.z) * 0.5f }),
                    GetWorldCoordWithOffset(vehicle, { 0.0f, mn.y - 1.0f + fwdSpeed * 0.3f, (mn.z + mx.z) * 0.5f }),
                    colPoint, entity, false, true, false, false, false, false, false, false);
                CWorld::pIgnoreEntity = nullptr;
            }
            if (stop) {
                ap.m_nTempAction = 0; // done: far enough (ending its time isn't enough, the game keeps reversing)
                ap.m_nTempActionTime = CTimer::m_snTimeInMilliseconds;
            }
        }

        if (!isBike && vehicle->GetUp().z < 0.3f && speed < 2.0f) { // upside down or on its side
            xdata.flippedTime += dt;
            xdata.stuckTime = 0.0f;
            if (xdata.flippedTime > cfgFlipResetTime && !vehicle->GetIsOnScreen() && PutBackOnRoute(vehicle)) {
                lg << "Recovery: flipped vehicle put back on the road\n";
                xdata.flippedTime = 0.0f;
            }
            return;
        }
        xdata.flippedTime = 0.0f;

        bool tryingToMove = vehicle->m_fGasPedal > 0.25f && ap.m_nTempAction == 0 && xdata.targetSpeed > 3.0f;
        // Waiting is not being stuck: red/yellow light ahead, or a vehicle with a driver right in front (queue, jam)
        bool waitingForLight = xdata.lightColor != LIGHT_NONE && xdata.lightColor != LIGHT_GREEN && xdata.lightDist < 80.0f;
        if (tryingToMove && speed < 1.0f && !waitingForLight && !IsQueuedBehindTraffic(vehicle)) xdata.stuckTime += dt;
        else xdata.stuckTime = std::max(xdata.stuckTime - dt * 2.0f, 0.0f);
        if (xdata.stuckTime < cfgStuckTime) return;
        xdata.stuckTime = 0.0f;

        // Never back into someone: if there's something right behind, wait and try again later
        {
            CVector modelMin, modelMax;
            GetEntityDimensions(vehicle, modelMin, modelMax);
            bool rearBlocked = false;
            for (float x : { modelMin.x * 0.7f, 0.0f, modelMax.x * 0.7f }) {
                rearBlocked |= IsBlocked(vehicle, GetWorldCoordWithOffset(vehicle, { x, modelMin.y, 0.0f }),
                    GetWorldCoordWithOffset(vehicle, { x, modelMin.y - 4.0f, 0.0f }));
            }
            if (rearBlocked) return;
        }

        unsigned int now = CTimer::m_snTimeInMilliseconds;
        if (now - xdata.lastRecoveryTime > 30000) xdata.recoveries = 0;
        xdata.recoveries++;
        xdata.lastRecoveryTime = now;

        if (xdata.recoveries > 3 && !vehicle->GetIsOnScreen() && PutBackOnRoute(vehicle)) {
            lg << "Recovery: stuck vehicle put back on the road\n";
            xdata.recoveries = 0;
            return;
        }

        // Which front corner is blocked? Reversing with the wheels turned to one side swings the nose to the other
        CVector modelMin, modelMax;
        GetEntityDimensions(vehicle, modelMin, modelMax);
        bool leftBlocked = IsBlocked(vehicle, GetWorldCoordWithOffset(vehicle, { modelMin.x * 0.8f, modelMax.y, 0.0f }),
            GetWorldCoordWithOffset(vehicle, { modelMin.x - 0.5f, modelMax.y + 3.0f, 0.0f }));
        bool rightBlocked = IsBlocked(vehicle, GetWorldCoordWithOffset(vehicle, { modelMax.x * 0.8f, modelMax.y, 0.0f }),
            GetWorldCoordWithOffset(vehicle, { modelMax.x + 0.5f, modelMax.y + 3.0f, 0.0f }));

        bool noseToRight;
        if (leftBlocked != rightBlocked) noseToRight = leftBlocked;
        else {
            // Turn towards the route
            CPathNode* next = GetNode(ap.m_startingRouteNode);
            CVector2D toNext = next ? (GetNodePos(next) - vehicle->GetPosition()).To2D() : CVector2D(0.0f, 0.0f);
            noseToRight = CVector2D::Cross(vehicle->GetForward().To2D(), toNext) < 0.0f;
        }
        ap.m_nTempAction = noseToRight ? TEMPACT_REVERSE_LEFT : TEMPACT_REVERSE_RIGHT;
        ap.m_nTempActionTime = now + 1200 + xdata.recoveries * 400;
    }

    static bool ReposVehicle(CVehicle* vehicle) {
        const CVector origin = vehicle->GetPosition();
        lg << "Fixing ground stuck at " << origin.x << " " << origin.y << " " << origin.z << "\n";

        // Try spots around the vehicle, increasing the radius each attempt
        for (int i = 0; i < cfgGroundStuckAttempts; i++) {
            float radius = 0.5f + i * 0.5f;
            CVector coord = origin;
            coord.x += CGeneral::GetRandomNumberInRange(-radius, radius);
            coord.y += CGeneral::GetRandomNumberInRange(-radius, radius);
            coord.z += 2.0f;

            bool foundGround;
            float newZ = FindGroundZ(coord, &foundGround);
            if (foundGround && std::abs(newZ - origin.z) < 4.0f) {
                coord.z = newZ + 0.5f;
                PlaceVehicle(vehicle, coord);
                lg << "FIXED (attempt " << i + 1 << ")\n";
                return true;
            }
        }

        // Fallback: put it back on the AI route, facing the next node
        CPathNode* curr = GetNode(vehicle->m_autoPilot.m_currentAddress);
        CPathNode* next = GetNode(vehicle->m_autoPilot.m_startingRouteNode);
        if (curr) {
            CVector coord = GetNodePos(curr);
            bool foundGround;
            float newZ = FindGroundZ({ coord.x, coord.y, coord.z + 2.0f }, &foundGround);
            if (foundGround) {
                coord.z = newZ + 0.5f;
                PlaceVehicle(vehicle, coord);
                if (next) {
                    CVector dir = GetNodePos(next) - coord;
                    vehicle->SetHeading(CGeneral::GetATanOfXY(dir.x, dir.y) - 1.5707964f);
                }
                lg << "FIXED (moved to route node)\n";
                return true;
            }
        }

        lg << "FAILED\n";
        return false;
    }

    // Asking for the way: flashing the high beams (two quick flashes, then a pause)
    static void DrawPassFlashes() {
        if (!cfgTurnSignals) return;
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        const unsigned int phase = now % 1200;
        if (!(phase < 150 || (phase >= 300 && phase < 450))) return;
        const CVector camPos = TheCamera.GetPosition();
        int drawn = 0;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize && drawn < 10; i++) {
            CVehicle* vehicle = CPools::ms_pVehiclePool->GetAt(i);
            if (!vehicle || !vehicle->m_pDriver) continue;
            const ExtendedData& xdata = vehExData.Get(vehicle);
            if (now - xdata.lastPassRequest > 500 || !IsDrivenByMod(xdata)) continue;
            if (camPos.Distance(vehicle->GetPosition()) > 120.0f || !vehicle->GetIsOnScreen()) continue;
            CVector mn, mx;
            GetEntityDimensions(vehicle, mn, mx);
            float z = mn.z + (mx.z - mn.z) * 0.4f;
            const CVector lights[2] = { { mn.x + 0.35f, mx.y - 0.05f, z }, { mx.x - 0.35f, mx.y - 0.05f, z } };
            for (int c = 0; c < 2; c++) {
                unsigned int id = reinterpret_cast<unsigned int>(vehicle) + 0x5200 + c;
                CCoronas::RegisterCorona(id, nullptr, 230, 240, 255, 255, GetWorldCoordWithOffset(vehicle, lights[c]), 0.9f, 150.0f,
                    CORONATYPE_HEADLIGHT, FLARETYPE_HEADLIGHTS, false, false, 0, 0.0f, false, 0.3f, 0, 255.0f, false, false);
            }
            drawn++;
        }
    }

    static void DrawIndicators() {
        DrawPassFlashes();
        if (!cfgTurnSignals) return;
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        if ((now / 350) % 2) return; // off half of the time
        const CVector camPos = TheCamera.GetPosition();
        int drawn = 0;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize && drawn < 20; i++) {
            CVehicle* vehicle = CPools::ms_pVehiclePool->GetAt(i);
            if (!vehicle || !vehicle->m_pDriver) continue;
            const ExtendedData& xdata = vehExData.Get(vehicle);
            if (xdata.indicator == 0 || now >= xdata.indicatorUntil || !IsDrivenByMod(xdata)) continue;
            if (camPos.Distance(vehicle->GetPosition()) > 90.0f || !vehicle->GetIsOnScreen()) continue;
            CVector mn, mx;
            GetEntityDimensions(vehicle, mn, mx);
            float x = xdata.indicator > 0 ? mx.x - 0.1f : mn.x + 0.1f;
            float z = (mn.z + mx.z) * 0.5f;
            const CVector corners[2] = { { x, mx.y - 0.15f, z }, { x, mn.y + 0.15f, z } };
            for (int c = 0; c < 2; c++) {
                unsigned int id = reinterpret_cast<unsigned int>(vehicle) + 0x5100 + c; // unique per vehicle and corner
                CCoronas::RegisterCorona(id, nullptr, 255, 140, 0, 255, GetWorldCoordWithOffset(vehicle, corners[c]), 0.35f, 90.0f,
                    CORONATYPE_HEADLIGHT, FLARETYPE_NONE, false, false, 0, 0.0f, false, 0.2f, 0, 255.0f, false, false);
            }
            drawn++;
        }
    }

    ///////////////////////////////////////////////////////////////////////////////////////////////
    // Debug

    static void DrawLine(const CVector& a, const CVector& b, CRGBA color) {
        RwIm3DVertex verts[2];
        RwIm3DVertexSetPos(&verts[0], a.x, a.y, a.z);
        RwIm3DVertexSetPos(&verts[1], b.x, b.y, b.z);
        RwIm3DVertexSetRGBA(&verts[0], color.r, color.g, color.b, color.a);
        RwIm3DVertexSetRGBA(&verts[1], color.r, color.g, color.b, color.a);
        if (RwIm3DTransform(verts, 2, nullptr, 0)) {
            RwIm3DRenderLine(0, 1);
            RwIm3DEnd();
        }
    }

    static void DrawDebugText(CVehicle* vehicle, const CVector& modelMax, int line, const std::string& text, CRGBA color) {
        CVector fontPos3D = GetWorldCoordWithOffset(vehicle, { 0.0f, 0.0f, modelMax.z + 0.5f });
        RwV3d fontPos2D; float w, h;
        if (!CSprite::CalcScreenCoors({ fontPos3D.x, fontPos3D.y, fontPos3D.z }, &fontPos2D, &w, &h, true, true)) return;

        float scale = std::clamp(w / 120.0f, 0.25f, 0.6f);
        CFont::SetBackground(false, false);
        CFont::SetJustify(false);
        CFont::SetProportional(true);
        CFont::SetOrientation(ALIGN_CENTER);
        CFont::SetFontStyle(FONT_SUBTITLES);
        CFont::SetColor(color);
        CFont::SetEdge(1);
        CFont::SetScale(scale, scale * 2.0f);
        CFont::PrintString(fontPos2D.x, fontPos2D.y - line * scale * 36.0f, text.c_str());
    }

    // One short line per vehicle, in its profile's colour: profile, speed > target, what limits it, and what it's doing.
    // The watched vehicle also gets its sensors, route and a second line
    static void DrawCompactDebug(CVehicle* vehicle, ExtendedData& xdata, bool focus) {
        static const CRGBA profileColors[NUM_PROFILES] = { CRGBA(110, 200, 255, 255), CRGBA(120, 255, 120, 255), CRGBA(255, 255, 255, 255),
            CRGBA(255, 230, 60, 255), CRGBA(255, 150, 40, 255), CRGBA(255, 60, 60, 255), CRGBA(230, 90, 255, 255),
            CRGBA(255, 140, 200, 255), CRGBA(60, 255, 210, 255) }; // wheelspin, alone (they were left black: unreadable)
        const unsigned int now = CTimer::m_snTimeInMilliseconds;
        CVector modelMin, modelMax;
        GetEntityDimensions(vehicle, modelMin, modelMax);
        float speedKmh = vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * MPS_TO_KMH;
        std::string tags;
        if (xdata.indicator != 0 && now < xdata.indicatorUntil) tags += xdata.indicator > 0 ? " >" : " <";
        if (xdata.laneState == LANE_SIGNAL_OVERTAKE || xdata.laneState == LANE_OVERTAKING ||
            (xdata.laneState == LANE_CHANGING && xdata.changeAfter == LANE_OVERTAKING)) tags += " PASS";
        else if (xdata.laneState == LANE_CHANGING) tags += " CHG";
        if (xdata.yieldTo && now - xdata.yieldTime < 600) tags += " YIELD";
        if (xdata.stuckTime > 0.5f) tags += " STUCK?";
        DrawDebugText(vehicle, modelMax, 0, Format("%s %.0f>%.0f %s%s", profileNames[xdata.profile], speedKmh, xdata.targetSpeed * MPS_TO_KMH,
            limiterNames[xdata.limiter], tags.c_str()), profileColors[xdata.profile]);
        if (!focus) return;

        for (int r = 0; r < xdata.numRays; r++) DrawLine(xdata.rayA[r], xdata.rayB[r], xdata.rayColor[r]);
        if (now - xdata.sideRayTime < 300) {
            for (int r = 0; r < xdata.numSideRays; r++) DrawLine(xdata.sideRayA[r], xdata.sideRayB[r], xdata.sideRayColor[r]);
        }
        int routeEnd = std::min(static_cast<int>(xdata.route.size()) - 1, xdata.routePos + 25);
        for (int p = std::max(xdata.routePos, 0); p < routeEnd; p++) {
            CPathNode* a = GetNode(xdata.route[p]);
            CPathNode* b = GetNode(xdata.route[p + 1]);
            if (a && b) DrawLine(GetNodePos(a) + CVector(0.0f, 0.0f, 1.5f), GetNodePos(b) + CVector(0.0f, 0.0f, 1.5f), CRGBA(255, 220, 0, 255));
        }
        std::string ahead = xdata.obstacle == OBSTACLE_NONE ? "free" : Format("%s %.0fm", obstacleNames[xdata.obstacle], xdata.gap);
        DrawDebugText(vehicle, modelMax, 1, Format("%s %.0f   lane %d/%d   %s   dest %.1f km", roadNames[xdata.roadType],
            std::min(xdata.roadLimit, 999.0f) * MPS_TO_KMH, (int)vehicle->m_autoPilot.m_nNextLane, xdata.lanesHere, ahead.c_str(),
            (xdata.destination - vehicle->GetPosition().To2D()).Magnitude() / 1000.0f), CRGBA(200, 200, 200, 255));
    }

    static void DrawDebug() {
        if (!cfgTestMode) return;

        CFont::SetBackground(false, false);
        CFont::SetJustify(false);
        CFont::SetProportional(true);
        CFont::SetOrientation(ALIGN_LEFT);
        CFont::SetFontStyle(FONT_SUBTITLES);
        CFont::SetColor({ 255, 200, 0, 255 });
        CFont::SetEdge(1);
        CFont::SetScale(0.4f, 0.9f);
        CFont::SetScale(0.3f, 0.7f);
        CFont::PrintString(10.0f, 10.0f, Format("RealTrafficFix %s - %d veh  [F9: %s]", cfgDebugLevel == 1 ? "compact" : "full",
            debugVehiclesProcessed, cfgDebugLevel == 1 ? "full" : "off").c_str());

        RwRenderStateSet(rwRENDERSTATEZTESTENABLE, (void*)FALSE);
        RwRenderStateSet(rwRENDERSTATETEXTURERASTER, nullptr);
        RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void*)TRUE);

        const CVector camPos = TheCamera.GetPosition();
        // The vehicle being watched: the one closest to the camera (in the compact view only it gets lines and details)
        CVehicle* focus = nullptr;
        float focusDist = cfgDebugDistance;
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
            CVehicle* v = CPools::ms_pVehiclePool->GetAt(i);
            if (!v || !vehExData.Get(v).valid) continue;
            float dist = camPos.Distance(v->GetPosition());
            if (dist < focusDist) { focusDist = dist; focus = v; }
        }
        const bool compact = cfgDebugLevel == 1;
        // Lane change board: the road each driver has reserved (cyan)
        for (const LaneReservation& r : laneBoard) {
            CVector rc(r.center.x, r.center.y, r.z);
            if ((rc - camPos).Magnitude() > cfgDebugDistance * 3.0f) continue;
            if (compact && (!focus || (rc - focus->GetPosition()).Magnitude() > 60.0f)) continue;
            CVector2D side(-r.axis.y, r.axis.x);
            CVector2D c[4] = { r.center + r.axis * r.halfLen + side * r.halfWid, r.center + r.axis * r.halfLen - side * r.halfWid,
                r.center - r.axis * r.halfLen - side * r.halfWid, r.center - r.axis * r.halfLen + side * r.halfWid };
            for (int k = 0; k < 4; k++) {
                DrawLine(CVector(c[k].x, c[k].y, r.z), CVector(c[(k + 1) % 4].x, c[(k + 1) % 4].y, r.z), CRGBA(0, 220, 255, 255));
            }
        }
        for (int i = 0; i < CPools::ms_pVehiclePool->m_nSize; i++) {
            CVehicle* vehicle = CPools::ms_pVehiclePool->GetAt(i);
            if (!vehicle) continue;
            ExtendedData& xdata = vehExData.Get(vehicle);
            if (!xdata.valid || camPos.Distance(vehicle->GetPosition()) > cfgDebugDistance) continue;
            if (compact) { DrawCompactDebug(vehicle, xdata, vehicle == focus); continue; }

            for (int r = 0; r < xdata.numRays; r++) DrawLine(xdata.rayA[r], xdata.rayB[r], xdata.rayColor[r]);
            if (CTimer::m_snTimeInMilliseconds - xdata.sideRayTime < 300) {
                for (int r = 0; r < xdata.numSideRays; r++) DrawLine(xdata.sideRayA[r], xdata.sideRayB[r], xdata.sideRayColor[r]);
            }

            // Racing line: bright when it's steering the vehicle, dim when the game is
            CRGBA lineColor = xdata.lineBlend > 0.5f ? CRGBA(0, 255, 120, 255) : CRGBA(0, 120, 60, 255);
            for (int p = 0; p + 1 < xdata.lineCount; p++) DrawLine(xdata.line[p], xdata.line[p + 1], lineColor);

            for (int p = 0; p + 1 < xdata.pathCount; p++) {
                CVector a = xdata.path[p] + CVector(0.0f, 0.0f, 1.0f);
                CVector b = xdata.path[p + 1] + CVector(0.0f, 0.0f, 1.0f);
                CRGBA color = (p + 1 == xdata.limitingNode) ? CRGBA(255, 0, 255, 255) : CRGBA(0, 180, 255, 255);
                DrawLine(a, b, color);
            }

            // Planned route (yellow), the next ~40 nodes
            int routeEnd = std::min(static_cast<int>(xdata.route.size()) - 1, xdata.routePos + 40);
            for (int p = std::max(xdata.routePos, 0); p < routeEnd; p++) {
                CPathNode* a = GetNode(xdata.route[p]);
                CPathNode* b = GetNode(xdata.route[p + 1]);
                if (a && b) DrawLine(GetNodePos(a) + CVector(0.0f, 0.0f, 1.5f), GetNodePos(b) + CVector(0.0f, 0.0f, 1.5f), CRGBA(255, 220, 0, 255));
            }

            CVector modelMin, modelMax;
            GetEntityDimensions(vehicle, modelMin, modelMax);
            const CAutoPilot& ap = vehicle->m_autoPilot;
            float speedKmh = vehicle->m_vecMoveSpeed.Magnitude() * GAME_SPEED_TO_MPS * MPS_TO_KMH;
            CRGBA modeColor = xdata.bRacer ? CRGBA(255, 120, 0, 255) : CRGBA(255, 255, 255, 255);

            int line = 0;
            std::string obstacleText = xdata.obstacle == OBSTACLE_NONE ? "free" :
                Format("%s %.0fm lead %.0f", obstacleNames[xdata.obstacle], xdata.gap, xdata.leaderSpeed * MPS_TO_KMH);
            DrawDebugText(vehicle, modelMax, line++, obstacleText, xdata.obstacle == OBSTACLE_NONE ? CRGBA(0, 255, 0, 255) : CRGBA(255, 80, 80, 255));
            if (xdata.lightColor != LIGHT_NONE) {
                static const CRGBA lightColors[] = { CRGBA(0, 255, 0, 255), CRGBA(255, 220, 0, 255), CRGBA(255, 0, 0, 255) };
                CRGBA c = lightColors[xdata.lightColor];
                DrawLine(xdata.lightPos, xdata.lightPos + CVector(0.0f, 0.0f, 5.0f), c);
                DrawDebugText(vehicle, modelMax, line++, Format("light %s %.0fm max %.0f", lightNames[xdata.lightColor],
                    xdata.lightDist, std::min(xdata.lightSpeed, 999.0f) * MPS_TO_KMH), c);
            }
            if (xdata.headingSpeed < 999.0f && xdata.limiter == LIMIT_HEADING) {
                DrawDebugText(vehicle, modelMax, line++, Format("turning max %.0f", xdata.headingSpeed * MPS_TO_KMH), CRGBA(0, 220, 255, 255));
            }
            if (xdata.curveSpeed < 999.0f) {
                DrawDebugText(vehicle, modelMax, line++, Format("%s max %.0f in %.0fm", xdata.curveIsJunction ? "junction" : "curve",
                    xdata.curveSpeed * MPS_TO_KMH, xdata.curveDist), CRGBA(255, 0, 255, 255));
            }
            bool laneChangeRecent = CTimer::m_snTimeInMilliseconds - xdata.lastLaneChange < 3000;
            static const char* laneActionNames[] = { "", "  overtake", "  keep right", "  fast lane" };
            const char* laneText = xdata.laneState != LANE_KEEP ? laneStateNames[xdata.laneState] :
                (laneChangeRecent && xdata.laneAction < 4 ? laneActionNames[xdata.laneAction] : "");
            DrawDebugText(vehicle, modelMax, line++, Format("lane %d>%d of %d  style %d  %s", (int)ap.m_nCurrentLane, (int)ap.m_nNextLane,
                xdata.lanesHere, (int)ap.m_nCarDrivingStyle, laneText),
                (laneChangeRecent && xdata.laneAction) || xdata.laneState != LANE_KEEP ? CRGBA(0, 200, 255, 255) : CRGBA(200, 200, 200, 255));
            DrawDebugText(vehicle, modelMax, line++, Format("%.0f > %.0f km/h (%s)", speedKmh, xdata.targetSpeed * MPS_TO_KMH,
                limiterNames[xdata.limiter]), CRGBA(255, 255, 255, 255));
            DrawDebugText(vehicle, modelMax, line++, Format("road %s max %.0f  car max %.0f", roadNames[xdata.roadType],
                std::min(xdata.roadLimit, 999.0f) * MPS_TO_KMH, std::min(xdata.carTopSpeed, 999.0f) * MPS_TO_KMH),
                CRGBA(180, 220, 255, 255));
            if (xdata.crossSpeed < 999.0f) {
                DrawLine(xdata.crossPos, xdata.crossPos + CVector(0.0f, 0.0f, 4.0f), CRGBA(255, 120, 0, 255));
                DrawDebugText(vehicle, modelMax, line++, Format("cross traffic! stop in %.0fm", xdata.crossDist), CRGBA(255, 120, 0, 255));
            }
            if (xdata.aidFlags & ~AID_PEDALS) {
                DrawDebugText(vehicle, modelMax, line++, Format("%s%s%s%s%s", (xdata.aidFlags & AID_ABS) ? "ABS " : "", (xdata.aidFlags & AID_TC) ? "TC " : "",
                    (xdata.aidFlags & AID_ESC) ? "ESC " : "", (xdata.aidFlags & AID_COUNTERSTEER) ? "COUNTERSTEER " : "",
                    (xdata.aidFlags & AID_ACCEL) ? Format("accel %.1f/%.1f", xdata.measAccel, xdata.accelLimit).c_str() : ""), CRGBA(255, 160, 0, 255));
            }
            if (xdata.surfaceFactor < 0.95f || xdata.damageFactor < 1.0f || xdata.stuckTime > 0.5f) {
                DrawDebugText(vehicle, modelMax, line++, Format("surface %.0f%%  damage %.0f%%%s", xdata.surfaceFactor * 100.0f,
                    (1.0f - xdata.damageFactor) * 100.0f, xdata.stuckTime > 0.5f ? "  STUCK?" : ""), CRGBA(200, 150, 100, 255));
            }
            if (xdata.bRacer) {
                const ModelLimits& limits = GetModelLimits(vehicle);
                DrawDebugText(vehicle, modelMax, line++, Format("grip %.2fg  brake %.1f  (%d)  %s", limits.grip, limits.decel, limits.samples,
                    xdata.lineBlend > 0.5f ? "LINE" : (xdata.inCorridor ? "lane" : "OUT")), CRGBA(0, 255, 120, 255));
            }
            if (xdata.hasDestination) {
                const char* need = xdata.requiredSide > 0 ? "  needs RIGHT lane" : (xdata.requiredSide < 0 ? "  needs LEFT lane" : "");
                DrawDebugText(vehicle, modelMax, line++, Format("dest %.0fm  route %d/%d%s%s  junction in %.0fm%s",
                    (xdata.destination - vehicle->GetPosition().To2D()).Magnitude(), xdata.routePos, (int)xdata.route.size(),
                    xdata.routeComplete ? "" : " (partial)", xdata.blockedTime > 0.0f ? Format("  behind slower %.1fs", xdata.blockedTime).c_str() : "",
                    std::min(xdata.requiredDist, 999.0f), need), CRGBA(255, 220, 0, 255));
            }
            DrawDebugText(vehicle, modelMax, line++, Format("%s  aggr %.0f%%  want %.0f%s", profileNames[xdata.profile],
                xdata.aggression * 100.0f, xdata.desiredSpeed * MPS_TO_KMH, (xdata.aidFlags & AID_PEDALS) ? "  [pedals]" : ""), modeColor);
        }

        RwRenderStateSet(rwRENDERSTATEZTESTENABLE, (void*)TRUE);
    }
} realTrafficFix;

extern "C" void __declspec(dllexport) Ext_TogglePlayerAutoDrive(int toggle) {
    playerAutoDrive = (toggle == 1);
}
