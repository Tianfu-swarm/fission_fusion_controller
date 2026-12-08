#include "argos_controller/fission_fusion_controller.h"

#include <argos3/core/simulator/simulator.h>
#include <argos3/core/simulator/physics_engine/physics_engine.h>
#include <argos3/core/utility/configuration/argos_configuration.h>
#include <argos3/core/utility/datatypes/byte_array.h>
#include <argos3/core/utility/logging/argos_log.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <vector>

namespace
{
int ParseNumericId(const std::string& id)
{
    size_t i = 0;
    while (i < id.size() && !std::isdigit(static_cast<unsigned char>(id[i])))
        ++i;
    if (i >= id.size())
        return -1;
    return std::stoi(id.substr(i));
}
}  // namespace

CFissionFusionController::CFissionFusionController() :
    m_pcWheels(NULL),
    m_pcRABA(NULL),
    m_pcLEDs(NULL),
    m_pcRABS(NULL),
    m_pcRadioA(NULL),
    m_pcRadioS(NULL),
    m_pcPosition(NULL),
    m_pcProximity(NULL),
    m_nId(-1),
    m_bIsMinCommunication(true),
    m_bIsConCommunication(true),
    m_fDesiredSubgroupSize(14.0),
    m_fDesiredAfter(-1.0),
    m_fSwitchHold(30.0),
    m_fSwitchTolerance(0.6),
    m_nNumRobots(42),
    m_fSubgroupSizeSigma(0.0),
    m_fGroupsizeTolerance(0.0),
    m_nK(1000),
    m_nEarlyConvergeWindow(20),
    m_fFollowRange(5.0),
    m_fFissionDistance(5.0),
    m_fAlpha(0.5),
    m_fTMax(70.0),
    m_fBeta(0.5),
    m_fPRandom(1.0),
    /* These match config/config.yaml's pd_parameters, which is what the ROS
     * controller actually ran with at runtime (configure() overwrote the
     * class's own hardcoded field defaults unconditionally in the
     * constructor) -- NOT the fallback values declared alongside the fields
     * in system_init.h, which were never reached. */
    m_fKpDistance(2.0),
    m_fKdDistance(0.05),
    m_fKpAngle(3.0),
    m_fKdAngle(0.08),
    m_fMaxVelocity(1.0),
    m_fMaxOmega(1.0),
    m_fSecondsPerTick(0.1),
    m_unTick(0),
    m_unBootWaitTicks(0),
    m_bBooting(true),
    m_eState(RANDOM_WALK),
    m_fStayStartSimTime(0.0),
    m_fInitialGroupSize(-1.0),
    m_fMaintainStateStartSimTime(0.0),
    m_nFissionConsecutiveCount(0),
    m_nLargerConsecutiveCount(0),
    m_nIncreaseDebounceTicks(150),
    m_nIncreaseConsecutiveCount(0),
    m_fPrevDistanceError(0.0),
    m_fPrevAngleError(0.0),
    m_fPrevPDSimTime(0.0),
    m_bIsObstacle(false),
    m_fFissionSign(0.0),
    m_nLostFissionTargetTicks(0),
    m_nLostTargetCount(0),
    m_fEstimatedGroupSize(1.0),
    m_nCurrentRoundId(1),
    m_nPropagationHops(0),
    m_bHasStartedConvergence(false),
    m_nNoMessageSteps(0),
    m_nRoundGraceTicksRemaining(-1),
    m_nRequiredPropagationHops(20),
    m_nStabilityWindow(40),
    m_fLastFlushSimTime(0.0),
    m_fLogIntervalSimTime(1.0),
    m_fLastLogSimTime(-1e18)
{
}

void CFissionFusionController::Init(TConfigurationNode& t_node)
{
    m_pcWheels = GetActuator<CCI_DifferentialSteeringActuator>("differential_steering");
    m_pcRABA = GetActuator<CCI_RangeAndBearingActuator>("range_and_bearing");
    m_pcLEDs = GetActuator<CCI_LEDsActuator>("leds");
    m_pcRadioA = GetActuator<CCI_SimpleRadiosActuator>("simple_radios");
    m_pcRABS = GetSensor<CCI_RangeAndBearingSensor>("range_and_bearing");
    m_pcRadioS = GetSensor<CCI_SimpleRadiosSensor>("simple_radios");
    m_pcPosition = GetSensor<CCI_PositioningSensor>("positioning");
    m_pcProximity = GetSensor<CCI_FootBotProximitySensor>("footbot_proximity");

    GetNodeAttributeOrDefault(t_node, "results_file_path", m_strResultsFilePath, std::string("./output/"));
    GetNodeAttributeOrDefault(t_node, "isMinCommunication", m_bIsMinCommunication, true);
    GetNodeAttributeOrDefault(t_node, "isConCommunication", m_bIsConCommunication, true);
    GetNodeAttributeOrDefault(t_node, "desired_subgroup_size", m_fDesiredSubgroupSize, 14.0);
    GetNodeAttributeOrDefault(t_node, "desired_subgroup_size_after", m_fDesiredAfter, -1.0);
    GetNodeAttributeOrDefault(t_node, "switch_hold", m_fSwitchHold, 30.0);
    GetNodeAttributeOrDefault(t_node, "switch_tolerance", m_fSwitchTolerance, 0.6);
    GetNodeAttributeOrDefault(t_node, "num_robots", m_nNumRobots, 42);
    GetNodeAttributeOrDefault(t_node, "subgroup_size_sigma", m_fSubgroupSizeSigma, 0.0);
    GetNodeAttributeOrDefault(t_node, "groupsize_tolerance", m_fGroupsizeTolerance, 0.0);
    GetNodeAttributeOrDefault(t_node, "K", m_nK, 1000);
    GetNodeAttributeOrDefault(t_node, "early_converge_window", m_nEarlyConvergeWindow, 20);
    GetNodeAttributeOrDefault(t_node, "follow_range", m_fFollowRange, 5.0);
    GetNodeAttributeOrDefault(t_node, "fission_distance", m_fFissionDistance, 5.0);
    GetNodeAttributeOrDefault(t_node, "alpha", m_fAlpha, 0.5);
    GetNodeAttributeOrDefault(t_node, "T_max", m_fTMax, 70.0);
    GetNodeAttributeOrDefault(t_node, "beta", m_fBeta, 0.5);
    GetNodeAttributeOrDefault(t_node, "P_random", m_fPRandom, 1.0);
    GetNodeAttributeOrDefault(t_node, "csv_log_interval", m_fLogIntervalSimTime, 1.0);
    GetNodeAttributeOrDefault(t_node, "increase_debounce_ticks", m_nIncreaseDebounceTicks, 150);

    m_nRequiredPropagationHops = m_nEarlyConvergeWindow;
    m_nStabilityWindow = static_cast<size_t>(m_nEarlyConvergeWindow) * 2;

    m_strName = GetId();
    m_nId = ParseNumericId(m_strName);

    /* Matches the old bridge's own sim-time formula
     * (sim.GetSpace().GetSimulationClock() * engine.GetPhysicsClockTick()),
     * so CSV sim_time stays comparable to historical ROS-era data. */
    m_fSecondsPerTick = CSimulator::GetInstance().GetPhysicsEngine("dyn2d").GetPhysicsClockTick();

    /* Per-instance seed: id + object address + high-res clock. All robots
     * share one process now, so relying on process-level entropy (like the
     * ROS version's std::random_device per process) is no longer enough. */
    uint64_t rt = static_cast<uint64_t>(std::chrono::high_resolution_clock::now().time_since_epoch().count());
    uint64_t self = reinterpret_cast<uint64_t>(this);
    std::seed_seq seed{static_cast<uint32_t>(rt), static_cast<uint32_t>(rt >> 32),
                        static_cast<uint32_t>(self), static_cast<uint32_t>(self >> 32),
                        static_cast<uint32_t>(m_nId)};
    m_cRNG.seed(seed);

    std::uniform_real_distribution<double> boot_dist(0.0, 1.0);
    m_unBootWaitTicks = static_cast<UInt64>(boot_dist(m_cRNG) / m_fSecondsPerTick);

    Reset();
}

void CFissionFusionController::Reset()
{
    m_unTick = 0;
    m_eState = RANDOM_WALK;
    m_bBooting = true;
    m_sTargetTransform = STarget();
    m_sFissionTransform = STarget();
    m_vecNeighbors.clear();
    m_mapNeighborById.clear();
    m_fEstimatedGroupSize = 1.0;
    m_dSmoothHistory.clear();
    m_vecX.clear();
    m_nCurrentRoundId = 1;
    m_dNHistory.clear();
    m_nPropagationHops = 0;
    m_bHasStartedConvergence = false;
    m_nNoMessageSteps = 0;
    m_setCurrentRoundContributors.clear();
    m_nRoundGraceTicksRemaining = -1;
    m_fLastFlushSimTime = 0.0;
    m_fStayStartSimTime = 0.0;
    m_fInitialGroupSize = -1.0;
    m_fMaintainStateStartSimTime = 0.0;
    m_nFissionConsecutiveCount = 0;
    m_nLargerConsecutiveCount = 0;
    m_nIncreaseConsecutiveCount = 0;
    m_fPrevDistanceError = 0.0;
    m_fPrevAngleError = 0.0;
    m_fPrevPDSimTime = 0.0;
    m_bIsObstacle = false;
    m_fFissionSign = 0.0;
    m_nLostFissionTargetTicks = 0;
    m_nLostTargetCount = 0;
    m_fLastLogSimTime = -1e18;
    m_strLastLoggedState.clear();
    if (m_pcWheels)
        m_pcWheels->SetLinearVelocity(0.0, 0.0);
}

void CFissionFusionController::Destroy()
{
    if (m_sWriteBuffer.str().empty())
        return;
    std::string full_path = m_strResultsFilePath + "/" + m_strName + ".csv";
    std::filesystem::path dir_path = std::filesystem::path(full_path).parent_path();
    if (!dir_path.empty() && !std::filesystem::exists(dir_path))
        std::filesystem::create_directories(dir_path);
    std::ofstream file(full_path, std::ios::app);
    if (file.is_open())
        file << m_sWriteBuffer.str();
}

void CFissionFusionController::BuildNeighborCache()
{
    m_vecNeighbors.clear();
    m_mapNeighborById.clear();

    const CCI_RangeAndBearingSensor::TReadings& reads = m_pcRABS->GetReadings();
    m_vecNeighbors.reserve(reads.size());

    for (const auto& r : reads)
    {
        /* Only 4 doubles per neighbor on this channel (not K=8000 like the
         * radio channel), so the native destructive operator>> is fine here
         * performance-wise -- no need for the O(n) custom decoder. */
        CByteArray buf = r.Data;
        std::vector<double> payload;
        payload.reserve(4);
        while (buf.Size() >= sizeof(double))
        {
            double v;
            buf >> v;
            if (v < 0.0)
                break;  // sentinel padding
            payload.push_back(v);
        }
        if (payload.empty())
            continue;

        int id = static_cast<int>(std::round(payload[0]));

        double range_m = r.Range / 100.0;  // ARGoS RAB range is in cm
        double bearing = r.HorizontalBearing.GetValue();
        double dx = range_m * std::cos(bearing);
        double dy = range_m * std::sin(bearing);

        SNeighbor n;
        n.id = id;
        n.dx = dx;
        n.dy = dy;
        n.d2 = dx * dx + dy * dy;
        n.group_size = (payload.size() > 1) ? payload[1] : -1.0;
        n.desired_size = (payload.size() > 2) ? payload[2] : -1.0;
        n.fission_sign = (payload.size() > 3) ? payload[3] : 0.0;

        m_mapNeighborById[id] = m_vecNeighbors.size();
        m_vecNeighbors.push_back(n);
    }
}

void CFissionFusionController::Broadcast()
{
    m_fFissionSign = (m_eState == FISSION && m_fGroupsizeTolerance > 0.0) ? 1.0 : 0.0;

    std::vector<double> payload = {static_cast<double>(m_nId), std::round(m_fEstimatedGroupSize),
                                    m_fDesiredSubgroupSize, m_fFissionSign};

    CByteArray buf;
    for (double v : payload)
        buf << v;

    size_t max_bytes = m_pcRABA->GetSize();
    while (buf.Size() < max_bytes)
        buf << static_cast<double>(-1.0);

    m_pcRABA->SetData(buf);
}

void CFissionFusionController::WriteCSVRow(const std::string& state_str)
{
    double sim_time = GetSimTime();

    /* Logging cadence is independent of the control loop -- skip rows between
     * samples, but still let a STATE TRANSITION force a row through even if
     * the interval hasn't elapsed, so short-lived states (e.g. a brief
     * FISSION) can't vanish entirely between samples. */
    bool due = (sim_time - m_fLastLogSimTime >= m_fLogIntervalSimTime);
    bool state_changed = (state_str != m_strLastLoggedState);
    if (!due && !state_changed)
        return;
    m_fLastLogSimTime = sim_time;
    m_strLastLoggedState = state_str;

    double actual_group_size = std::round(m_fEstimatedGroupSize);
    const CVector3& pos = m_pcPosition->GetReading().Position;

    m_sWriteBuffer << "/" << m_strName << "," << std::fixed << sim_time << "," << m_fEstimatedGroupSize << ","
                   << actual_group_size << "," << m_nStabilityWindow << "," << pos.GetX() << "," << pos.GetY() << ","
                   << m_nK << "," << m_nCurrentRoundId << "," << m_nPropagationHops << "," << state_str << ","
                   << m_fFollowRange << "\n";

    if (sim_time - m_fLastFlushSimTime > 5.0)
    {
        std::string full_path = m_strResultsFilePath + "/" + m_strName + ".csv";
        std::filesystem::path dir_path = std::filesystem::path(full_path).parent_path();
        if (!dir_path.empty() && !std::filesystem::exists(dir_path))
            std::filesystem::create_directories(dir_path);

        std::ofstream file(full_path, std::ios::app);
        if (file.is_open())
        {
            file << m_sWriteBuffer.str();
            m_sWriteBuffer.str("");
            m_sWriteBuffer.clear();
            m_fLastFlushSimTime = sim_time;
        }
        else
        {
            LOGERR << "[" << m_strName << "] Can't open results file: " << full_path << std::endl;
        }
    }
}

void CFissionFusionController::HandleProximityAvoidance()
{
    const CCI_FootBotProximitySensor::TReadings& reads = m_pcProximity->GetReadings();

    const double Rmax = 0.10;  // footbot IR range ~10cm, matches the old bridge's constant
    double best_value = 0.0;
    double best_angle = 0.0;
    bool found = false;

    for (const auto& r : reads)
    {
        if (r.Value <= 0.0)
            continue;
        if (r.Value > best_value)
        {
            best_value = r.Value;
            best_angle = r.Angle.GetValue();
            found = true;
        }
    }

    if (!found)
    {
        m_bIsObstacle = false;
        return;
    }

    double range = (1.0 - best_value) * (Rmax / 0.9);
    double angle = best_angle;

    /* wallfix: when touching a wall the reading is about 1 and range is about 0. The original
       code treated this as obstacle-free and returned here, so robots pushed against the wall
       and slid along it. Now this case falls through to the back-off-and-turn branch
       (range < 0.0002) below. */

    m_bIsObstacle = true;

    std::uniform_real_distribution<double> speed_dist(0.0, 2.0);
    double random_speed = speed_dist(m_cRNG);

    double v, omega;
    if (range < 0.0002)
    {
        v = (std::fabs(angle) < 0.5) ? -2.0 : 2.0;
        omega = (angle > 0.0) ? -3.0 * random_speed : 3.0 * random_speed;
    }
    else if (std::fabs(angle) > 2.0)
    {
        v = 1.0;
        omega = 0.0;
    }
    else if (angle < 0.0)
    {
        v = 0.0;
        omega = random_speed - 2.0 * angle;
    }
    else
    {
        v = 0.0;
        omega = -random_speed - 2.0 * angle;
    }

    const double L = HALF_BASELINE * 2.0;
    const double R = WHEEL_RADIUS;
    double left = (v - (L / 2.0) * omega) / R;
    double right = (v + (L / 2.0) * omega) / R;
    m_pcWheels->SetLinearVelocity(left, right);
}

void CFissionFusionController::ApplyTwist(double v, double omega)
{
    if (m_bIsObstacle)
        return;  // matches the ROS version's `if (isAbstacle == false) publish(...)` gate
    const double L = HALF_BASELINE * 2.0;
    const double R = WHEEL_RADIUS;
    double left = (v - (L / 2.0) * omega) / R;
    double right = (v + (L / 2.0) * omega) / R;
    m_pcWheels->SetLinearVelocity(left, right);
}

namespace
{
// TEMPORARY diagnostic profiling (not a permanent feature) -- only bot0
// prints, to find out where per-tick time actually goes before deciding
// what to optimize.
bool g_bProfile = false;
double g_fProxMs = 0, g_fBroadcastMs = 0, g_fNeighborMs = 0, g_fExtremaMs = 0, g_fStateMs = 0, g_fIoMs = 0,
       g_fTotalMs = 0;
long g_nProfTicks = 0;
}  // namespace

namespace
{
std::vector<char> g_vConverged;  // per robot: in STAY and estimated group size within tolerance of the current G*
bool g_bSwitched = false;
double g_fConvergedSince = -1.0;
}  // namespace

void CFissionFusionController::UpdateDesiredSizeSwitch()
{
    if (m_fDesiredAfter <= 0.0)
        return;
    if (g_vConverged.size() != static_cast<size_t>(m_nNumRobots))
        g_vConverged.assign(m_nNumRobots, 0);
    double t = GetSimTime();
    if (!g_bSwitched)
    {
        if (m_nId >= 0 && m_nId < m_nNumRobots)
            g_vConverged[m_nId] = (m_eState == STAY &&
                                   std::fabs(m_fEstimatedGroupSize - m_fDesiredSubgroupSize) <= m_fSwitchTolerance);
        if (m_nId == 0)
        {
            bool all = true;
            for (char v : g_vConverged)
                if (!v) { all = false; break; }
            if (!all)
                g_fConvergedSince = -1.0;
            else
            {
                if (g_fConvergedSince < 0.0)
                    g_fConvergedSince = t;
                if (t - g_fConvergedSince >= m_fSwitchHold)
                {
                    g_bSwitched = true;
                    std::filesystem::create_directories(m_strResultsFilePath);
                    std::ofstream f(m_strResultsFilePath + "/switch.json");
                    f << "{\"switch_time\": " << t << ", \"converged_since\": " << g_fConvergedSince
                      << ", \"from\": " << m_fDesiredSubgroupSize << ", \"to\": " << m_fDesiredAfter << "}\n";
                }
            }
        }
    }
    if (g_bSwitched)
        m_fDesiredSubgroupSize = m_fDesiredAfter;
}

void CFissionFusionController::ControlStep()
{
    UpdateDesiredSizeSwitch();
    auto __t0 = std::chrono::steady_clock::now();
    g_bProfile = (m_strName == "bot0");

    HandleProximityAvoidance();
    auto __t1 = std::chrono::steady_clock::now();

    m_bBooting = (m_unTick < m_unBootWaitTicks);

    if (m_bBooting)
    {
        m_eState = RANDOM_WALK;
    }
    else
    {
        Broadcast();
    }
    auto __t2 = std::chrono::steady_clock::now();

    if (!m_bBooting)
        BuildNeighborCache();
    auto __t3 = std::chrono::steady_clock::now();

    if (m_eState != STAY)
    {
        m_fEstimatedGroupSize = 1.0;
        m_dSmoothHistory.clear();
    }
    else
    {
        double size = ExtremaPropagation();
        if (size > 0)
        {
            m_fEstimatedGroupSize = size;
            m_fEstimatedGroupSize = SmoothedEstimateWithWindow(m_fEstimatedGroupSize, 3, 0.9);
        }
    }
    auto __t4 = std::chrono::steady_clock::now();

    std::string state_str;
    switch (m_eState)
    {
        case RANDOM_WALK:
            state_str = "RANDOM_WALK";
            break;
        case FUSION:
            state_str = "FUSION";
            break;
        case FISSION:
            state_str = "FISSION";
            break;
        case STAY:
            state_str = "STAY";
            break;
        default:
            state_str = "UNDECIDED";
            break;
    }

    /* Debug/recording aid: light the whole LED ring one color per state so
     * state transitions are visible at a glance in the qt-opengl viewer --
     * not used by any headless/production run (nothing reads LED color from
     * the CSVs), purely for visual observation and video recording. */
    switch (m_eState)
    {
        case RANDOM_WALK:
            m_pcLEDs->SetAllColors(CColor::WHITE);
            break;
        case FUSION:
            m_pcLEDs->SetAllColors(CColor::BLUE);
            break;
        case FISSION:
            m_pcLEDs->SetAllColors(CColor::RED);
            break;
        case STAY:
            m_pcLEDs->SetAllColors(CColor::GREEN);
            break;
        default:
            m_pcLEDs->SetAllColors(CColor::YELLOW);
            break;
    }

    WriteCSVRow(state_str);
    auto __t5 = std::chrono::steady_clock::now();

    if (!m_bBooting)
    {
        m_eState = UpdateState(m_eState);
        ExecuteStateBehavior(m_eState);
    }
    auto __t6 = std::chrono::steady_clock::now();

    if (g_bProfile)
    {
        using ms = std::chrono::duration<double, std::milli>;
        g_fProxMs += ms(__t1 - __t0).count();
        g_fBroadcastMs += ms(__t2 - __t1).count();
        g_fNeighborMs += ms(__t3 - __t2).count();
        g_fExtremaMs += ms(__t4 - __t3).count();
        g_fIoMs += ms(__t5 - __t4).count();
        g_fStateMs += ms(__t6 - __t5).count();
        g_fTotalMs += ms(__t6 - __t0).count();
        g_nProfTicks++;
        if (g_nProfTicks >= 50)
        {
            LOGERR << "[profile] state=" << state_str << " avg_ms: total=" << g_fTotalMs / g_nProfTicks
                   << " prox=" << g_fProxMs / g_nProfTicks << " broadcast=" << g_fBroadcastMs / g_nProfTicks
                   << " neighbor_cache=" << g_fNeighborMs / g_nProfTicks << " extrema=" << g_fExtremaMs / g_nProfTicks
                   << " io=" << g_fIoMs / g_nProfTicks << " state_machine=" << g_fStateMs / g_nProfTicks
                   << std::endl;
            g_fProxMs = g_fBroadcastMs = g_fNeighborMs = g_fExtremaMs = g_fIoMs = g_fStateMs = g_fTotalMs = 0;
            g_nProfTicks = 0;
        }
    }

    ++m_unTick;
}

REGISTER_CONTROLLER(CFissionFusionController, "fission_fusion_controller")
