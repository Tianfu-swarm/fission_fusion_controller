#ifndef FISSION_FUSION_CONTROLLER_H
#define FISSION_FUSION_CONTROLLER_H

/*
 * Native ARGoS port of fission_fusion_controller's convergence-experiment
 * controller (previously a ROS2 node bridged into ARGoS via argos3_ros_bridge
 * + per-domain DDS contexts). This class runs directly as the foot-bot's own
 * CCI_Controller, one C++ object per robot inside the single argos3 process.
 * No ROS2, no DDS, no domain sharding — eliminates that entire bug class by
 * construction. Only the logic actually exercised by convergence_cluster.sh
 * runs (sffm_controler_step/cps_task_step were dead code in the ROS version
 * and are not ported).
 */

#include <argos3/core/control_interface/ci_controller.h>
#include <argos3/plugins/robots/generic/control_interface/ci_differential_steering_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_range_and_bearing_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_simple_radios_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_leds_actuator.h>
#include <argos3/plugins/robots/generic/control_interface/ci_simple_radios_sensor.h>
#include <argos3/plugins/robots/generic/control_interface/ci_positioning_sensor.h>
#include <argos3/plugins/robots/foot-bot/control_interface/ci_footbot_proximity_sensor.h>

#include <deque>
#include <fstream>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace argos;

class CFissionFusionController : public CCI_Controller
{
public:
    CFissionFusionController();
    virtual ~CFissionFusionController() {}

    virtual void Init(TConfigurationNode& t_node);
    virtual void ControlStep();
    virtual void Reset();
    virtual void Destroy();

private:
    enum ERobotState
    {
        RANDOM_WALK,
        FUSION,
        FISSION,
        STAY,
        UNDECIDED
    };

    /* a resolved neighbor: RAB range+bearing position + the 4-double payload
     * it broadcast this tick (id, estimated_group_size, desired_subgroup_size,
     * fission_sign) -- merges what the ROS version split across rab_tf and
     * rab_sensor into one struct, since in native ARGoS both come from the
     * same CCI_RangeAndBearingSensor::SReading. */
    struct SNeighbor
    {
        int id;
        Real dx, dy, d2;
        double group_size;
        double desired_size;
        double fission_sign;
    };

    struct STarget
    {
        enum EStatus
        {
            NONE,
            NON_FOLLOWER,
            VALID
        } status = NONE;
        int id = -1;
        Real dx = 0.0, dy = 0.0;
    };

    /* ---------------- actuators / sensors ---------------- */
    CCI_DifferentialSteeringActuator* m_pcWheels;
    CCI_RangeAndBearingActuator* m_pcRABA;
    CCI_LEDsActuator* m_pcLEDs;
    CCI_RangeAndBearingSensor* m_pcRABS;
    CCI_SimpleRadiosActuator* m_pcRadioA;
    CCI_SimpleRadiosSensor* m_pcRadioS;
    CCI_PositioningSensor* m_pcPosition;
    CCI_FootBotProximitySensor* m_pcProximity;

    /* ---------------- identity ---------------- */
    int m_nId;
    std::string m_strName;

    /* ---------------- params (from <params/> in .argos) ---------------- */
    std::string m_strResultsFilePath;
    bool m_bIsMinCommunication;
    bool m_bIsConCommunication;
    double m_fDesiredSubgroupSize;
    /* G* switch experiment: once all robots have been stable at desired_subgroup_size
     * for switch_hold seconds, the desired group size of every robot is changed to
     * desired_subgroup_size_after (<= 0 disables the switch). The global stability
     * check only controls the experiment protocol and is not used in any robot's decisions. */
    double m_fDesiredAfter;
    double m_fSwitchHold;
    double m_fSwitchTolerance;
    int m_nNumRobots;
    void UpdateDesiredSizeSwitch();
    double m_fSubgroupSizeSigma;
    double m_fGroupsizeTolerance;
    int m_nK;
    int m_nEarlyConvergeWindow;
    double m_fFollowRange;
    double m_fFissionDistance;
    double m_fAlpha;
    double m_fTMax;
    double m_fBeta;
    double m_fPRandom;

    /* PD + motion constants (previously config.yaml; not swept, hardcoded) */
    double m_fKpDistance, m_fKdDistance;
    double m_fKpAngle, m_fKdAngle;
    double m_fMaxVelocity, m_fMaxOmega;

    static constexpr Real HALF_BASELINE = 0.07f;
    static constexpr Real WHEEL_RADIUS = 0.029112741f;

    /* ---------------- timing ---------------- */
    Real m_fSecondsPerTick;
    UInt64 m_unTick;
    UInt64 m_unBootWaitTicks;
    bool m_bBooting;

    /* ---------------- state machine ---------------- */
    ERobotState m_eState;
    STarget m_sTargetTransform;
    STarget m_sFissionTransform;

    double m_fStayStartSimTime;
    double m_fInitialGroupSize;
    double m_fMaintainStateStartSimTime;
    int m_nFissionConsecutiveCount;
    int m_nLargerConsecutiveCount;
    static constexpr int FISSION_CONSECUTIVE_THRESHOLD = 150;

    /* A bit beyond the fixed radio_range=1.0 (simple_radios medium) so
     * RANDOM_WALK/FISSION steer around a neighbor just before it would drop
     * out of gossip range, used by LocalPathPlanning() in both states. */
    static constexpr double kLocalPathPlanningDistance = 1.2;

    /* Floor on the GLJ long-range repulsion band's near edge (see
     * ComputeGLJTarget in motion_helpers.cpp): 1.5x the fixed simple_radios
     * radio_range=1.0. The band normally scales down with
     * sqrt(desired_subgroup_size/14.0) for small target groups, but must
     * never shrink the repulsion zone closer than this, or members holding
     * station there would be pushed to the edge of/out of gossip range. */
    static constexpr double kMinRepulseRangeMin = 1.5;

    /* Debounce for the "estimated group size ticked up since last tick ->
     * reset the patience clock" rule in the STAY/undersized branch. Without
     * this, K=1000 gossip noise (measured: an upward tick roughly every
     * 8-11s, each one often lasting several seconds before reverting) resets
     * the clock far more often than the patience window T itself (tens of
     * seconds), so a group that settles early never fissions again even
     * when desired_subgroup_size is unreachable -- the noise is mistaken for
     * genuine regrowth. Requires the elevated reading to hold for this many
     * consecutive ControlStep() calls (ticks_per_second=10 -> ticks/10 =
     * seconds) before it counts as real. Configurable via the controller's
     * <params increase_debounce_ticks="..."/> XML attribute; default below
     * is the empirically-grounded value (~15s), not hardcoded in logic. */
    int m_nIncreaseDebounceTicks;
    int m_nIncreaseConsecutiveCount;

    double m_fPrevDistanceError;
    double m_fPrevAngleError;
    double m_fPrevPDSimTime;

    bool m_bIsObstacle;
    double m_fFissionSign;

    /* NOTE: the original ROS controller used function-local `static` counters
     * for these (safe there: one robot == one process). Here all robots'
     * controllers live in one process and ARGoS runs ControlStep() across a
     * shared worker-thread pool (threads="N" in <system/>), so the same
     * "static" would silently leak state between unrelated robots. Must be
     * per-instance members instead. */
    int m_nLostFissionTargetTicks;
    int m_nLostTargetCount;

    /* ---------------- neighbor cache (rebuilt once per tick) ------------ */
    std::vector<SNeighbor> m_vecNeighbors;
    std::unordered_map<int, size_t> m_mapNeighborById;

    /* ---------------- size estimate / smoothing ---------------- */
    double m_fEstimatedGroupSize;
    std::deque<double> m_dSmoothHistory;

    /* ---------------- extrema propagation ---------------- */
    std::vector<double> m_vecX;
    /* Reusable scratch buffer for ProcessIncomingVectors -- decode each
     * neighbor's K doubles once into here (checking validity as we go),
     * then merge from here into m_vecX with plain comparisons instead of
     * re-running the expensive ARGoS byte-array decode a second time. */
    std::vector<double> m_vecDecodeScratch;
    int m_nCurrentRoundId;
    std::deque<double> m_dNHistory;
    int m_nPropagationHops;
    bool m_bHasStartedConvergence;
    int m_nNoMessageSteps;
    std::set<int> m_setCurrentRoundContributors;
    int m_nRoundGraceTicksRemaining;
    int m_nRequiredPropagationHops;
    size_t m_nStabilityWindow;

    /* ---------------- CSV output ---------------- */
    std::stringstream m_sWriteBuffer;
    double m_fLastFlushSimTime;
    /* How often (in reported sim_time units, same scale as the CSV's own
     * sim_time column) a row actually gets appended. Logging is fully
     * decoupled from the control loop -- the state machine/extrema
     * propagation run every tick regardless -- so this only trades CSV
     * resolution for disk footprint. Default 0.0 = log every tick, matching
     * the original ROS-era CSVs byte-for-byte in cadence (full scale_exp2 at
     * this rate is on the order of hundreds of GB -- set csv_log_interval in
     * <params/> to something like 1.0 if that doesn't fit on disk). */
    double m_fLogIntervalSimTime;
    double m_fLastLogSimTime;
    std::string m_strLastLoggedState;

    /* ---------------- RNG ---------------- */
    std::mt19937 m_cRNG;

    /* ================= helpers (ported 1:1 from the ROS controller) ===== */
    double GetSimTime() const { return static_cast<double>(m_unTick) * m_fSecondsPerTick; }

    void BuildNeighborCache();
    void Broadcast();  /* writes the 4-double RAB payload, mirrors Pub_rab() */

    /* extrema_propagation.cpp port */
    void InitializeVector();
    double EstimateGroupSizeExtrema() const;
    double ExtremaPropagation();
    double SmoothedEstimateWithWindow(double new_estimate, size_t window, double decay);
    void BroadcastVector();
    struct SReceiveStatus
    {
        bool should_sync_round = false;
        int sync_to_round = -1;
        bool x_updated = false;
        bool received_any_neighbor_in_current_round = false;
    };
    SReceiveStatus ProcessIncomingVectors();

    /* convergence_experment.cpp port */
    ERobotState UpdateState(ERobotState state);
    void ExecuteStateBehavior(ERobotState state);
    void WriteCSVRow(const std::string& state_str);

    /* SFFM.cpp shared-helper port */
    void ChooseFollowTarget(STarget& target, double probability, double follow_radius);
    void RefreshTarget(STarget& target);
    std::pair<double, double> PDControlToTarget(Real dx, Real dy);
    std::pair<double, double> RandomWalk(double mean_v, double std_v, double mean_omega, double std_omega);
    std::pair<double, double> ComputeGLJTarget(double stable_distance, double force);
    std::pair<double, double> LocalPathPlanning(double inflation_distance);
    void HandleProximityAvoidance();
    void ApplyTwist(double v, double omega);
};

#endif /* FISSION_FUSION_CONTROLLER_H */
