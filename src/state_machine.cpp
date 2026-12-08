#include "argos_controller/fission_fusion_controller.h"

#include <argos3/core/utility/logging/argos_log.h>

#include <cmath>
#include <iostream>
#include <limits>

/* Port of convergence_experment.cpp's update_state_convergence() /
 * execute_state_behavior_convergence(). Logic is kept 1:1 with the ROS
 * version; only the data sources changed (STarget/SNeighbor instead of
 * tf2 TransformStamped + Float64MultiArray RAB frames, GetSimTime() instead
 * of this->get_clock()->now()). */

CFissionFusionController::ERobotState CFissionFusionController::UpdateState(ERobotState state)
{
    switch (state)
    {
        case RANDOM_WALK:
        {
            ChooseFollowTarget(m_sTargetTransform, m_fPRandom, m_fFollowRange);

            if (m_sTargetTransform.status == STarget::NONE)
                return RANDOM_WALK;
            if (m_sTargetTransform.status == STarget::NON_FOLLOWER)
            {
                m_fStayStartSimTime = GetSimTime();
                m_fInitialGroupSize = -1.0;
                return STAY;
            }
            return FUSION;
        }

        case FUSION:
        {
            if (m_sTargetTransform.status != STarget::VALID)
                return RANDOM_WALK;

            double dx = m_sTargetTransform.dx;
            double dy = m_sTargetTransform.dy;
            double delta_distance = std::sqrt(dx * dx + dy * dy);

            if (delta_distance < 0.5)
            {
                m_fStayStartSimTime = GetSimTime();
                m_fInitialGroupSize = -1.0;
                m_sTargetTransform = STarget();
                return STAY;
            }

            if (m_bIsConCommunication)
            {
                auto it = m_mapNeighborById.find(m_sTargetTransform.id);
                if (it == m_mapNeighborById.end())
                {
                    // target occluded this tick (no RAB packet) -> stay in FUSION, keep trying
                    return FUSION;
                }

                double target_group_size = m_vecNeighbors[it->second].group_size;
                if (target_group_size < 0)
                    return FUSION;  // payload not valid yet

                if (target_group_size < (m_fDesiredSubgroupSize + m_fGroupsizeTolerance))
                    return FUSION;

                return RANDOM_WALK;
            }

            return FUSION;
        }

        case FISSION:
        {
            if (m_sFissionTransform.status != STarget::VALID)
            {
                if (m_vecNeighbors.empty())
                    return FISSION;

                double best_d2 = std::numeric_limits<double>::infinity();
                const SNeighbor* nearest = nullptr;
                for (const auto& n : m_vecNeighbors)
                {
                    if (n.d2 < best_d2)
                    {
                        best_d2 = n.d2;
                        nearest = &n;
                    }
                }
                if (!nearest)
                    return FISSION;

                m_sFissionTransform.status = STarget::VALID;
                m_sFissionTransform.id = nearest->id;
                m_sFissionTransform.dx = nearest->dx;
                m_sFissionTransform.dy = nearest->dy;
            }

            bool found = false;
            {
                auto it = m_mapNeighborById.find(m_sFissionTransform.id);
                if (it != m_mapNeighborById.end())
                {
                    const auto& n = m_vecNeighbors[it->second];
                    m_sFissionTransform.dx = n.dx;
                    m_sFissionTransform.dy = n.dy;
                    found = true;
                }
            }

            if (!found)
            {
                if (++m_nLostFissionTargetTicks < 5)
                    return FISSION;
                m_nLostFissionTargetTicks = 0;
                m_sFissionTransform = STarget();
                return RANDOM_WALK;
            }
            m_nLostFissionTargetTicks = 0;

            double dx = m_sFissionTransform.dx;
            double dy = m_sFissionTransform.dy;
            double distance = std::sqrt(dx * dx + dy * dy);

            if (distance > m_fFissionDistance)
            {
                m_sFissionTransform = STarget();
                return RANDOM_WALK;
            }
            return FISSION;
        }

        case STAY:
        {
            double actual_group_size = std::round(m_fEstimatedGroupSize);
            double sim_time = GetSimTime();

            if (sim_time - m_fMaintainStateStartSimTime < 0.5)
            {
                m_sTargetTransform = STarget();
                return STAY;
            }

            if (actual_group_size < m_fDesiredSubgroupSize + m_fGroupsizeTolerance)
            {
                /* actual_group_size is a noisy K-gossip estimate (measured:
                 * ticks up roughly every 8-11s, often lingering for several
                 * seconds before reverting), so an un-debounced "any single
                 * tick above baseline resets the clock" rule never lets the
                 * patience timer accumulate the tens of seconds it needs --
                 * the baseline is only allowed to ratchet up once a higher
                 * reading has held for m_nIncreaseDebounceTicks consecutive
                 * ticks running; until then it stays put, so genuine noise
                 * blips (which revert before the threshold) can't touch it. */
                if (actual_group_size > m_fInitialGroupSize)
                {
                    m_nIncreaseConsecutiveCount++;
                    if (m_nIncreaseConsecutiveCount >= m_nIncreaseDebounceTicks)
                    {
                        m_fStayStartSimTime = sim_time;
                        m_nFissionConsecutiveCount = 0;
                        m_nIncreaseConsecutiveCount = 0;
                        m_fInitialGroupSize = actual_group_size;
                    }
                }
                else
                {
                    m_nIncreaseConsecutiveCount = 0;
                }

                double d_minus = std::max(0.0, (m_fDesiredSubgroupSize - actual_group_size) / m_fDesiredSubgroupSize);
                double T = std::max(0.0, m_fTMax * (1.0 - m_fAlpha * d_minus));

                if (sim_time - m_fStayStartSimTime > T)
                {
                    m_nFissionConsecutiveCount++;
                    if (m_nFissionConsecutiveCount >= FISSION_CONSECUTIVE_THRESHOLD)
                    {
                        m_nFissionConsecutiveCount = 0;
                        m_sFissionTransform = STarget();
                        return FISSION;
                    }
                }
                else
                {
                    m_nFissionConsecutiveCount = 0;
                }

                m_sTargetTransform = STarget();
                m_nLargerConsecutiveCount = 0;
                return STAY;
            }
            else if (actual_group_size > m_fDesiredSubgroupSize + m_fGroupsizeTolerance)
            {
                m_nFissionConsecutiveCount = 0;
                m_nLargerConsecutiveCount++;
                if (m_nLargerConsecutiveCount >= FISSION_CONSECUTIVE_THRESHOLD)
                {
                    double d_plus = std::max(0.0, (actual_group_size - m_fDesiredSubgroupSize) / m_fDesiredSubgroupSize);
                    double split_probability = std::min(1.0, m_fBeta * d_plus);
                    double follow_probability = 1.0 - split_probability;

                    ChooseFollowTarget(m_sTargetTransform, follow_probability, m_fFollowRange);
                    if (m_sTargetTransform.status == STarget::NON_FOLLOWER)
                    {
                        m_sFissionTransform = STarget();
                        m_nFissionConsecutiveCount = 0;
                        m_nLargerConsecutiveCount = 0;
                        return FISSION;
                    }
                    m_nLargerConsecutiveCount = 0;
                    m_sTargetTransform = STarget();
                    m_fMaintainStateStartSimTime = sim_time;
                    return STAY;
                }
                m_sTargetTransform = STarget();
                return STAY;
            }
            else
            {
                m_nFissionConsecutiveCount = 0;
                m_nLargerConsecutiveCount = 0;
                m_fStayStartSimTime = sim_time;
                m_fInitialGroupSize = -1.0;
                m_sTargetTransform = STarget();
                return STAY;
            }
        }

        default:
            return RANDOM_WALK;
    }
}

void CFissionFusionController::ExecuteStateBehavior(ERobotState state)
{
    switch (state)
    {
        case RANDOM_WALK:
        {
            m_sTargetTransform = STarget();

            auto [v, omega] = RandomWalk(/*mean_v=*/1.0, /*std_v=*/0.5, /*mean_omega=*/0.0, /*std_omega=*/0.5);

            // kLocalPathPlanningDistance is set a bit beyond the fixed
            // radio_range=1.0 (simple_radios medium, see convergence_native*.argos)
            // so a robot starts steering around a neighbor slightly before
            // that neighbor would drop out of gossip range, not only once
            // already crowding it.
            //
            // Avoidance only overrides omega, keeping v from RandomWalk as-is --
            // routing (ax,ay) through PDControlToTarget used to zero v outright
            // whenever the avoidance angle was >45 deg off heading, which inside
            // a dense cluster (nearest-neighbor identity flips tick to tick) made
            // the robot spend nearly all its time turning in place instead of
            // actually moving away.
            auto [ax, ay] = LocalPathPlanning(kLocalPathPlanningDistance);
            if (ax != 0.0 || ay != 0.0)
                omega = m_fKpAngle * std::atan2(ay, ax);
            ApplyTwist(v, omega);
            break;
        }

        case FUSION:
        {
            RefreshTarget(m_sTargetTransform);

            double v = 0.0, omega = 0.0;
            if (m_sTargetTransform.status == STarget::VALID)
            {
                auto cmd = PDControlToTarget(m_sTargetTransform.dx, m_sTargetTransform.dy);
                v = cmd.first;
                omega = cmd.second;
            }
            ApplyTwist(v, omega);
            break;
        }

        case FISSION:
        {
            /* LocalPathPlanning re-added here (previously reverted because
             * routing its output through PDControlToTarget made the robot
             * spend nearly all its time turning in place -- see the
             * RANDOM_WALK case above for why). With that fixed (avoidance
             * only overrides omega, v keeps coming from RandomWalk), a
             * fissioning robot can actually steer around ex-groupmates
             * instead of wandering back into them, without losing forward
             * progress while doing so. HandleProximityAvoidance() still
             * runs every tick regardless of state, so basic collision
             * safety remains independent of this. */
            m_sTargetTransform = STarget();
            auto [v, omega] = RandomWalk(/*mean_v=*/1.0, /*std_v=*/0.5, /*mean_omega=*/0.0, /*std_omega=*/0.05);
            auto [ax, ay] = LocalPathPlanning(kLocalPathPlanningDistance);
            if (ax != 0.0 || ay != 0.0)
                omega = m_fKpAngle * std::atan2(ay, ax);
            ApplyTwist(v, omega);
            break;
        }

        case STAY:
        {
            m_sTargetTransform = STarget();
            auto [fx, fy] = ComputeGLJTarget(0.5, 1.0);
            auto [v, omega] = PDControlToTarget(fx, fy);
            ApplyTwist(v, omega);
            break;
        }

        default:
        {
            LOGERR << "[" << m_strName << "] No state, default RANDOM_WALK" << std::endl;
            m_eState = RANDOM_WALK;
        }
    }
}
