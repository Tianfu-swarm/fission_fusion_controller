#include "argos_controller/fission_fusion_controller.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

/* Port of the shared geometry/motion helpers from SFFM.cpp that the
 * convergence-experiment state machine actually calls. All RNG use goes
 * through the per-instance m_cRNG member (see header comment on
 * m_nLostFissionTargetTicks for why the original's function-local `static`
 * generators would be unsafe to port as-is into one shared process). */

void CFissionFusionController::ChooseFollowTarget(STarget& target, double probability, double follow_radius)
{
    target = STarget();
    target.status = STarget::NONE;

    std::uniform_real_distribution<double> dist01(0.0, 1.0);
    if (dist01(m_cRNG) > probability)
    {
        target.status = STarget::NON_FOLLOWER;
        return;
    }

    const double r2 = follow_radius * follow_radius;
    std::vector<const SNeighbor*> candidates;
    candidates.reserve(m_vecNeighbors.size());

    for (const auto& n : m_vecNeighbors)
    {
        if (n.d2 > r2)
            continue;

        if (m_bIsMinCommunication || m_bIsConCommunication)
        {
            if (n.group_size < 0)
                continue;  // no valid payload yet
            if (n.group_size >= m_fDesiredSubgroupSize + m_fGroupsizeTolerance)
                continue;
        }
        candidates.push_back(&n);
    }

    if (!candidates.empty())
    {
        std::uniform_int_distribution<size_t> pick(0, candidates.size() - 1);
        const SNeighbor* chosen = candidates[pick(m_cRNG)];
        target.status = STarget::VALID;
        target.id = chosen->id;
        target.dx = chosen->dx;
        target.dy = chosen->dy;
    }
    else
    {
        target.status = STarget::NONE;
    }
}

void CFissionFusionController::RefreshTarget(STarget& target)
{
    if (target.status != STarget::VALID)
    {
        m_nLostTargetCount = 0;
        return;
    }

    auto it = m_mapNeighborById.find(target.id);
    if (it != m_mapNeighborById.end())
    {
        const auto& n = m_vecNeighbors[it->second];
        target.dx = n.dx;
        target.dy = n.dy;
        m_nLostTargetCount = 0;
        return;
    }

    if (++m_nLostTargetCount >= 10)
    {
        target = STarget();
        target.status = STarget::NONE;
        m_nLostTargetCount = 0;
    }
}

std::pair<double, double> CFissionFusionController::PDControlToTarget(Real dx, Real dy)
{
    double distance = std::sqrt(dx * dx + dy * dy);
    double angle_error = std::atan2(dy, dx);

    if (angle_error > M_PI)
        angle_error -= 2 * M_PI;
    else if (angle_error < -M_PI)
        angle_error += 2 * M_PI;

    double sim_time = GetSimTime();
    double dt = sim_time - m_fPrevPDSimTime;
    const double min_dt = 1e-3;
    if (dt < min_dt)
        dt = min_dt;
    m_fPrevPDSimTime = sim_time;

    double distance_error_rate = (distance - m_fPrevDistanceError) / dt;
    double angle_error_rate = (angle_error - m_fPrevAngleError) / dt;

    double v = m_fKpDistance * distance + m_fKdDistance * distance_error_rate;
    double omega = m_fKpAngle * angle_error + m_fKdAngle * angle_error_rate;

    if (std::fabs(angle_error) > M_PI / 4.0)
        v = 0.0;

    if (distance < 0.05)
    {
        v = 0.0;
        omega = 0.0;
    }

    v = std::clamp(v, -m_fMaxVelocity, m_fMaxVelocity);
    omega = std::clamp(omega, -m_fMaxOmega, m_fMaxOmega);

    m_fPrevDistanceError = distance;
    m_fPrevAngleError = angle_error;

    return {v, omega};
}

std::pair<double, double> CFissionFusionController::RandomWalk(double mean_v, double std_v, double mean_omega,
                                                                 double std_omega)
{
    std::normal_distribution<double> dist_v(mean_v, std_v);
    std::normal_distribution<double> dist_omega(mean_omega, std_omega);

    double v = std::max(0.0, dist_v(m_cRNG));
    double omega = dist_omega(m_cRNG);

    return {v, omega};
}

std::pair<double, double> CFissionFusionController::ComputeGLJTarget(double stable_distance, double force)
{
    const int max_neighbors = 8;
    double sigma = stable_distance, epsilon = 0.2;
    double effective_range = m_fFollowRange / 2.0;
    double max_force = force;

    double fx_total = 0.0, fy_total = 0.0;

    if (m_fFissionSign == 1.0)
    {
        sigma = 0.5;
        epsilon = 1.0;
        effective_range = 10.0 * sigma;

        for (const auto& n : m_vecNeighbors)
        {
            if (n.fission_sign != 1.0)
                continue;
            if (n.d2 < 1e-10)
                continue;
            if (effective_range > 0 && n.d2 >= effective_range * effective_range)
                continue;

            const double d = std::sqrt(n.d2);
            const double inv_d = 1.0 / d;
            const double inv_d2 = inv_d * inv_d;
            const double inv_d4 = inv_d2 * inv_d2;
            const double sigma2 = sigma * sigma;
            const double sigma4 = sigma2 * sigma2;
            const double f_mag = -epsilon * (sigma4 * inv_d4 * inv_d - sigma2 * inv_d2 * inv_d);
            fx_total += f_mag * (n.dx * inv_d);
            fy_total += f_mag * (n.dy * inv_d);
        }
    }
    else
    {
        struct SNode
        {
            double d2, dx, dy;
        };
        const int K = std::max(0, max_neighbors);
        std::vector<SNode> heap;
        heap.reserve(K);

        for (const auto& n : m_vecNeighbors)
        {
            if (n.d2 < 1e-8)
                continue;
            if (effective_range > 0 && n.d2 >= effective_range * effective_range)
                continue;

            if (static_cast<int>(heap.size()) < K)
            {
                heap.push_back({n.d2, n.dx, n.dy});
                if (static_cast<int>(heap.size()) == K)
                    std::make_heap(heap.begin(), heap.end(), [](const SNode& a, const SNode& b) { return a.d2 < b.d2; });
            }
            else if (K > 0 && n.d2 < heap.front().d2)
            {
                std::pop_heap(heap.begin(), heap.end(), [](const SNode& a, const SNode& b) { return a.d2 < b.d2; });
                heap.back() = {n.d2, n.dx, n.dy};
                std::push_heap(heap.begin(), heap.end(), [](const SNode& a, const SNode& b) { return a.d2 < b.d2; });
            }
        }

        const double sigma2 = sigma * sigma;
        const double sigma4 = sigma2 * sigma2;
        for (const auto& node : heap)
        {
            const double d = std::sqrt(node.d2);
            const double inv_d = 1.0 / d;
            const double inv_d2 = inv_d * inv_d;
            const double inv_d4 = inv_d2 * inv_d2;
            const double f_mag = -epsilon * (sigma4 * inv_d4 * inv_d - sigma2 * inv_d2 * inv_d);
            fx_total += f_mag * (node.dx * inv_d);
            fy_total += f_mag * (node.dy * inv_d);
        }

        // repulsion band
        // Long-range repulsion band scales with desired_subgroup_size (sqrt,
        // same density-preserving convention used for arena sizing
        // elsewhere): a bigger target group needs more physical room per
        // member to avoid overcrowding, so the "keep your distance" zone
        // should widen along with it. 14.0 is the reference desired_size
        // the original (unscaled) 0.5/0.6 band was tuned against, so this
        // is a no-op there and only stretches the band for larger targets.
        const double repulse_reference_desired_size = 14.0;
        double repulse_scale = std::sqrt(m_fDesiredSubgroupSize / repulse_reference_desired_size);
        // Never let the band's near edge shrink below kMinRepulseRangeMin --
        // clamp the scale factor itself (not the individual range outputs)
        // so range_min/range_max keep their proportional shape even once
        // floored.
        const double min_scale_for_floor = kMinRepulseRangeMin / (m_fFollowRange / 2.0);
        repulse_scale = std::max(repulse_scale, min_scale_for_floor);
        double repulse_range_min = (m_fFollowRange / 2.0) * repulse_scale;
        double repulse_range_max = (m_fFollowRange * 0.6) * repulse_scale;
        double repulse_force = 0.02;

        for (const auto& n : m_vecNeighbors)
        {
            if (n.d2 < 1e-8)
                continue;
            const double d = std::sqrt(n.d2);
            if (d <= repulse_range_min || d >= repulse_range_max)
                continue;
            fx_total -= repulse_force * (n.dx / d);
            fy_total -= repulse_force * (n.dy / d);
        }
    }

    const double mag = std::hypot(fx_total, fy_total);
    if (mag > max_force)
    {
        const double s = max_force / mag;
        fx_total *= s;
        fy_total *= s;
    }
    if (mag < 1e-3)
    {
        fx_total = 0.0;
        fy_total = 0.0;
    }

    return {fx_total, fy_total};
}

std::pair<double, double> CFissionFusionController::LocalPathPlanning(double inflation_distance)
{
    const double offset_angle = 50.0 * M_PI / 180.0;
    const double factor = inflation_distance;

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

    if (nearest && best_d2 < factor * factor)
    {
        const double dx = nearest->dx, dy = nearest->dy;
        const double angle_to_other = std::atan2(dy, dx);

        const double tangent_left = angle_to_other + M_PI_2;
        const double tangent_right = angle_to_other - M_PI_2;

        const double cos_left = std::cos(tangent_left);
        const double cos_right = std::cos(tangent_right);

        const double tangent_angle = (cos_left > cos_right) ? (tangent_left + offset_angle) : (tangent_right - offset_angle);

        const double avoid_step = 0.5;
        return {avoid_step * std::cos(tangent_angle), avoid_step * std::sin(tangent_angle)};
    }

    return {0.0, 0.0};
}
