#include "argos_controller/fission_fusion_controller.h"

#include <argos3/core/utility/datatypes/byte_array.h>
#include <argos3/core/utility/logging/argos_log.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>

#if defined(__linux__)
#include <endian.h>
#else
#include <arpa/inet.h>
inline uint64_t be64toh(uint64_t x)
{
    return __builtin_bswap64(x);
}
inline uint32_t be32toh(uint32_t x)
{
    return __builtin_bswap32(x);
}
#endif

/* Port of extrema_propagation.cpp. The distributed group-size estimator
 * itself (Exp(1) vectors, pointwise-min gossip, N_hat = (K-1)/sum(x)) is
 * unchanged; only the transport changed from a ROS Float64MultiArray topic
 * to ARGoS's own CCI_SimpleRadiosActuator/Sensor ("wifi" medium) directly --
 * which is what the ROS bridge was *already* using under the hood (see the
 * research notes this port is based on), so this is a transport swap, not a
 * reimplementation of the algorithm. */

namespace
{
/* ARGoS's CByteArray does NOT store a double as a raw 8-byte IEEE-754 bit
 * pattern: operator<<(double) decomposes it into a mantissa (int64, network
 * byte order) + exponent (int32, network byte order) = 12 bytes total. The
 * native operator>>(double&) reconstructs it but erases from the FRONT of
 * the array on every call (O(n) per call -> O(n^2) to drain a K=8000-double
 * message one double at a time). This decodes the same format non-
 * destructively at an explicit offset, making a full drain O(n). Copied
 * byte-for-byte from the argos3_ros_bridge implementation this replaces
 * (there verified via round-trip test against the real operator>>). */
constexpr size_t kArgosDoubleWireSize = sizeof(int64_t) + sizeof(int32_t);  // 12 bytes

double DecodeArgosDoubleAt(const UInt8* raw, size_t offset)
{
    constexpr int64_t kMaxMantissa = 9223372036854775806LL;

    uint64_t rawMantissa;
    std::memcpy(&rawMantissa, raw + offset, sizeof(rawMantissa));
    int64_t nMantissa = static_cast<int64_t>(be64toh(rawMantissa));

    uint32_t rawExponent;
    std::memcpy(&rawExponent, raw + offset + sizeof(rawMantissa), sizeof(rawExponent));
    int32_t nExponent = static_cast<int32_t>(be32toh(rawExponent));

    if (nMantissa == 0)
        return 0.0;

    double significand = (static_cast<double>(llabs(nMantissa) - 1) / static_cast<double>(kMaxMantissa)) / 2.0 + 0.5;
    double val = std::ldexp(significand, nExponent);
    if (nMantissa < 0)
        val = -val;
    return val;
}
}  // namespace

void CFissionFusionController::InitializeVector()
{
    std::exponential_distribution<double> exp_dist(1.0);
    m_vecX.resize(static_cast<size_t>(m_nK));
    for (int i = 0; i < m_nK; ++i)
        m_vecX[static_cast<size_t>(i)] = exp_dist(m_cRNG);
}

double CFissionFusionController::EstimateGroupSizeExtrema() const
{
    double sum = 0.0;
    for (double v : m_vecX)
        sum += v;
    return (m_nK - 1) / sum;
}

void CFissionFusionController::BroadcastVector()
{
    auto& ifs = m_pcRadioA->GetInterfaces();
    ifs[0].Messages.clear();

    for (double v : m_vecX)
    {
        if (v <= 0.0)
        {
            LOGERR << "[" << m_strName << "] WARNING: x value " << v << " (<=0) -- possible data corruption, skipping broadcast"
                   << std::endl;
            return;
        }
    }

    CByteArray buf;
    buf << static_cast<double>(m_nCurrentRoundId);
    buf << static_cast<double>(m_nId);
    for (double v : m_vecX)
        buf << v;

    ifs[0].Messages.push_back(buf);
}

CFissionFusionController::SReceiveStatus CFissionFusionController::ProcessIncomingVectors()
{
    SReceiveStatus status;

    const auto& ifs = m_pcRadioS->GetInterfaces();
    if (ifs.empty())
        return status;

    const size_t stride = static_cast<size_t>(m_nK) + 2;  // [round_id, sender_id, x[0..K-1]]

    bool any_recv_cur_round = false;
    bool x_changed = false;

    for (const auto& msg : ifs[0].Messages)
    {
        const size_t n_doubles = msg.Size() / kArgosDoubleWireSize;
        if (n_doubles != stride)
            continue;  // malformed/partial message, ignore defensively

        const UInt8* raw = msg.ToCArray();

        const int received_round = static_cast<int>(DecodeArgosDoubleAt(raw, 0));
        const int sender_id = static_cast<int>(DecodeArgosDoubleAt(raw, kArgosDoubleWireSize));

        if (received_round > m_nCurrentRoundId)
        {
            if (!status.should_sync_round || received_round > status.sync_to_round)
            {
                status.should_sync_round = true;
                status.sync_to_round = received_round;
            }
            continue;
        }
        if (received_round != m_nCurrentRoundId)
            continue;

        // Single decode pass instead of two: validity-check and stash each
        // decoded value into a reusable scratch buffer as we go (so an
        // invalid neighbor is still rejected whole -- same all-or-nothing
        // semantics as before -- but a valid one doesn't pay for
        // DecodeArgosDoubleAt, the expensive part, twice). The merge pass
        // below only does cheap double comparisons against already-decoded
        // values.
        if (m_vecDecodeScratch.size() != static_cast<size_t>(m_nK))
            m_vecDecodeScratch.resize(static_cast<size_t>(m_nK));

        bool neighbor_ok = true;
        for (int k = 0; k < m_nK; ++k)
        {
            const double v = DecodeArgosDoubleAt(raw, (2 + static_cast<size_t>(k)) * kArgosDoubleWireSize);
            if (!(std::isfinite(v) && v > 0.0))
            {
                neighbor_ok = false;
                break;
            }
            m_vecDecodeScratch[static_cast<size_t>(k)] = v;
        }
        if (!neighbor_ok)
            continue;

        any_recv_cur_round = true;
        m_setCurrentRoundContributors.insert(sender_id);

        for (int k = 0; k < m_nK; ++k)
        {
            const double v = m_vecDecodeScratch[static_cast<size_t>(k)];
            if (v < m_vecX[static_cast<size_t>(k)])
            {
                m_vecX[static_cast<size_t>(k)] = v;
                x_changed = true;
            }
        }
    }

    status.received_any_neighbor_in_current_round = any_recv_cur_round;
    status.x_updated = x_changed;
    return status;
}

double CFissionFusionController::ExtremaPropagation()
{
    const double epsilon = 1e-3;

    if (m_vecX.empty())
    {
        InitializeVector();
        m_nPropagationHops = 0;
        m_dNHistory.clear();
        m_bHasStartedConvergence = false;
        m_setCurrentRoundContributors.clear();
    }

    BroadcastVector();
    SReceiveStatus status = ProcessIncomingVectors();

    double N = EstimateGroupSizeExtrema();

    m_dNHistory.push_back(N);
    if (m_dNHistory.size() > m_nStabilityWindow)
        m_dNHistory.pop_front();

    if (!m_bHasStartedConvergence && m_dNHistory.size() >= static_cast<size_t>(m_nEarlyConvergeWindow))
    {
        bool early_converged = true;
        for (size_t i = 1; i < static_cast<size_t>(m_nEarlyConvergeWindow); ++i)
        {
            if (std::abs(m_dNHistory[i] - m_dNHistory[i - 1]) > epsilon)
            {
                early_converged = false;
                break;
            }
        }
        if (early_converged)
            m_bHasStartedConvergence = true;
    }

    if (status.should_sync_round && status.sync_to_round > m_nCurrentRoundId && m_bHasStartedConvergence)
    {
        m_nCurrentRoundId = status.sync_to_round;
        InitializeVector();
        m_bHasStartedConvergence = false;
        m_nPropagationHops = 0;
        m_dNHistory.clear();
        m_setCurrentRoundContributors.clear();
        return N;
    }

    const int no_msg_threshold = 3;

    if (status.received_any_neighbor_in_current_round)
    {
        if (status.x_updated)
            m_nPropagationHops = 0;
        else
            m_nPropagationHops++;
    }
    else
    {
        m_nNoMessageSteps++;
        if (m_nNoMessageSteps >= no_msg_threshold)
        {
            m_nPropagationHops++;
            m_nNoMessageSteps = 0;
        }
    }

    bool stable = false;
    if (m_dNHistory.size() == m_nStabilityWindow)
    {
        stable = true;
        for (size_t i = 1; i < m_dNHistory.size(); ++i)
        {
            if (std::abs(m_dNHistory[i] - m_dNHistory[i - 1]) > epsilon)
            {
                stable = false;
                break;
            }
        }
    }

    if (stable && m_nPropagationHops >= m_nRequiredPropagationHops)
    {
        if (m_nRoundGraceTicksRemaining < 0)
        {
            std::uniform_int_distribution<int> grace_dist(0, 3);
            m_nRoundGraceTicksRemaining = grace_dist(m_cRNG);
        }

        if (m_nRoundGraceTicksRemaining > 0)
        {
            m_nRoundGraceTicksRemaining--;
            return -1;
        }
        m_nRoundGraceTicksRemaining = -1;

        m_bHasStartedConvergence = false;
        m_nCurrentRoundId++;
        m_vecX.clear();
        m_setCurrentRoundContributors.clear();
        return N;
    }

    m_nRoundGraceTicksRemaining = -1;
    return -1;
}

double CFissionFusionController::SmoothedEstimateWithWindow(double new_estimate, size_t window, double decay)
{
    m_dSmoothHistory.push_back(new_estimate);

    double weighted_sum = 0.0, weight_total = 0.0;
    size_t n = m_dSmoothHistory.size();
    size_t start = (n >= window) ? n - window : 0;

    for (size_t i = start; i < n; ++i)
    {
        double weight = std::pow(decay, n - i - 1);
        weighted_sum += weight * m_dSmoothHistory[i];
        weight_total += weight;
    }
    return weighted_sum / weight_total;
}
