#include "sigcomm_lb.h"
#include <cmath>
#include <algorithm>

const uint16_t num_states = 4;

SigcommLoadBalancing::SigcommLoadBalancing(uint16_t no_of_paths, bool debug)
    : UecMultipath(debug),
	  no_of_paths(no_of_paths),
	  pending_states(no_of_paths),
	  q_table(num_states, std::vector<double>(no_of_paths, 0.0)),
      rng{std::random_device{}()} {
}

void SigcommLoadBalancing::set_debug_tag(string debug_tag) {
    _debug_tag = std::move(debug_tag);
}

uint16_t SigcommLoadBalancing::discretize_state(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) const {
    (void)seq_sent;
    if (cur_cwnd_in_pkts < 16) {
        return 0;
    }
    if (cur_cwnd_in_pkts < 64) {
        return 1;
    }
    if (cur_cwnd_in_pkts < 256) {
        return 2;
    }
    return 3;
}

double SigcommLoadBalancing::compute_reward(PathFeedback feedback) const {
    switch (feedback) {
        case PATH_GOOD:
            return 1.0;
        case PATH_ECN:
            return -0.5;
        case PATH_NACK:
            return -2.0;
        case PATH_TIMEOUT:
            return -5.0;
        default:
            return 0.0;
    }
}

uint16_t SigcommLoadBalancing::sample_softmax(uint16_t state) {
    const auto& q_row = q_table[state];
    double max_q = *std::max_element(q_row.begin(), q_row.end());

    std::vector<double> weights(no_of_paths, 0.0);
    double sum_w = 0.0;
    double safe_tau = std::max(tau, 1e-6);

    for (uint16_t i = 0; i < no_of_paths; ++i) {
        weights[i] = std::exp((q_row[i] - max_q) / safe_tau);
        sum_w += weights[i];
    }

    std::uniform_real_distribution<double> dist(0.0, sum_w);
    double r = dist(rng);
    double cumulative = 0.0;

    for (uint16_t i = 0; i < no_of_paths; ++i) {
        cumulative += weights[i];
        if (r <= cumulative) {
            return i;
        }
    }
    return static_cast<uint16_t>(no_of_paths - 1);
}

void SigcommLoadBalancing::processEv(uint16_t path_id, PathFeedback feedback) {
    if (no_of_paths == 0 || !has_state) {
        return;
    }

    uint16_t action = static_cast<uint16_t>(path_id % no_of_paths);
    auto& queue = pending_states[action];
    if (queue.empty()) {
        return;
    }

    uint16_t state = queue.front();
    queue.pop_front();

    uint16_t next_state = current_state;
    double reward = compute_reward(feedback);

    const auto& next_q = q_table[next_state];
    double max_next_q = *std::max_element(next_q.begin(), next_q.end());

    double& q_sa = q_table[state][action];
    double td_target = reward + gamma * max_next_q;
    q_sa = q_sa + alpha * (td_target - q_sa);
}

uint16_t SigcommLoadBalancing::nextEntropy(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) {
    if (no_of_paths == 0) {
        return 0;
    }

    uint16_t state = discretize_state(seq_sent, cur_cwnd_in_pkts);
    uint16_t action = sample_softmax(state);

    current_state = state;
    has_state = true;

    auto& queue = pending_states[action];
    if (queue.size() >= kMaxPendingPerPath) {
        queue.pop_front();
    }
    queue.push_back(state);

    return action;
}