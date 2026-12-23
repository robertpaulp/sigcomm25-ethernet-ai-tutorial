#ifndef SIGCOMM_LB
#define SIGCOMM_LB

#include "uec_mp.h"
#include <cstddef>
#include <cstdint>
#include <deque>
#include <random>
#include <string>
#include <vector>

class SigcommLoadBalancing : public UecMultipath {
public:
    SigcommLoadBalancing(uint16_t no_of_paths, bool debug);
    void processEv(uint16_t path_id, PathFeedback feedback) override;
    uint16_t nextEntropy(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) override;
    void set_debug_tag(string debug_tag) override;
private:
    uint16_t no_of_paths;

    double alpha = 0.5;      // Learning rate
    double gamma = 0.5;      // Discount factor
    double tau = 0.7;        // Softmax temperature

    uint16_t current_state = 0;
    bool has_state = false;

    static constexpr std::size_t kMaxPendingPerPath = 4096;
    std::vector<std::deque<uint16_t>> pending_states;

    std::vector<std::vector<double>> q_table;
    std::mt19937 rng;

    uint16_t discretize_state(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) const;
    double compute_reward(PathFeedback feedback) const;
    uint16_t sample_softmax(uint16_t state);
};

#endif