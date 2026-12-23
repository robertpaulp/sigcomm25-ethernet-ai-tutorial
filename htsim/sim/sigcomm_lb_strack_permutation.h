#ifndef SIGCOMM_LB
#define SIGCOMM_LB

#include <cstdint>
#include <random>
#include <string>
#include <vector>
#include "uec_mp.h"

class SigcommLoadBalancing : public UecMultipath {
public:
    SigcommLoadBalancing(uint16_t no_of_paths, bool debug);
    void processEv(uint16_t path_id, PathFeedback feedback) override;
    uint16_t nextEntropy(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) override;
    void set_debug_tag(string debug_tag) override;

private:
    bool is_power_of_two(uint16_t n);

    uint16_t no_of_paths;
    uint16_t path_random = 0;
    uint16_t round_robin = 0;
    int32_t next_path_id = -1;

    std::vector<uint8_t> ecn_bitmap;
    std::vector<uint16_t> pathset;
    std::mt19937 rng;
};

#endif