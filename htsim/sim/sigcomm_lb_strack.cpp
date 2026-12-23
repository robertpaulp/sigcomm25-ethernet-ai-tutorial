#include "sigcomm_lb.h"

#include <algorithm>
#include <utility>

SigcommLoadBalancing::SigcommLoadBalancing(uint16_t no_of_paths, bool debug)
    : UecMultipath(debug),
      no_of_paths(no_of_paths),
      ecn_bitmap(no_of_paths, 0),
      round_robin(0),
      next_path_id(-1) {}

void SigcommLoadBalancing::set_debug_tag(string debug_tag) {
    _debug_tag = std::move(debug_tag);
}

void SigcommLoadBalancing::processEv(uint16_t path_id, PathFeedback feedback) {
    if (no_of_paths == 0) {
        return;
    }

    uint16_t idx = path_id % no_of_paths;
	bool good = (feedback == PATH_GOOD);

    if (good) {
        next_path_id = idx;
        ecn_bitmap[idx] = 0;
    } else {
        if (next_path_id == idx) {
            next_path_id = -1;
        }
        ecn_bitmap[idx] = 1;
    }
}

uint16_t SigcommLoadBalancing::nextEntropy(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) {
    if (no_of_paths == 0) {
        return 0;
    }

    if (next_path_id >= 0) {
        round_robin = static_cast<uint16_t>(next_path_id);
        next_path_id = -1;
        return round_robin;
    }

    uint64_t scaled = 2 * cur_cwnd_in_pkts;
    uint16_t paths = static_cast<uint16_t>(std::min<uint64_t>(no_of_paths, std::max<uint64_t>(8, scaled)));

    bool cleared_one = false;
    round_robin = static_cast<uint16_t>((round_robin + 1) % paths);

    for (uint16_t checked = 0; checked < paths && ecn_bitmap[round_robin] != 0; ++checked) {
        if (!cleared_one) {
            ecn_bitmap[round_robin] = 0;
            cleared_one = true;
        }
        round_robin = static_cast<uint16_t>((round_robin + 1) % paths);
    }

    return round_robin;
}