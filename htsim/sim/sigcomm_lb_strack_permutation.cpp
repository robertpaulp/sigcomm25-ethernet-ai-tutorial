#include "sigcomm_lb.h"

#include <algorithm>
#include <numeric>
#include <utility>

SigcommLoadBalancing::SigcommLoadBalancing(uint16_t no_of_paths, bool debug)
    : UecMultipath(debug),
      no_of_paths(no_of_paths),
      ecn_bitmap(no_of_paths, 0),
      pathset(no_of_paths),
      rng(std::random_device{}()) {
    if (no_of_paths > 0 && is_power_of_two(no_of_paths)) {
        path_random = static_cast<uint16_t>(rng() & ~(no_of_paths - 1));
    }

    std::iota(pathset.begin(), pathset.end(), 0);
    std::shuffle(pathset.begin(), pathset.end(), rng);
}

bool SigcommLoadBalancing::is_power_of_two(uint16_t n) {
	if (n == 0) {
		return false;
	}

	while (n > 1) {
		if (n % 2 != 0) {
			return false;
		}
		n /= 2;
	}
	return true;
}

void SigcommLoadBalancing::set_debug_tag(string debug_tag) {
    _debug_tag = std::move(debug_tag);
}

void SigcommLoadBalancing::processEv(uint16_t path_id, PathFeedback feedback) {
    if (no_of_paths == 0) {
        return;
    }

    uint16_t idx = path_id % no_of_paths;
    bool good = (feedback == PATH_GOOD);

    ecn_bitmap[idx] = good ? 0 : 1;
    if (good) {
        next_path_id = idx;
    } else if (next_path_id == idx) {
        next_path_id = -1;
    }
}

uint16_t SigcommLoadBalancing::nextEntropy(uint64_t seq_sent, uint64_t cur_cwnd_in_pkts) {
    if (no_of_paths == 0) {
        return 0;
    }

    if (next_path_id >= 0) {
        uint16_t chosen = static_cast<uint16_t>(next_path_id);
        next_path_id = -1;
        return chosen | path_random;
    }

    uint64_t scaled = 2 * cur_cwnd_in_pkts;
    uint16_t paths = static_cast<uint16_t>(std::min<uint64_t>(no_of_paths, std::max<uint64_t>(8, scaled)));

    bool cleared_one = false;
    round_robin = static_cast<uint16_t>((round_robin + 1) % paths);
    if (round_robin == 0) std::shuffle(pathset.begin(), pathset.end(), rng);

    for (uint16_t checked = 0; checked < paths && ecn_bitmap[pathset[round_robin]] != 0; ++checked) {
        if (!cleared_one) {
            ecn_bitmap[pathset[round_robin]] = 0;
            cleared_one = true;
        }
        round_robin = static_cast<uint16_t>((round_robin + 1) % paths);
        if (round_robin == 0) std::shuffle(pathset.begin(), pathset.end(), rng);
    }

    return pathset[round_robin] | path_random;
}