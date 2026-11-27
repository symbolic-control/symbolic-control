#include <cuda_runtime.h>
#include "device.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace symbolic::thermal::gpu {
namespace {

void check(cudaError_t error, const char* operation) {
    if (error != cudaSuccess)
        throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(error));
}

template<class T> class Buffer {
public:
    explicit Buffer(std::size_t count) {
        if (count > std::numeric_limits<std::size_t>::max() / sizeof(T))
            throw std::length_error("CUDA buffer size overflow");
        check(cudaMalloc(reinterpret_cast<void**>(&data), count * sizeof(T)), "cudaMalloc");
    }
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    ~Buffer() { cudaFree(data); }
    T* data = nullptr;
};

template<class Entry>
__global__ void predecessor(Grid grid, const std::uint32_t* current, std::uint32_t* next,
                            Entry* policy, unsigned* changed) {
    const unsigned lane = threadIdx.x % 32;
    const auto warp = (static_cast<std::uint64_t>(blockIdx.x) * blockDim.x + threadIdx.x) / 32;
    const auto warp_stride = static_cast<std::uint64_t>(gridDim.x) * blockDim.x / 32;
    for (auto word = warp; word <= grid.states / 32; word += warp_stride) {
        const auto state = word * 32 + lane;
        unsigned witness = 0;
        if (state <= grid.states) {
            witness = first_command(grid, state, current);
            policy[state] = static_cast<Entry>(witness);
        }
        const unsigned kept = __ballot_sync(0xffffffffu, witness != 0);
        if (lane == 0) {
            next[word] = kept;
            if (kept != current[word]) atomicExch(changed, 1u);
        }
    }
}

template<class Entry>
unsigned run(const Grid& grid, const std::uint64_t* safe, Record record, void* context) {
    const std::size_t words = grid.states / 32 + 1;
    Buffer<std::uint32_t> first(words), second(words);
    Buffer<Entry> policy(grid.states + 1);
    Buffer<unsigned> flag(1);
    // Convert the two halves explicitly, including an incomplete final word.
    {
        std::vector<std::uint32_t> initial(words);
        for (std::size_t i = 0; i < words; ++i)
            initial[i] = static_cast<std::uint32_t>(safe[i / 2] >> (32 * (i % 2)));
        check(cudaMemcpy(first.data, initial.data(), words * sizeof(initial[0]),
                         cudaMemcpyHostToDevice), "upload safe set");
    }
    int device, multiprocessors;
    check(cudaGetDevice(&device), "cudaGetDevice");
    check(cudaDeviceGetAttribute(&multiprocessors, cudaDevAttrMultiProcessorCount, device),
          "query GPU multiprocessors");
    constexpr unsigned threads = 128;
    const auto blocks = static_cast<unsigned>(
        std::min<std::uint64_t>(grid.states / threads + 1, 16u * multiprocessors));
    auto current = first.data;
    auto next = second.data;
    unsigned changed, passes = 0;
    do {
        check(cudaMemset(flag.data, 0, sizeof(changed)), "reset convergence flag");
        predecessor<<<blocks, threads>>>(grid, current, next, policy.data, flag.data);
        check(cudaGetLastError(), "launch CUDA predecessor");
        // This blocking copy waits for all blocks before the next pass.
        check(cudaMemcpy(&changed, flag.data, sizeof(changed), cudaMemcpyDeviceToHost),
              "finish CUDA predecessor pass");
        std::swap(current, next);
        ++passes;
    } while (changed);

    std::vector<Entry> chunk(std::min<std::uint64_t>(grid.states, 65536));
    for (std::uint64_t state = 1; state <= grid.states;) {
        const auto count = std::min<std::uint64_t>(chunk.size(), grid.states - state + 1);
        check(cudaMemcpy(chunk.data(), policy.data + state, count * sizeof(Entry),
                         cudaMemcpyDeviceToHost), "download converged policy");
        for (std::size_t i = 0; i < count; ++i) {
            if (chunk[i]) record(context, state + i, chunk[i]);
        }
        state += count;
    }
    return passes;
}
} // namespace

void check_capacity(const Grid& grid) {
    std::size_t available, total;
    check(cudaMemGetInfo(&available, &total), "query CUDA memory");
    const unsigned bytes_per_command = grid.command_count <= UINT8_MAX ? 1 :
                                       grid.command_count <= UINT16_MAX ? 2 : 4;
    const auto fixed = 2 * (grid.states / 32 + 1) * sizeof(std::uint32_t) + sizeof(unsigned);
    if (available < fixed || grid.states + 1 > (available - fixed) / bytes_per_command)
        throw std::runtime_error("Insufficient GPU memory for both domain bitsets and the dense policy");
}

unsigned solve(const Grid& grid, const std::uint64_t* safe, Record record, void* context) {
    if (grid.command_count <= UINT8_MAX) return run<std::uint8_t>(grid, safe, record, context);
    if (grid.command_count <= UINT16_MAX) return run<std::uint16_t>(grid, safe, record, context);
    return run<std::uint32_t>(grid, safe, record, context);
}
} // namespace symbolic::thermal::gpu
