// Shared state between the g1_ctrl processes of a multi-robot run (one g1_ctrl per G1, each
// started with --robot a|b, each in its own network namespace). Works the same in sim and on
// hardware: network namespaces do not separate /dev/shm, so every g1_ctrl on this PC sees it.
//
// For now it holds the shared stop (one stop for all robots):
//   - stop_all: set when any robot goes to Passive from an active state (LT + B on its remote,
//     a safety trip, lost LowState), when a robot's partner g1_ctrl stops sending its
//     heartbeat, or when a g1_ctrl is stopped with Ctrl+C. Every robot that sees it goes to Passive.
//   - one heartbeat per robot: monotonic time + current FSM state, written every FSM tick (1 kHz).
// The rules that use it are in FSM/CtrlFSM.h (MultiRobotStop).
//
// Why atomics and no mutex (the A1 code uses a mutex): the two g1_ctrls are peers, neither
// owns the block. A fresh shared-memory block is all zeros, and an all-zero block is already a
// valid start state for these atomics, so either process can create it and nobody has to
// initialize a mutex first. A crashed process can never leave it locked, and the 1 kHz FSM
// loop never waits on a lock.
#ifndef IPC_SHARED_STRUCTS_MULTI_G1_HPP
#define IPC_SHARED_STRUCTS_MULTI_G1_HPP

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>

#ifndef MULTI_G1_MAX_ROBOTS
#define MULTI_G1_MAX_ROBOTS 2   // a 3-robot sim-only build (g1_ctrl3) sets -DMULTI_G1_MAX_ROBOTS=3
#endif

// Why stop_all was set (for the log messages).
#define MULTI_G1_STOP_NONE 0
#define MULTI_G1_STOP_PASSIVE 1        // a robot went to Passive (LT + B, safety trip, lost LowState)
#define MULTI_G1_STOP_PARTNER_LOST 2   // a robot's partner g1_ctrl stopped sending its heartbeat
#define MULTI_G1_STOP_CTRL_C 3         // a g1_ctrl was stopped with Ctrl+C (or killed with SIGTERM)

// Atomics in shared memory must be lock-free (then they are plain integers in memory and work
// across processes). Checked at compile time.
static_assert(std::atomic<int64_t>::is_always_lock_free, "need lock-free 64-bit atomics");
static_assert(std::atomic<int32_t>::is_always_lock_free, "need lock-free 32-bit atomics");

// One robot's g1_ctrl -> everyone.
struct multiG1RobotIPC
{
  std::atomic<int64_t> heartbeat_ns;   // monotonic clock [ns] at its last FSM tick; 0 = never ran
  std::atomic<int32_t> state;          // its FSM state id (config.yaml: 1 Passive, 2 FixStand, ...)
};

struct multiG1SharedIPCBlock
{
  std::atomic<uint32_t> magic;         // 0 in a fresh block; set by whoever attaches first
  std::atomic<uint32_t> version;
  std::atomic<int32_t> stop_all;       // 1 = every robot must go to Passive. Stays set (latched)
                                       // until an operator leaves Passive again (LT + up).
  std::atomic<int32_t> stop_source;    // robot index that set it (0 = a, 1 = b)
  std::atomic<int32_t> stop_reason;    // MULTI_G1_STOP_*
  multiG1RobotIPC robot[MULTI_G1_MAX_ROBOTS];
};

namespace ipc_shared_multi_g1 {

constexpr uint32_t kMagic = 0x4731534e;  // "G1SN"
constexpr uint32_t kVersion = 1;
// _v1: the name follows kVersion, so a block left by an older build is never reused.
#if MULTI_G1_MAX_ROBOTS == 2
constexpr const char kDefaultShmName[] = "/multi_g1_shared_data_ipc_v1";
#else
constexpr const char kDefaultShmName[] = "/multi_g1_shared_data_ipc_v1_r3";
#endif

// Monotonic clock [ns]: the same clock in every process on this PC, so heartbeats written by
// one g1_ctrl can be compared in the other. Not wall time: it never jumps.
inline int64_t nowNs() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

// Attach to the block, creating it if this is the first g1_ctrl. Returns nullptr on error.
// The block is never removed by g1_ctrl (the other one may still use it); a stale one from an
// earlier run is fine: old heartbeats read as "not running", and a set stop_all only keeps the
// robots in Passive until an operator presses LT + up.
inline multiG1SharedIPCBlock* attachShared(const char* shm_name = kDefaultShmName) {
  // Open an existing block first, and create it only if it is missing. Opening with O_CREAT a
  // file another user owns in /dev/shm is refused even for root (fs.protected_regular), so a
  // g1_ctrl run as root could not join a block made by one run as the user.
  int fd = shm_open(shm_name, O_RDWR, 0);
  if (fd < 0 && errno == ENOENT) {
    fd = shm_open(shm_name, O_RDWR | O_CREAT | O_EXCL, 0666);   // O_EXCL: only if still missing
    if (fd < 0 && errno == EEXIST) {
      fd = shm_open(shm_name, O_RDWR, 0);                       // the other g1_ctrl made it just now
    }
  }
  if (fd < 0) {
    std::cerr << "[multi] shm_open(" << shm_name << ") failed: " << std::strerror(errno)
              << " (a block left by root? sudo rm /dev/shm" << shm_name << ")" << std::endl;
    return nullptr;
  }
  // Read and write for everyone, whatever the umask: a block made by a g1_ctrl run as root
  // must still be usable by one run as the user. (Fails harmlessly if we did not create it.)
  fchmod(fd, 0666);
  // A new block has size 0; both processes set the same size, so this is harmless twice.
  if (ftruncate(fd, sizeof(multiG1SharedIPCBlock)) != 0) {
    std::cerr << "[multi] ftruncate failed: " << std::strerror(errno) << std::endl;
    close(fd);
    return nullptr;
  }
  void* mem = mmap(nullptr, sizeof(multiG1SharedIPCBlock), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);   // the mapping stays valid after the file descriptor is closed
  if (mem == MAP_FAILED) {
    std::cerr << "[multi] mmap failed: " << std::strerror(errno) << std::endl;
    return nullptr;
  }
  auto* block = static_cast<multiG1SharedIPCBlock*>(mem);

  // Stamp a fresh (all-zero) block. compare_exchange: only the first process writes the magic;
  // the other one finds it already set. Then check that the block is ours and current.
  uint32_t expected = 0;
  if (block->magic.compare_exchange_strong(expected, kMagic)) {
    block->version.store(kVersion);
  } else {
    // The first process may be between its two stores: wait briefly for the version.
    for (int i = 0; i < 100 && block->version.load() == 0; i++) usleep(1000);
  }
  if (block->magic.load() != kMagic || block->version.load() != kVersion) {
    std::cerr << "[multi] " << shm_name << " has the wrong magic/version (another program or an old"
              << " build). Remove it: rm /dev/shm" << shm_name << std::endl;
    munmap(mem, sizeof(multiG1SharedIPCBlock));
    return nullptr;
  }
  return block;
}

}  // namespace ipc_shared_multi_g1

#endif  // IPC_SHARED_STRUCTS_MULTI_G1_HPP
