// Shared memory between the coordinator (g1_coop_nmpc, runs the centralized NMPC) and the
// two g1_ctrl processes (FSM state CoopNMPC). Works the same in sim and on hardware: each
// g1_ctrl runs in its own network namespace, but /dev/shm is shared by all of them.
// Same pattern as simulate/src/IPC_sim_structs_multi_g1.hpp: the coordinator creates the
// block, the g1_ctrls attach, one mutex for the block, magic + version against stale blocks.
#ifndef IPC_COOP_NMPC_HPP
#define IPC_COOP_NMPC_HPP

#include <pthread.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

#ifndef COOP_MAX_G1
#define COOP_MAX_G1 2   // a 3-robot sim-only build (g1_ctrl3, the 3-robot coordinator) sets -DCOOP_MAX_G1=3
#endif

// What the coordinator asks of one robot. g1_ctrl uses it only while it is fresh.
#define COOP_PHASE_WAIT 0      // coordinator waits for both robots: stand still, hands stay
#define COOP_PHASE_APPROACH 1  // stand still, hands move to the grasp poses
#define COOP_PHASE_RUN 2       // NMPC running: walk and move the hands as commanded
#define COOP_PHASE_DONE 3      // run finished or stopped: stand still, hands hold

// Plain data only (no constructors), so the whole block can be zeroed with memset.

// Coordinator -> one robot (g1_ctrl in CoopNMPC).
struct coopCommandIPC
{
  int phase;              // COOP_PHASE_*
  double vel[3];          // vx, vy [m/s], wz [rad/s] in the robot's body frame
  double hand_pos[6];     // L xyz, R xyz [m]: policy heading frame, z measured from the floor
  double hand_quat[8];    // L w x y z, R w x y z: policy heading frame
  double stamp;           // monotonic clock [s] when written (coopNow())
  uint64_t seq;           // +1 on every write
};

// One robot (g1_ctrl) -> coordinator.
struct coopStatusIPC
{
  int in_coop_state;      // 1 while the FSM is in CoopNMPC
  int go_request;         // 1 after the start button was pressed in CoopNMPC (cleared on entry)
  double stamp;           // monotonic clock [s], refreshed every policy step while in CoopNMPC
  int palm_valid;         // 1 when palm_pos / palm_quat hold a measurement
  double palm_pos[6];     // measured palms (forward kinematics): L xyz, R xyz [m], policy
                          // heading frame, z from the floor; the frame of cmd.hand_pos
  double palm_quat[8];    // L w x y z, R w x y z, same frame
  double torso_pos[3];    // torso_link (mocap markers) in the PELVIS frame [m], forward kinematics;
  double torso_quat[4];   // w x y z. Valid with palm_valid. pelvis = mocap torso * this^-1
};

struct coopDataIPCBlock
{
  uint32_t magic;
  uint32_t version;
  int max_robots;
  pthread_mutex_t mutex;
  coopCommandIPC cmd[COOP_MAX_G1];
  coopStatusIPC status[COOP_MAX_G1];
};

namespace ipc_coop_nmpc {

constexpr uint32_t kMagic = 0x47314350;  // "G1CP"
constexpr uint32_t kVersion = 3;   // 2: status carries the measured palms; 3: and the torso pose
#if COOP_MAX_G1 == 2
constexpr const char kDefaultShmName[] = "/multi_g1_coop_nmpc_ipc";
#else   // a team-size build of its own: never the two-robot (hardware) block
constexpr const char kDefaultShmName[] = "/multi_g1_coop_nmpc_ipc_r3";
#endif

// Seconds on the monotonic clock. The same clock in every process of this machine,
// so stamps written by one process can be compared in another.
inline double coopNow() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + 1e-9 * ts.tv_nsec;
}

struct IPCContext {
  int fd = -1;
  coopDataIPCBlock* block = nullptr;
  bool owner = false;
};

inline IPCContext& context() {
  static IPCContext ctx;  // one per process
  return ctx;
}

inline bool attached() { return context().block != nullptr; }

// owner = true : the coordinator creates a fresh block (it removes an old one first).
// owner = false: a g1_ctrl attaches to the coordinator's block. Fails quietly if there is none.
inline bool initCoopIPC(bool owner, const std::string& shm_name = kDefaultShmName) {
  IPCContext& ctx = context();
  if (ctx.block != nullptr) {
    return true;
  }
  const size_t block_size = sizeof(coopDataIPCBlock);
  int fd = -1;
  if (owner) {
    shm_unlink(shm_name.c_str());  // a block left by a crashed coordinator
    fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  } else {
    fd = shm_open(shm_name.c_str(), O_RDWR, 0666);
  }
  if (fd < 0) {
    if (owner) {
      std::cerr << "ERROR: shm_open failed for " << shm_name << " errno=" << errno << std::endl;
    }
    return false;
  }
  if (owner && ftruncate(fd, static_cast<off_t>(block_size)) != 0) {
    std::cerr << "ERROR: ftruncate failed errno=" << errno << std::endl;
    close(fd);
    return false;
  }
  void* mem = mmap(nullptr, block_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (mem == MAP_FAILED) {
    std::cerr << "ERROR: mmap failed errno=" << errno << std::endl;
    close(fd);
    return false;
  }
  coopDataIPCBlock* block = static_cast<coopDataIPCBlock*>(mem);
  if (owner) {
    std::memset(block, 0, block_size);  // phase 0, stamps 0 = "no command yet"
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);  // the lock works across processes
    pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST);      // and survives a crashed holder
    pthread_mutex_init(&block->mutex, &attr);
    pthread_mutexattr_destroy(&attr);
    block->max_robots = COOP_MAX_G1;
    block->version = kVersion;
    block->magic = kMagic;  // written last: the block is ready
  } else if (block->magic != kMagic || block->version != kVersion || block->max_robots != COOP_MAX_G1) {
    std::cerr << "ERROR: coop shared memory is stale or a different version." << std::endl;
    munmap(mem, block_size);
    close(fd);
    return false;
  }
  ctx.fd = fd;
  ctx.block = block;
  ctx.owner = owner;
  return true;
}

inline bool lockBlock() {
  const int rc = pthread_mutex_lock(&context().block->mutex);
  if (rc == 0) {
    return true;
  }
  if (rc == EOWNERDEAD) {  // the process holding the lock crashed: take it over
    pthread_mutex_consistent(&context().block->mutex);
    return true;
  }
  return false;
}

inline void unlockBlock() { pthread_mutex_unlock(&context().block->mutex); }

// Copy helpers: each locks the block only while copying.
inline bool writeCommand(int robot, const coopCommandIPC& in) {
  if (!attached() || !lockBlock()) return false;
  coopCommandIPC& c = context().block->cmd[robot];
  const uint64_t seq = c.seq;
  c = in;
  c.seq = seq + 1;
  unlockBlock();
  return true;
}

inline bool readCommand(int robot, coopCommandIPC& out) {
  if (!attached() || !lockBlock()) return false;
  out = context().block->cmd[robot];
  unlockBlock();
  return true;
}

inline bool writeStatus(int robot, const coopStatusIPC& in) {
  if (!attached() || !lockBlock()) return false;
  context().block->status[robot] = in;
  unlockBlock();
  return true;
}

inline bool readStatus(int robot, coopStatusIPC& out) {
  if (!attached() || !lockBlock()) return false;
  out = context().block->status[robot];
  unlockBlock();
  return true;
}

// Detach (the block stays). The coordinator also removes the name on exit.
inline void closeCoopIPC() {
  IPCContext& ctx = context();
  if (ctx.block == nullptr) return;
  munmap(ctx.block, sizeof(coopDataIPCBlock));
  close(ctx.fd);
  ctx = IPCContext();
}

inline void unlinkCoopIPC(const std::string& shm_name = kDefaultShmName) {
  shm_unlink(shm_name.c_str());
}

}  // namespace ipc_coop_nmpc

#endif  // IPC_COOP_NMPC_HPP
