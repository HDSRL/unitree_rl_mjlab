// Shared memory between the two-robot simulator (unitree_mujoco_multi) and the
// per-robot DDS bridges (g1_shm_bridge). SIM ONLY: on hardware the real robots
// replace all of this.
// Same pattern as IPC_shared_structs_multi.hpp (PayloadAwareMultiAgentNMPC):
// one named block, the owner creates it, the others attach, one mutex per robot
// slot, magic + version so a stale block from an old run is refused.
#ifndef IPC_SIM_STRUCTS_MULTI_G1_HPP
#define IPC_SIM_STRUCTS_MULTI_G1_HPP

#include <pthread.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>

#ifndef SIM_MAX_G1
#define SIM_MAX_G1 2         // robots in the shared block (a 3-robot sim-only build sets -DSIM_MAX_G1=3)
#endif
#define SIM_NUM_HANDS (2 * SIM_MAX_G1)
#define SIM_STR2(x) #x
#define SIM_STR(x) SIM_STR2(x)
#define SIM_ROBOTS_STR SIM_STR(SIM_MAX_G1)
#define SIM_G1_NUM_MOTOR 29  // SDK motor slots per G1 (waist roll/pitch are dummies on our 27-DoF)

// Plain data only (no constructors), so the whole block can be zeroed with memset.
// For a local copy write  simSensorIPC s{};  - the {} sets every field to zero.

// Simulator -> bridge: what the robot's LowState carries.
struct simSensorIPC
{
  double q[SIM_G1_NUM_MOTOR];        // joint position [rad], SDK motor order
  double dq[SIM_G1_NUM_MOTOR];       // joint velocity [rad/s]
  double tau_est[SIM_G1_NUM_MOTOR];  // joint torque [Nm]
  double imu_quat[4];                // w x y z
  double imu_gyro[3];
  double imu_acc[3];
  double sim_time;                   // [s]
  uint64_t seq;                      // +1 on every write
};

// Bridge -> simulator: what the robot's LowCmd carries (per-motor PD + feed-forward torque).
struct simLowCmdIPC
{
  double q[SIM_G1_NUM_MOTOR];
  double dq[SIM_G1_NUM_MOTOR];
  double kp[SIM_G1_NUM_MOTOR];       // zero until the first LowCmd arrives = no torque
  double kd[SIM_G1_NUM_MOTOR];
  double tau[SIM_G1_NUM_MOTOR];
  uint64_t seq;
};

// Simulator -> bridge: the gamepad, already mirrored for this robot if needed.
struct simJoystickIPC
{
  int back, start, LB, RB, A, B, X, Y;    // buttons: 1 = pressed
  int up, down, left, right, LT, RT;
  double lx, ly, rx, ry;                  // sticks, -1 .. 1
};

struct simRobotSlotIPC
{
  pthread_mutex_t mutex;
  simSensorIPC sensor;
  simLowCmdIPC lowcmd;
  simJoystickIPC joystick;
};

// Simulator -> coordinator (g1_coop_nmpc): ground-truth poses, the "motion capture" of the
// sim. On hardware a mocap system provides them instead.
struct simWorldIPC
{
  double pelvis_pos[SIM_MAX_G1][3];     // world frame [m]
  double pelvis_quat[SIM_MAX_G1][4];    // w x y z
  double pelvis_linvel[SIM_MAX_G1][3];  // world frame [m/s]
  double pelvis_angvel[SIM_MAX_G1][3];  // world frame [rad/s]
  double torso_pos[SIM_MAX_G1][3];      // torso_link (where the mocap markers are on hardware), world [m]
  double torso_quat[SIM_MAX_G1][4];     // w x y z
  double palm_pos[SIM_NUM_HANDS][3];    // palm sites in NMPC hand order: A left, A right, B left, B right (, C left, C right)
  double palm_quat[SIM_NUM_HANDS][4];   // w x y z
  int has_box;                          // 1 if the scene has the payload box (scene_two_g1_coop.xml)
  double box_pos[3];
  double box_quat[4];
  int grasp_active;                     // 1 while the palms are welded to the box (or, with a resting
                                        // box, once its stand is released)
  int grasp_welds;                      // 1: the scene welds the palms to the box; 0: the box only rests on them
  double hand_fn[SIM_NUM_HANDS];                    // contact force on the box from each hand (NMPC order), normal [N]
  double hand_ft[SIM_NUM_HANDS];                    // ... and tangential (friction) [N]
  double other_fn;                      // normal force on the box from anything else (arms, bodies, floor) [N]
  double tape_force[SIM_NUM_HANDS];                 // force carried by each hand's tape (scene with tape welds) [N]
  int tape_broken[SIM_NUM_HANDS];                   // 1 once that tape tore (force above the scene's tape_limit_N)
  double sim_time;
  uint64_t seq;
};

// Requests to the simulator, from the coordinator or a test script. Sim only.
struct simRequestIPC
{
  int grasp_request;      // 1 = weld the 4 palms to the box and release its stand
  int band_request;       // elastic bands: 1 = lower them until the feet stand (key 8), 2 = off (key 9)
  int joystick_override;  // 1 = the gamepad thread stops writing the joystick slots (test scripts write them)
};

struct simDataIPCBlock
{
  uint32_t magic;
  uint32_t version;
  int max_robots;
  simRobotSlotIPC slots[SIM_MAX_G1];
  pthread_mutex_t world_mutex;          // guards world and request
  simWorldIPC world;
  simRequestIPC request;
};

namespace ipc_sim_multi_g1 {

constexpr uint32_t kMagic = 0x4731534d;  // "G1SM"
constexpr uint32_t kVersion = 5;   // 2: world poses and requests (two G1s + box); 3: contact forces; 4: tape; 5: torso poses
#if SIM_MAX_G1 == 2
constexpr const char kDefaultShmName[] = "/multi_g1_sim_data_ipc_v5";
#else   // a team-size build of its own: never the two-robot block
constexpr const char kDefaultShmName[] = "/multi_g1_sim_data_ipc_v5_r" SIM_ROBOTS_STR;
#endif  // _v4: name follows kVersion, so an old block (e.g. left by a crash) never blocks a new run

// This process's handle to the shared block (same as IPCContext in the A1 code).
// "ctx" below is short for context. Every process has its own one.
struct IPCContext {
  int fd = -1;                       // file descriptor from shm_open
  simDataIPCBlock* block = nullptr;  // pointer to the shared block after mmap
  bool owner = false;                // true in the simulator (it created the block)
  std::string shm_name;
};

inline IPCContext& context() {
  static IPCContext ctx;  // created once per process, on first use
  return ctx;
}

inline bool lockSlot(simRobotSlotIPC& slot) {
  const int rc = pthread_mutex_lock(&slot.mutex);
  if (rc == 0) {
    return true;
  }
  if (rc == EOWNERDEAD) {  // the process holding the lock crashed: take the lock over
    pthread_mutex_consistent(&slot.mutex);
    return true;
  }
  std::cerr << "ERROR: pthread_mutex_lock failed (" << rc << ")" << std::endl;
  return false;
}

// owner = true : the simulator creates the block (call unlinkSimDataIPC() first).
// owner = false: a bridge attaches to the block the simulator created.
// shm_open = open a shared memory block by name (it shows up as /dev/shm/<name>).
// mmap     = map it into this process, so it can be used through a pointer.
inline bool initSimDataIPC(bool owner, const std::string& shm_name = kDefaultShmName) {
  IPCContext& ctx = context();
  if (ctx.block != nullptr) {
    return true;
  }

  const size_t block_size = sizeof(simDataIPCBlock);
  int fd = -1;
  if (owner) {
    fd = shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
  } else {
    fd = shm_open(shm_name.c_str(), O_RDWR, 0666);
  }
  if (fd < 0) {
    std::cerr << "ERROR: shm_open failed for " << shm_name << " errno=" << errno
              << (owner ? "" : " (is the simulator running?)") << std::endl;
    return false;
  }
  if (owner && ftruncate(fd, static_cast<off_t>(block_size)) != 0) {  // set the block's size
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
  ctx.fd = fd;
  ctx.block = static_cast<simDataIPCBlock*>(mem);
  ctx.owner = owner;
  ctx.shm_name = shm_name;

  if (owner) {
    std::memset(ctx.block, 0, block_size);  // all zero: no gains -> no torque until a bridge sends a command
    ctx.block->magic = kMagic;
    ctx.block->version = kVersion;
    ctx.block->max_robots = SIM_MAX_G1;
    pthread_mutexattr_t attr;
    pthread_mutexattr_init(&attr);
    pthread_mutexattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);  // the lock works across processes
    pthread_mutexattr_setrobust(&attr, PTHREAD_MUTEX_ROBUST);      // and survives a crashed holder
    for (int i = 0; i < SIM_MAX_G1; ++i) {
      pthread_mutex_init(&ctx.block->slots[i].mutex, &attr);
      ctx.block->slots[i].sensor.imu_quat[0] = 1.0;              // identity quaternion (w = 1)
    }
    pthread_mutex_init(&ctx.block->world_mutex, &attr);
    for (int i = 0; i < SIM_MAX_G1; ++i) ctx.block->world.pelvis_quat[i][0] = 1.0;
    for (int h = 0; h < 4; ++h) ctx.block->world.palm_quat[h][0] = 1.0;
    ctx.block->world.box_quat[0] = 1.0;
    pthread_mutexattr_destroy(&attr);
  } else if (ctx.block->magic != kMagic || ctx.block->version != kVersion ||
             ctx.block->max_robots != SIM_MAX_G1) {
    std::cerr << "ERROR: sim shared memory is stale or a different version." << std::endl;
    munmap(ctx.block, block_size);
    close(ctx.fd);
    ctx.block = nullptr;
    ctx.fd = -1;
    return false;
  }
  return true;
}

// Copy helpers: each one locks the robot's slot only while copying.
inline bool writeSensor(int robot, const simSensorIPC& in) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  const uint64_t seq = slot.sensor.seq;
  slot.sensor = in;
  slot.sensor.seq = seq + 1;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

inline bool readSensor(int robot, simSensorIPC& out) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  out = slot.sensor;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

inline bool writeLowCmd(int robot, const simLowCmdIPC& in) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  const uint64_t seq = slot.lowcmd.seq;
  slot.lowcmd = in;
  slot.lowcmd.seq = seq + 1;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

inline bool readLowCmd(int robot, simLowCmdIPC& out) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  out = slot.lowcmd;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

inline bool writeJoystick(int robot, const simJoystickIPC& in) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  slot.joystick = in;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

inline bool readJoystick(int robot, simJoystickIPC& out) {
  simRobotSlotIPC& slot = context().block->slots[robot];
  if (!lockSlot(slot)) {
    return false;
  }
  out = slot.joystick;
  pthread_mutex_unlock(&slot.mutex);
  return true;
}

// World poses and requests: one mutex for both, held only while copying.
inline bool lockWorld() {
  pthread_mutex_t* mtx = &context().block->world_mutex;
  const int rc = pthread_mutex_lock(mtx);
  if (rc == EOWNERDEAD) {
    pthread_mutex_consistent(mtx);
    return true;
  }
  return rc == 0;
}

inline bool writeWorld(const simWorldIPC& in) {
  if (!lockWorld()) return false;
  const uint64_t seq = context().block->world.seq;
  context().block->world = in;
  context().block->world.seq = seq + 1;
  pthread_mutex_unlock(&context().block->world_mutex);
  return true;
}

inline bool readWorld(simWorldIPC& out) {
  if (!lockWorld()) return false;
  out = context().block->world;
  pthread_mutex_unlock(&context().block->world_mutex);
  return true;
}

inline bool readRequest(simRequestIPC& out) {
  if (!lockWorld()) return false;
  out = context().block->request;
  pthread_mutex_unlock(&context().block->world_mutex);
  return true;
}

inline bool writeRequest(const simRequestIPC& in) {
  if (!lockWorld()) return false;
  context().block->request = in;
  pthread_mutex_unlock(&context().block->world_mutex);
  return true;
}

// Detach this process from the block (the block itself stays).
inline void closeSimDataIPC() {
  IPCContext& ctx = context();
  if (ctx.block == nullptr) {
    return;
  }
  munmap(ctx.block, sizeof(simDataIPCBlock));
  close(ctx.fd);
  ctx = IPCContext();
}

// Delete the block's name from /dev/shm. shm_unlink is the Linux call for that,
// like "rm" for a file; the memory itself is freed once no process uses it.
// The simulator calls this before initSimDataIPC(true) and again when it exits.
inline bool unlinkSimDataIPC(const std::string& shm_name = kDefaultShmName) {
  if (shm_unlink(shm_name.c_str()) != 0 && errno != ENOENT) {  // ENOENT = it did not exist: fine
    std::cerr << "ERROR: shm_unlink failed for " << shm_name << " errno=" << errno << std::endl;
    return false;
  }
  return true;
}

}  // namespace ipc_sim_multi_g1

#endif  // IPC_SIM_STRUCTS_MULTI_G1_HPP
