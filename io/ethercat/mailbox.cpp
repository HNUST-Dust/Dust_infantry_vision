#include "io/ethercat/mailbox.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>
#include <system_error>
#include <utility>

namespace io::ethercat
{
namespace
{

[[noreturn]] void fail(const char * operation)
{
  throw std::system_error(errno, std::generic_category(), operation);
}

class FileLock
{
public:
  explicit FileLock(int fd) : fd_(fd)
  {
    while (flock(fd_, LOCK_EX) < 0) {
      if (errno != EINTR)
        fail("flock");
    }
  }

  ~FileLock()
  {
    flock(fd_, LOCK_UN);
  }

private:
  int fd_;
};

template <typename T> void store_slot(protocol::Slot<T> & slot, const T & value)
{
  const std::uint32_t seq = __atomic_load_n(&slot.seq, __ATOMIC_RELAXED);
  __atomic_store_n(&slot.seq, seq + 1U, __ATOMIC_SEQ_CST);
  std::memcpy(&slot.data, &value, sizeof(T));
  std::uint32_t next = seq + 2U;
  if (next == 0U)
    next = 2U;  // keep 0 reserved for "never written" across wrap
  __atomic_store_n(&slot.seq, next, __ATOMIC_RELEASE);
}

template <typename T>
bool load_slot(const protocol::Slot<T> & slot, T & value, std::uint32_t & sequence)
{
  for (int attempt = 0; attempt < 4; ++attempt) {
    const std::uint32_t first = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
    if ((first & 1U) != 0U)
      continue;  // writer in progress
    if (first == 0U)
      return false;  // never published
    std::memcpy(&value, &slot.data, sizeof(T));
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    const std::uint32_t second = __atomic_load_n(&slot.seq, __ATOMIC_ACQUIRE);
    if (first == second) {
      sequence = first;
      return true;
    }
  }
  return false;
}

}  // namespace

Mailbox::Mailbox(std::string name, Role role) : name_(std::move(name)), role_(role)
{
  if (name_.size() < 2 || name_[0] != '/' || name_.find('/', 1) != std::string::npos ||
      name_.find('\0') != std::string::npos) {
    throw std::invalid_argument("expected POSIX shared-memory /name");
  }
  const bool create = role == Role::owner;
  fd_ = shm_open(name_.c_str(), O_RDWR | (create ? O_CREAT : 0), 0600);
  if (fd_ < 0)
    fail("shm_open");

  try {
    FileLock lock(fd_);
    struct stat info
    {
    };
    if (fstat(fd_, &info) < 0)
      fail("fstat");
    if (create) {
      if (info.st_size == 0) {
        if (ftruncate(fd_, sizeof(Region)) < 0)
          fail("ftruncate");
      } else if (static_cast<std::size_t>(info.st_size) != sizeof(Region)) {
        throw std::runtime_error("invalid mailbox size");
      }
    } else if (static_cast<std::size_t>(info.st_size) != sizeof(Region)) {
      throw std::runtime_error("invalid mailbox size");
    }

    void * memory = mmap(nullptr, sizeof(Region), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (memory == MAP_FAILED)
      fail("mmap");
    region_ = static_cast<Region *>(memory);
    if (create) {
      new (region_) Region{};
      region_->version = protocol::kVersion;
    }
    if (region_->version != protocol::kVersion)
      throw std::runtime_error("invalid mailbox version");
  } catch (...) {
    if (region_ != nullptr)
      munmap(region_, sizeof(Region));
    if (create)
      shm_unlink(name_.c_str());
    close(fd_);
    throw;
  }
}

Mailbox::~Mailbox()
{
  if (role_ == Role::owner)
    shm_unlink(name_.c_str());
  munmap(region_, sizeof(Region));
  close(fd_);
}

void Mailbox::publish_state(const protocol::RobotToVision & state)
{
  store_slot(region_->robot_to_vision, state);
}

bool Mailbox::read_command(protocol::VisionCommand & command, std::uint32_t & sequence) const
{
  return load_slot(region_->vision_to_robot, command, sequence);
}

void Mailbox::publish_command(const protocol::VisionCommand & command)
{
  store_slot(region_->vision_to_robot, command);
}

bool Mailbox::read_state(protocol::RobotToVision & state, std::uint32_t & sequence) const
{
  return load_slot(region_->robot_to_vision, state, sequence);
}

}  // namespace io::ethercat
