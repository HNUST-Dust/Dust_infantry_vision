#ifndef IO__ETHERCAT__MAILBOX_HPP
#define IO__ETHERCAT__MAILBOX_HPP

#include "io/ethercat/mailbox_protocol.hpp"

#include <cstdint>
#include <string>

namespace io::ethercat
{

// Lock-free POSIX shared-memory seqlock mailbox between an EtherCAT controller
// (owner) and the vision process (peer) on the same Linux host.
class Mailbox
{
public:
  enum class Role
  {
    owner,
    peer
  };

  Mailbox(std::string name, Role role);
  ~Mailbox();
  Mailbox(const Mailbox &) = delete;
  Mailbox & operator=(const Mailbox &) = delete;

  // Owner side (also used in tests): publish robot state and read vision command.
  void publish_state(const protocol::RobotToVision & state);
  bool read_command(protocol::VisionCommand & command, std::uint32_t & sequence) const;

  // Peer (vision) side: publish vision command and read robot state.
  void publish_command(const protocol::VisionCommand & command);
  bool read_state(protocol::RobotToVision & state, std::uint32_t & sequence) const;

private:
  using Region = protocol::Region;

  std::string name_;
  Role role_;
  int fd_ = -1;
  Region * region_ = nullptr;
};

}  // namespace io::ethercat

#endif  // IO__ETHERCAT__MAILBOX_HPP
