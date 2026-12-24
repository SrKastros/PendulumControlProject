/**
 * @file file_descriptor.hpp
 * @brief Owner of a Linux file descriptor.
 */
#pragma once

#include <string>
#include <utility>

namespace pendulum::hw {

/// Closes its file descriptor when it goes out of scope.
class FileDescriptor {
  public:
    /// Takes ownership of a descriptor; a negative one means "none".
    explicit FileDescriptor(int fd = -1) noexcept : fd_(fd) {}
    ~FileDescriptor();
    /// Takes over the descriptor of another owner.
    FileDescriptor(FileDescriptor&& other) noexcept : fd_(std::exchange(other.fd_, -1)) {}
    /// Exchanges descriptors, so the other owner closes this one.
    FileDescriptor& operator=(FileDescriptor&& other) noexcept {
        std::swap(fd_, other.fd_);
        return *this;
    }
    FileDescriptor(const FileDescriptor&) = delete;
    FileDescriptor& operator=(const FileDescriptor&) = delete;

    /// The descriptor, or a negative number.
    int get() const noexcept { return fd_; }

  private:
    int fd_;
};

/// Throws std::system_error with the current errno and a description of what failed.
[[noreturn]] void throwErrno(const std::string& what);

}  // namespace pendulum::hw
