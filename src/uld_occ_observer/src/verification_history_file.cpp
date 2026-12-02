#include "uld_occ_observer/verification_history_file.hpp"
#include "uld_occ_observer/verified_empty_io.hpp"
#include "uld_occ_observer/observer.hpp"
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

namespace uld_occ_observer {
VerificationHistoryFile::VerificationHistoryFile(std::string path) : path_(std::move(path)) {
  if (path_.empty()) return;
  lock_fd_ = ::open((path_+".lock").c_str(), O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW, 0600);
  if (lock_fd_ < 0) throw Error("VERIFICATION_HISTORY_UNAVAILABLE");
  if (::flock(lock_fd_, LOCK_EX|LOCK_NB) != 0) {
    ::close(lock_fd_); lock_fd_ = -1;
    throw Error("VERIFICATION_HISTORY_ALREADY_OWNED");
  }
}
VerificationHistoryFile::~VerificationHistoryFile() { if (lock_fd_ >= 0) ::close(lock_fd_); }
std::vector<VerifiedEmptyRegion> VerificationHistoryFile::read() const {
  std::vector<VerifiedEmptyRegion> result;
  if (path_.empty() || !std::filesystem::exists(path_)) return result;
  if (std::filesystem::is_symlink(path_) || std::filesystem::file_size(path_) > 4*1024*1024)
    throw Error("INVALID_VERIFICATION_HISTORY");
  try {
    const auto envelope = YAML::LoadFile(path_);
    const auto payload = envelope["payload_yaml"].as<std::string>();
    if (envelope["schema"].as<std::string>() != "verification_history_v1" ||
        sha256(payload) != envelope["payload_sha256"].as<std::string>())
      throw Error("INVALID_VERIFICATION_HISTORY");
    const auto records = YAML::Load(payload);
    if (!records.IsSequence() || records.size() > 1024) throw Error("INVALID_VERIFICATION_HISTORY");
    for (const auto& record : records) result.push_back(verification_from_yaml(record));
  } catch (const YAML::Exception&) { throw Error("INVALID_VERIFICATION_HISTORY"); }
  return result;
}
void VerificationHistoryFile::write(const std::vector<VerifiedEmptyRegion>& records) const {
  if (path_.empty()) throw Error("VERIFICATION_HISTORY_FILE_REQUIRED");
  if (records.size() > 1024) throw Error("VERIFICATION_RECORD_LIMIT");
  YAML::Node rows(YAML::NodeType::Sequence);
  for (const auto& record : records) rows.push_back(verification_to_yaml(record));
  const auto payload = YAML::Dump(rows);
  YAML::Node envelope;
  envelope["schema"] = "verification_history_v1";
  envelope["payload_yaml"] = payload; envelope["payload_sha256"] = sha256(payload);
  const auto bytes = YAML::Dump(envelope);
  const auto temporary = path_+".tmp."+std::to_string(::getpid());
  int fd = ::open(temporary.c_str(), O_CREAT|O_EXCL|O_WRONLY|O_CLOEXEC|O_NOFOLLOW, 0600);
  if (fd < 0) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
  try {
    std::size_t written = 0;
    while (written < bytes.size()) {
      const auto count = ::write(fd, bytes.data()+written, bytes.size()-written);
      if (count <= 0) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
      written += static_cast<std::size_t>(count);
    }
    if (::fsync(fd) != 0) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
    ::close(fd); fd = -1;
    if (::rename(temporary.c_str(), path_.c_str()) != 0) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
    const auto parent = std::filesystem::path(path_).parent_path();
    const int directory = ::open((parent.empty() ? "." : parent.string()).c_str(), O_RDONLY|O_DIRECTORY|O_CLOEXEC);
    if (directory < 0) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
    const bool durable = ::fsync(directory) == 0; ::close(directory);
    if (!durable) throw Error("VERIFICATION_HISTORY_WRITE_FAILED");
  } catch (...) {
    if (fd >= 0) ::close(fd);
    ::unlink(temporary.c_str()); throw;
  }
}
}
