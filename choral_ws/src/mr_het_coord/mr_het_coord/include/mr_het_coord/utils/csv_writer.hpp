#ifndef MR_HET_COORD_CVS_WRITER_HPP
#define MR_HET_COORD_CVS_WRITER_HPP

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

/**
 * @brief Appends rows to a CSV file shared by several processes.
 * @details Rows are collected in memory and written when the writer is
 * destroyed (or on flush()), under an exclusive flock on a lock file in the
 * local temporary directory. Parallel launches append to the same results
 * files; on the Windows-mounted results folder, appends without the lock
 * overwrote each other. The header is written, under the same lock, only if
 * the file does not exist or is empty.
 */
// Reference for variadic templates (typename... Args): https://en.cppreference.com/w/cpp/language/parameter_pack.html
class CSVWriter {
public:
  CSVWriter(std::string const& filename, std::vector<std::string> const& header)
      : filename_(filename) {
    for (size_t i = 0; i < header.size(); ++i)
      header_ += (i ? "," : "") + header[i];
  }

  ~CSVWriter() { flush(); }

  CSVWriter(CSVWriter const&) = delete;
  CSVWriter& operator=(CSVWriter const&) = delete;

  /**
   * @brief Returns true if the file does not exist or its first line equals
   * the comma-joined header (so rows can be safely appended to it).
   */
  static bool isHeaderCompatible(std::string const& filename,
                                 std::vector<std::string> const& header) {
    if (!std::filesystem::exists(filename)) return true;
    std::ifstream in(filename);
    std::string first_line;
    std::getline(in, first_line);
    if (!first_line.empty() && first_line.back() == '\r') first_line.pop_back();
    std::string expected;
    for (size_t i = 0; i < header.size(); ++i)
      expected += (i ? "," : "") + header[i];
    return first_line == expected;
  }

  template <typename... Args>
  void writeRow(Args const&... args) {
    writeFields(args...);
    rows_ << "\n";
  }

  /** @brief Appends the collected rows to the file under the lock. */
  void flush() {
    std::string const rows = rows_.str();
    if (rows.empty()) return;
    std::string const lock_path =
        (std::filesystem::temp_directory_path() / "mr_het_coord_csv.lock")
            .string();
    int const lock_fd = ::open(lock_path.c_str(), O_CREAT | O_RDWR, 0666);
    if (lock_fd >= 0) ::flock(lock_fd, LOCK_EX);
    {
      bool const has_header = std::filesystem::exists(filename_) &&
                              std::filesystem::file_size(filename_) > 0;
      std::ofstream file(filename_, std::ios::app);
      if (!has_header) file << header_ << "\n";
      file << rows;
      file.flush();
    }  // Closed before the lock is released
    if (lock_fd >= 0) {
      ::flock(lock_fd, LOCK_UN);
      ::close(lock_fd);
    }
    rows_.str("");
    rows_.clear();
  }

private:
  std::string filename_;
  std::string header_;
  std::ostringstream rows_;

  template <typename T>
  void writeFields(T const& value) { rows_ << value; }

  template <typename T, typename... Args>
  void writeFields(T const& value, Args const&... rest) {
    rows_ << value;
    if constexpr (sizeof...(rest) > 0) rows_ << ",";
    writeFields(rest...);
  }
};

#endif  // MR_HET_COORD_CVS_WRITER_HPP
