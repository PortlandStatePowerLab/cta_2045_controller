#pragma once

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

// One pass over the live Linux schedule. Lock the directory because atomic
// replacement changes the schedule inode. No lock is held between passes.
class ScheduleFile {
    struct Descriptor {
        int fd;
        explicit Descriptor(int value) : fd(value) {}
        Descriptor(const Descriptor&) = delete;
        Descriptor& operator=(const Descriptor&) = delete;
        ~Descriptor() { if (fd >= 0) ::close(fd); }
    };
    Descriptor directory;
    struct stat snapshot{};
    std::vector<std::string> rows;

    static void check(bool ok, const char* operation) {
        if (!ok) throw std::system_error(errno, std::generic_category(), operation);
    }
    void verify() const {
        struct stat live{};
        check(::lstat("schedule.csv", &live) == 0, "inspect schedule");
        if (snapshot.st_dev != live.st_dev || snapshot.st_ino != live.st_ino ||
            snapshot.st_size != live.st_size || snapshot.st_mtim.tv_sec != live.st_mtim.tv_sec ||
            snapshot.st_mtim.tv_nsec != live.st_mtim.tv_nsec)
            throw std::runtime_error("schedule changed during dispatch");
    }

public:
    ScheduleFile() : directory(::open(".", O_RDONLY | O_DIRECTORY | O_CLOEXEC)) {
        check(directory.fd >= 0, "open schedule directory");
        check(::flock(directory.fd, LOCK_EX | LOCK_NB) == 0, "lock schedule directory");
        check(::lstat("schedule.csv", &snapshot) == 0, "inspect schedule");
        if (!S_ISREG(snapshot.st_mode)) throw std::runtime_error("expected a regular schedule.csv");
        std::ifstream input("schedule.csv", std::ios::binary);
        check(input.is_open(), "open schedule");
        std::string line;
        while (std::getline(input, line)) {
            if (!input.eof()) line += '\n';
            rows.push_back(line);
        }
        if (input.bad() || !input.eof()) throw std::runtime_error("incomplete schedule read");
        verify();
    }

    size_t size() const { return rows.size(); }
    std::string line(size_t index) const {
        const auto& row = rows.at(index);
        return row.substr(0, row.find_last_not_of("\r\n") + 1);
    }

    // Replace one occurrence, even for legacy rows with no ID. Commit the
    // file and directory before allowing a serial write. Never undo a rename
    // on an uncertain directory sync: the command must remain suppressed.
    void replace(size_t index, const std::string& replacement) {
        if (index == 0 || index >= rows.size()) throw std::out_of_range("invalid schedule row");
        std::string data;
        for (size_t i = 0; i < rows.size(); ++i)
            data += i == index ? replacement : rows[i];
        char name[] = ".schedule.csv.XXXXXX";
        Descriptor temp(::mkstemp(name));
        check(temp.fd >= 0, "create schedule temporary file");
        bool renamed = false;
        try {
            check(::fchmod(temp.fd, snapshot.st_mode & 0777) == 0, "set schedule permissions");
            for (size_t done = 0; done < data.size();) {
                const auto n = ::write(temp.fd, data.data() + done, data.size() - done);
                if (n < 0 && errno == EINTR) continue;
                check(n > 0, "write schedule");
                done += n;
            }
            check(::fsync(temp.fd) == 0, "sync schedule");
            struct stat updated{};
            check(::fstat(temp.fd, &updated) == 0, "inspect temporary schedule");
            const int fd = temp.fd;
            temp.fd = -1;
            check(::close(fd) == 0, "close schedule");
            verify();
            check(::rename(name, "schedule.csv") == 0, "replace schedule");
            renamed = true;
            check(::fsync(directory.fd) == 0, "sync schedule directory");
            snapshot = updated;
            rows.at(index) = replacement;
        } catch (...) {
            if (!renamed) ::unlink(name);
            throw;
        }
    }
};
