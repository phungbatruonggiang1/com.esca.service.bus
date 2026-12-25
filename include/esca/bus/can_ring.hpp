// CAN frames from esca-busd to one subscriber, without D-Bus per frame
// (SDD-61): a memfd ring of fixed slots, every frame kept in order, and an
// eventfd that wakes the reader. A reader that falls behind by more than the
// ring's size is told how many frames it lost.
//
// Header-only so esca-vehicled (and any other subscriber) shares the layout.

#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <sys/eventfd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace esca::bus {

struct CanSlot {
    uint64_t seq;
    uint64_t tsNs;
    uint32_t id;
    uint8_t dlc;
    uint8_t data[8];
    uint8_t pad[3];
};

struct CanRingHeader {
    uint32_t magic;   ///< 'ECAN'
    uint32_t version; ///< 1
    uint32_t slots;
    uint32_t reserved;
    std::atomic<uint64_t> written; ///< frames written so far
};

class CanRing {
public:
    static constexpr uint32_t kMagic = 0x4E414345; // "ECAN"

    /// Writer: creates the ring and its eventfd.
    static CanRing create(uint32_t slots)
    {
        CanRing r;
        r.slots_ = slots;
        r.size_ = sizeof(CanRingHeader) + sizeof(CanSlot) * slots;
        r.fd_ = memfd_create("esca-can-ring", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if (r.fd_ < 0 || ftruncate(r.fd_, static_cast<off_t>(r.size_)) < 0)
            throw std::runtime_error("cannot create the CAN ring");
        // Readers may not grow or shrink it under the writer.
        fcntl(r.fd_, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL);
        r.map(PROT_READ | PROT_WRITE);
        auto *h = r.header();
        h->magic = kMagic;
        h->version = 1;
        h->slots = slots;
        h->written.store(0);
        r.event_ = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);
        return r;
    }

    /// Reader: maps a ring received over D-Bus (fds are dup'd by the caller).
    static CanRing attach(int memfd, int eventFd)
    {
        CanRing r;
        r.fd_ = memfd;
        r.event_ = eventFd;
        struct stat st {};
        if (fstat(memfd, &st) < 0 || st.st_size < static_cast<off_t>(sizeof(CanRingHeader)))
            throw std::runtime_error("not a CAN ring");
        r.size_ = sizeof(CanRingHeader);
        r.map(PROT_READ);
        const uint32_t slots = r.header()->slots;
        if (r.header()->magic != kMagic)
            throw std::runtime_error("not a CAN ring");
        munmap(r.base_, r.size_);
        r.base_ = nullptr;
        if (slots == 0 || st.st_size < static_cast<off_t>(sizeof(CanRingHeader) + sizeof(CanSlot) * uint64_t(slots)))
            throw std::runtime_error("CAN ring is shorter than its header says");
        r.slots_ = slots;
        r.size_ = sizeof(CanRingHeader) + sizeof(CanSlot) * slots;
        r.map(PROT_READ);
        r.read_ = r.header()->written.load();
        return r;
    }

    CanRing(CanRing &&o) noexcept { *this = std::move(o); }
    CanRing &operator=(CanRing &&o) noexcept
    {
        std::swap(base_, o.base_);
        std::swap(size_, o.size_);
        std::swap(fd_, o.fd_);
        std::swap(event_, o.event_);
        std::swap(slots_, o.slots_);
        std::swap(read_, o.read_);
        return *this;
    }
    ~CanRing()
    {
        if (base_)
            munmap(base_, size_);
        if (fd_ >= 0)
            ::close(fd_);
        if (event_ >= 0)
            ::close(event_);
    }

    int memfd() const { return fd_; }
    int eventFd() const { return event_; }

    void push(uint32_t id, const uint8_t *data, uint8_t dlc, uint64_t tsNs)
    {
        auto *h = header();
        const uint64_t n = h->written.load(std::memory_order_relaxed);
        CanSlot &s = slot(n);
        s.seq = n + 1;
        s.tsNs = tsNs;
        s.id = id;
        s.dlc = dlc > 8 ? 8 : dlc;
        std::memcpy(s.data, data, s.dlc);
        h->written.store(n + 1, std::memory_order_release);
        const uint64_t one = 1;
        (void)!::write(event_, &one, sizeof one);
    }

    /// Next frame for this reader; `lost` counts frames overwritten before
    /// they were read. False when there is nothing new.
    bool next(CanSlot &out, uint64_t &lost)
    {
        const uint64_t written = header()->written.load(std::memory_order_acquire);
        lost = 0;
        if (read_ >= written)
            return false;
        if (written - read_ > slots_) {
            lost = written - read_ - slots_;
            read_ = written - slots_;
        }
        out = slot(read_);
        ++read_;
        return true;
    }

    /// Clears the eventfd after a wake-up.
    void drainEvent()
    {
        uint64_t v;
        (void)!::read(event_, &v, sizeof v);
    }

private:
    CanRing() = default;
    void map(int prot)
    {
        base_ = mmap(nullptr, size_, prot, MAP_SHARED, fd_, 0);
        if (base_ == MAP_FAILED) {
            base_ = nullptr;
            throw std::runtime_error("cannot map the CAN ring");
        }
    }
    CanRingHeader *header() const { return static_cast<CanRingHeader *>(base_); }
    CanSlot &slot(uint64_t n) const
    {
        return reinterpret_cast<CanSlot *>(static_cast<char *>(base_) + sizeof(CanRingHeader))[n % slots_];
    }

    void *base_ = nullptr;
    std::size_t size_ = 0;
    int fd_ = -1, event_ = -1;
    uint32_t slots_ = 0;
    uint64_t read_ = 0;
};

} // namespace esca::bus
