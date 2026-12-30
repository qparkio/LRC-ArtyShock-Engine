#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_map>

namespace artyshock {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Quat {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 1.0f;
};

struct Mat4 {
    float m[16]{
        1, 0, 0, 0,
        0, 1, 0, 0,
        0, 0, 1, 0,
        0, 0, 0, 1
    };
};

/// Intrusive reference-counted base matching LadaRacing.exe vtable slots [2..4]
/// (0x00401160 addRef, 0x004011e0 release, 0x00401260 getRefCount).
class RefCounted {
public:
    virtual ~RefCounted() = default;

    void addRef() { ++ref_count_; }

    void release() {
        if (--ref_count_ == 0) {
            delete this;
        }
    }

    int32_t getRefCount() const { return ref_count_; }

private:
    int32_t ref_count_ = 0;
};

template <typename T>
class Ptr {
public:
    Ptr() = default;
    Ptr(T* p) : ptr_(p) {
        if (ptr_) ptr_->addRef();
    }
    Ptr(const Ptr& o) : ptr_(o.ptr_) {
        if (ptr_) ptr_->addRef();
    }
    template <typename U>
    Ptr(const Ptr<U>& o) : ptr_(o.get()) {
        if (ptr_) ptr_->addRef();
    }
    Ptr(Ptr&& o) noexcept : ptr_(o.ptr_) { o.ptr_ = nullptr; }
    ~Ptr() {
        if (ptr_) ptr_->release();
    }

    Ptr& operator=(T* p) {
        if (ptr_ != p) {
            if (p) p->addRef();
            if (ptr_) ptr_->release();
            ptr_ = p;
        }
        return *this;
    }
    Ptr& operator=(const Ptr& o) { return (*this = o.ptr_); }
    Ptr& operator=(Ptr&& o) noexcept {
        if (this != &o) {
            if (ptr_) ptr_->release();
            ptr_ = o.ptr_;
            o.ptr_ = nullptr;
        }
        return *this;
    }

    T* get() const { return ptr_; }
    T* operator->() const { return ptr_; }
    T& operator*() const { return *ptr_; }
    explicit operator bool() const { return ptr_ != nullptr; }

private:
    T* ptr_ = nullptr;
};

/// Interned string pool reconstructed from 0x00401e70 / 0x00402160 / 0x00402e60.
class NamePool {
public:
    static NamePool& instance() {
        static NamePool pool;
        return pool;
    }

    const std::string* intern(const std::string& s) {
        auto it = entries_.find(s);
        if (it != entries_.end()) return &it->first;
        auto [ins, _] = entries_.emplace(s, 1);
        return &ins->first;
    }

private:
    std::unordered_map<std::string, uint32_t> entries_;
};

} // namespace artyshock
