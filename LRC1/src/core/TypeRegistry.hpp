#pragma once

#include "Types.hpp"
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <string>
#include <unordered_map>

namespace artyshock {

enum class Demo { Frunze,MEGA };

struct TypeInfo {
    using CreateFn = Ptr<RefCounted> (*)();

    std::string name;
    std::string base_name;
    // Values describe the serialized 32-bit releases. Native allocation
    // always uses the actual C++ type of this build.
    uint32_t frunze_size=0,mega_size=0;
    CreateFn create_fn = nullptr;
    uint32_t sizeFor(Demo demo) const { return demo==Demo::Frunze?frunze_size:mega_size; }
};

class TypeRegistry {
public:
    static TypeRegistry& instance();

    void registerType(TypeInfo info);
    const TypeInfo* find(const std::string& name) const;
    std::size_t factoryCount() const;
    const TypeInfo* find(const std::string& name,Demo demo) const;
    size_t typeCount(Demo demo,bool concreteOnly=false) const;
    bool isA(const std::string& derived,const std::string& base,Demo demo) const;

    // Returns a new, independently owned SDK object. Missing classes and
    // incompatible requests return an empty handle, with no registration in
    // the world. The caller initializes resources and adds entities as needed.
    template<class T = RefCounted>
    [[nodiscard]] Ptr<T> create(const std::string& name) const {
        static_assert(std::is_base_of_v<RefCounted, T>, "SDK objects must be reference counted");
        const auto* info = find(name);
        if (!info || !info->create_fn) return {};
        auto object = info->create_fn();
        if constexpr (std::is_same_v<T, RefCounted>) return object;
        return Ptr<T>(dynamic_cast<T*>(object.get()));
    }

    template<class T = RefCounted>
    [[nodiscard]] Ptr<T> createFor(const std::string& name,Demo demo) const {
        return find(name,demo)?create<T>(name):Ptr<T>{};
    }

    // Legacy opaque handle. Each successful createInstance must be paired
    // with destroyInstance once. Prefer create<T>() for C++ clients.
    [[nodiscard]] void* createInstance(const std::string& name) const;
    static void destroyInstance(void* handle) noexcept;
    const std::unordered_map<std::string, TypeInfo>& all() const { return types_; }

private:
    TypeRegistry();
    std::unordered_map<std::string, TypeInfo> types_;
};

void registerAllOriginalClasses();

} // namespace artyshock
