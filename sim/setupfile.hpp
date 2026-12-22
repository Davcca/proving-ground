#pragma once
#include "model.hpp"
#include <cstddef>
#include <cstring>

namespace pg::wire {
// Keep the original 248-byte setup and append a lane only for drives
// that use one. The order here is also the order in the replay digest.
// This preserves previous recording files and their car hashes.
struct Configuration {
    static constexpr size_t prefix=offsetof(Setup,road)+offsetof(Road,track);
    static constexpr size_t suffix=offsetof(Setup,coldKPa);
    static constexpr size_t base=prefix+sizeof(Setup)-suffix;
    std::array<std::byte,base> car;
    builder::Track track{};
    static constexpr size_t size(bool extended){return base+(extended?sizeof(builder::Track):0);}
    size_t bytes()const{return size(track.enabled);}
    Configuration()=default;
    explicit Configuration(const Setup& s):track(s.road.track){
        auto src=reinterpret_cast<const std::byte*>(&s);
        std::memcpy(car.data(),src,prefix);
        std::memcpy(car.data()+prefix,src+suffix,sizeof(Setup)-suffix);
    }
    void apply(Setup& s)const{
        auto dst=reinterpret_cast<std::byte*>(&s);
        std::memcpy(dst,car.data(),prefix);
        std::memcpy(dst+suffix,car.data()+prefix,sizeof(Setup)-suffix);
        s.road.track=track;
    }
    uint64_t hash()const{return digest(this,bytes());}
};
static_assert(std::is_trivially_copyable_v<Setup>&&std::is_standard_layout_v<Setup>);
static_assert(Configuration::base==248&&Configuration::prefix==136);
static_assert(offsetof(Configuration,track)==Configuration::base);
static_assert(sizeof(Configuration)==Configuration::size(true)&&sizeof(Configuration)==sizeof(Setup));
} // namespace pg::wire
