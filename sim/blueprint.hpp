#pragma once
#include "model.hpp"
#include "recipes.hpp"
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace pg::builder {
// The code describes the lane and launch only. Tires, driving aids,
// payload, temperature and any other personal settings stay local.
enum class Kit:uint8_t { Personal, Road, Circuit, Raised, High, Count };
struct Plan {
    Track track{};
    int kmh=0,cm=0;
    Kit kit=Kit::Personal;
    Weather sky=Weather::Clear;
    bool operator==(const Plan&)const=default;
    bool valid()const;
    std::optional<Suspension> suspension()const;
    int match()const;
    std::string code()const;
    static std::optional<Plan> parse(std::string_view text);
};
inline constexpr auto choices=int(recipes.size());
Plan preset(int n);
struct Recent {
    static constexpr int limit=6;
    std::array<Plan,limit> plans{};
    int n=0;
    bool loadedBackup=false;
    bool insert(const Plan& p);
    void open(const std::filesystem::path& dir);
    bool save(const std::filesystem::path& dir)const;
    int index(const Plan& p)const;
};
} // namespace pg::builder
