// Path conversions between std::filesystem::path and Geode 6's asp::fs::Path.

#pragma once

#include <Geode/Geode.hpp>
#include <asp/fs/std.hpp>

#include <filesystem>
#include <string>

namespace ap {

    // returns the mod's save folder
    inline std::filesystem::path saveDir() {
        return std::filesystem::path(geode::Mod::get()->getSaveDir().native());
    }

    // converts a path for Geode's file functions
    inline asp::fs::Path geodePath(std::filesystem::path const& path) {
        return asp::fs::Path::fromStdPath(path);
    }

    // converts a path to UTF-8 text
    inline std::string pathText(std::filesystem::path const& path) {
#ifdef GEODE_IS_WINDOWS
        return geode::utils::string::wideToUtf8(path.native());
#else
        return path.string();
#endif
    }

}
