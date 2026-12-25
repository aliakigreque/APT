// Declaration of the mod settings and the actions bound to keys.

#pragma once

#include <Geode/Geode.hpp>

#include <algorithm>
#include <cmath>
#include <string>

namespace ap {

    struct Settings {
        int maxCps = 12;
        int beamWidth = 150;
        int timeLimit = 0;

        bool tpsBypass = false;
        double tpsValue = 240.0;
        bool centerClicks = false;
        bool humanClicks = false;
        bool antiSecretWay = true;

        bool safeMode = true;
        bool autoReset = false;
        bool saveOnDeath = false;

        bool fastSearch = false;
        bool overlay = true;
        bool showStatus = true;
        int statusCorner = 0;

        static Settings& get();
        void reload();

        double configuredTps() const;
        double effectiveTps() const;

        // min ticks between two presses at the active TPS (exact 240 / maxCps at 240 TPS)
        int minGapTicks() const {
            if (maxCps <= 0) return 1;
            double const tps = effectiveTps();
            if (tps == 240.0) return std::max(1, 240 / maxCps);
            return std::max(1, static_cast<int>(std::llround(tps / static_cast<double>(maxCps))));
        }
    };

    inline constexpr char const* kStatusCorners[] = {"Top left", "Top right", "Bottom left", "Bottom right"};

    enum class Action { Menu, Live, Edit, Offline, Play, Export, Record, Count };
    char const* actionSettingKey(Action a);
    char const* actionLabel(Action a);
    std::string keyName(Action a);
    void refreshKeyNames();

    void resetSettingsToDefaults();
    void resetKeysToDefaults();

}
