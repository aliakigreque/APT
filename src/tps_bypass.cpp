// Conflict-safe TPS bypass implementation for Geometry Dash 2.2091 (Windows x64).

#include "tps_bypass.hpp"

#include "log.hpp"

#include <Geode/Geode.hpp>
#include <Geode/loader/Hook.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <vector>

using namespace geode::prelude;

namespace ap::tps_bypass {

    namespace {
        constexpr double kVanillaTps = 240.0;
        constexpr double kTpsEpsilon = 1e-6;
        constexpr double kMinTps = 10.0;
        constexpr double kMaxTps = 10000.0;

        // Verified against GeometryDash.exe 2.2091 (ImageBase 0x140000000).
        // 0x1403408df..0x140340921 (66 bytes) computes edi = max(1, roundf(dt*240/min(tw,1))).
        // Instruction at 0x140340921 is `mov [rsp+0x24], edi`, so writing edi and jumping there
        // sets both edi and [rsp+0x24]. xmm10 is overwritten at 0x140340a30 before any read,
        // and rax is volatile across the roundf call at 0x14034090f.
        [[maybe_unused]] constexpr uintptr_t kStepCountPatchRva = 0x3408df;
        [[maybe_unused]] constexpr size_t kStepCountPatchLen = 0x42;
        [[maybe_unused]] constexpr size_t kCbfPatchSubOffset = 0x340915 - 0x3408df;

        [[maybe_unused]] constexpr std::array<uint8_t, kStepCountPatchLen> kVanillaStepBytes = {
            0xf3, 0x0f, 0x10, 0x86, 0x30, 0x03, 0x00, 0x00,
            0xf3, 0x44, 0x0f, 0x10, 0x15, 0x90, 0x47, 0x4f,
            0x00, 0xf3, 0x41, 0x0f, 0x5d, 0xc2, 0x0f, 0x5a,
            0xc0, 0x41, 0x0f, 0x28, 0xcf, 0xf2, 0x0f, 0x5e,
            0xc8, 0xf2, 0x0f, 0x59, 0x0d, 0xe8, 0x49, 0x4f,
            0x00, 0x0f, 0x57, 0xc0, 0xf2, 0x0f, 0x5a, 0xc1,
            0xff, 0x15, 0x73, 0xdb, 0x38, 0x00, 0x41, 0x0f,
            0x28, 0xca, 0xf3, 0x0f, 0x5f, 0xc8, 0xf3, 0x0f,
            0x2c, 0xf9,
        };

        [[maybe_unused]] constexpr std::array<char const*, 3> kKnownConflictMods = {
            "eclipse.eclipse-menu",
            "syzzi.click_between_frames",
            "zilko.xdbot",
        };

        std::mutex s_mx;
        bool s_initialized = false;
        std::atomic<bool> s_active{false};
        std::atomic<double> s_activeTps{kVanillaTps};
        std::atomic<bool> s_conflict{false};
        std::string s_conflictReason;

        alignas(4) std::atomic<uint32_t> s_expectedSteps{1};
        static_assert(sizeof(s_expectedSteps) == sizeof(uint32_t), "s_expectedSteps must be 4 bytes for patched mov edi, [rax]");

        thread_local bool tl_drivingUpdate = false;
        thread_local int tl_drivingSteps = 1;
        thread_local double tl_drivingTps = kVanillaTps;

#ifdef GEODE_IS_WINDOWS
        Patch* s_patch = nullptr;

        double clampTps(double tps) {
            if (!std::isfinite(tps)) return kVanillaTps;
            return std::clamp(tps, kMinTps, kMaxTps);
        }

        bool needsPatch(double targetTps, bool enabled) {
            return enabled && std::abs(clampTps(targetTps) - kVanillaTps) >= kTpsEpsilon;
        }

        std::string loadedConflictModsText() {
            std::string found;
            auto* loader = Loader::get();
            if (!loader) return found;
            for (char const* id : kKnownConflictMods) {
                if (loader->getLoadedMod(id)) {
                    if (!found.empty()) found += ", ";
                    found += id;
                }
            }
            return found;
        }

        uint8_t* patchAddress() {
            return reinterpret_cast<uint8_t*>(geode::base::get() + kStepCountPatchRva);
        }

        bool bytesMatchVanilla(uint8_t const* addr, size_t* outFirstDiff = nullptr) {
            for (size_t i = 0; i < kStepCountPatchLen; ++i) {
                if (addr[i] != kVanillaStepBytes[i]) {
                    if (outFirstDiff) *outFirstDiff = i;
                    return false;
                }
            }
            return true;
        }

        ByteVector buildPatchPayload() {
            ByteVector bytes(kStepCountPatchLen, 0x90);
            // movabs rax, &s_expectedSteps
            bytes[0] = 0x48;
            bytes[1] = 0xB8;
            uint64_t const ptr = reinterpret_cast<uint64_t>(&s_expectedSteps);
            std::memcpy(&bytes[2], &ptr, sizeof(ptr));
            // mov edi, dword ptr [rax]
            bytes[10] = 0x8B;
            bytes[11] = 0x38;
            // jmp rel32 to addr + 0x42 (0x340921)
            bytes[12] = 0xE9;
            int32_t const rel = static_cast<int32_t>(kStepCountPatchLen - 17);
            std::memcpy(&bytes[13], &rel, sizeof(rel));
            return bytes;
        }

        void setConflictLocked(std::string reason) {
            s_conflictReason = std::move(reason);
            s_conflict.store(true, std::memory_order_release);
            s_active.store(false, std::memory_order_release);
            s_activeTps.store(kVanillaTps, std::memory_order_release);
        }

        void clearConflictLocked() {
            s_conflictReason.clear();
            s_conflict.store(false, std::memory_order_release);
        }

        void disablePatchLocked() {
            if (s_patch && s_patch->isEnabled()) {
                auto res = s_patch->disable();
                if (!res) {
                    Log::printf("tps bypass: failed to disable patch: {}", res.unwrapErr().toString());
                } else {
                    Log::print("tps bypass: disabled (restored vanilla 240 TPS step loop)");
                }
            }
            s_active.store(false, std::memory_order_release);
            s_activeTps.store(kVanillaTps, std::memory_order_release);
            s_expectedSteps.store(1u, std::memory_order_relaxed);
        }

        void applyLocked(double targetTps, bool enabled, bool startupLog) {
            double const clamped = clampTps(targetTps);
            bool const wantPatch = needsPatch(clamped, enabled);
            std::string const loadedMods = loadedConflictModsText();

            if (!wantPatch) {
                disablePatchLocked();
                // Probe vanilla bytes on startup so diagnostics clearly show external mod state.
                if (startupLog) {
                    size_t firstDiff = 0;
                    if (!bytesMatchVanilla(patchAddress(), &firstDiff)) {
                        std::string const detail = fmt::format(
                            "external patch detected at 0x{:x} (offset +0x{:x}{})",
                            kStepCountPatchRva + firstDiff,
                            firstDiff,
                            loadedMods.empty() ? std::string() : fmt::format("; loaded: {}", loadedMods));
                        setConflictLocked(detail);
                        Log::printf("tps bypass: idle (240 TPS); {}", detail);
                    } else {
                        clearConflictLocked();
                        Log::printf("tps bypass: ready (vanilla GD 2.2091 bytes verified at 0x{:x}; disabled at {}){}",
                                    kStepCountPatchRva,
                                    enabled ? "240 TPS" : "off",
                                    loadedMods.empty() ? std::string() : fmt::format(" [mods loaded: {}]", loadedMods));
                    }
                } else if (!s_patch) {
                    clearConflictLocked();
                }
                return;
            }

            // Already enabled with our patch: just update the target TPS.
            if (s_patch && s_patch->isEnabled()) {
                s_activeTps.store(clamped, std::memory_order_release);
                s_active.store(true, std::memory_order_release);
                clearConflictLocked();
                Log::printf("tps bypass: updated target TPS to {:g}", clamped);
                return;
            }

            // Re-verify vanilla bytes before creating or enabling our patch.
            size_t firstDiff = 0;
            if (!bytesMatchVanilla(patchAddress(), &firstDiff)) {
                std::string const site = (firstDiff >= kCbfPatchSubOffset) ? "CBF-style 0x340915 region" : "0x3408df region";
                std::string const reason = fmt::format(
                    "bytes modified at 0x{:x} ({}{}) - deferring to external mod",
                    kStepCountPatchRva + firstDiff,
                    site,
                    loadedMods.empty() ? std::string() : fmt::format("; loaded: {}", loadedMods));
                setConflictLocked(reason);
                Log::printf("tps bypass: WARNING {}", reason);
                return;
            }

            if (!s_patch) {
                auto patch = Patch::create(patchAddress(), buildPatchPayload());
                if (!patch) {
                    setConflictLocked("failed to create Geode patch object");
                    Log::print("tps bypass: WARNING failed to create patch object; deferring");
                    return;
                }
                patch->setAutoEnable(false);
                auto claimed = Mod::get()->claimPatch(std::move(patch));
                if (!claimed) {
                    std::string const reason = fmt::format(
                        "failed to claim patch ({}) - deferring",
                        claimed.unwrapErr());
                    setConflictLocked(reason);
                    Log::printf("tps bypass: WARNING {}", reason);
                    return;
                }
                s_patch = claimed.unwrap();
            }

            auto enabledRes = s_patch->enable();
            if (!enabledRes) {
                std::string const reason = fmt::format(
                    "patch conflict ({}) - deferring",
                    enabledRes.unwrapErr().toString());
                setConflictLocked(reason);
                Log::printf("tps bypass: WARNING {}", reason);
                return;
            }

            clearConflictLocked();
            s_expectedSteps.store(1u, std::memory_order_relaxed);
            s_activeTps.store(clamped, std::memory_order_release);
            s_active.store(true, std::memory_order_release);
            Log::printf("tps bypass: enabled at {:g} TPS (vanilla bytes verified at 0x{:x}){}",
                        clamped,
                        kStepCountPatchRva,
                        loadedMods.empty() ? std::string() : fmt::format(" [mods loaded: {}]", loadedMods));
        }
#endif
    }

    void init(double targetTps, bool enabled) {
        std::lock_guard<std::mutex> lock(s_mx);
        s_initialized = true;
#ifdef GEODE_IS_WINDOWS
        applyLocked(targetTps, enabled, true);
#else
        (void)targetTps;
        (void)enabled;
        s_active.store(false, std::memory_order_release);
        s_activeTps.store(kVanillaTps, std::memory_order_release);
        s_conflict.store(false, std::memory_order_release);
        s_conflictReason.clear();
#endif
    }

    void sync(double targetTps, bool enabled) {
        std::lock_guard<std::mutex> lock(s_mx);
        if (!s_initialized) return;
#ifdef GEODE_IS_WINDOWS
        applyLocked(targetTps, enabled, false);
#else
        (void)targetTps;
        (void)enabled;
#endif
    }

    bool isInitialized() {
        std::lock_guard<std::mutex> lock(s_mx);
        return s_initialized;
    }

    bool isActive() {
        return s_active.load(std::memory_order_acquire);
    }

    double activeTps() {
        return s_activeTps.load(std::memory_order_acquire);
    }

    bool conflictDetected() {
        return s_conflict.load(std::memory_order_acquire);
    }

    std::string conflictReason() {
        std::lock_guard<std::mutex> lock(s_mx);
        return s_conflictReason;
    }

    void setExpectedSteps(int steps) {
        s_expectedSteps.store(static_cast<uint32_t>(std::max(1, steps)), std::memory_order_relaxed);
    }

    bool consumeDrivenStep(int& outSteps, double& outTps) {
        if (!tl_drivingUpdate) return false;
        tl_drivingUpdate = false;
        outSteps = tl_drivingSteps;
        outTps = tl_drivingTps;
        return true;
    }

    DrivenStepScope::DrivenStepScope(int steps, double tps) {
        if (!isActive()) return;
        m_engaged = true;
        m_prevActive = tl_drivingUpdate;
        m_prevSteps = tl_drivingSteps;
        m_prevTps = tl_drivingTps;
        tl_drivingUpdate = true;
        tl_drivingSteps = std::max(1, steps);
        tl_drivingTps = (std::isfinite(tps) && tps > 0.0) ? tps : activeTps();
        setExpectedSteps(tl_drivingSteps);
    }

    DrivenStepScope::~DrivenStepScope() {
        if (!m_engaged) return;
        tl_drivingUpdate = m_prevActive;
        tl_drivingSteps = m_prevSteps;
        tl_drivingTps = m_prevTps;
    }

}
