// Types, level maps and helpers shared by the search files (search*.cpp), and the SearchRun class whose stages they define. Only those files include it; the rest of the simulator goes through search.hpp.

#pragma once
#include "search.hpp"
#include "triggers.hpp"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <limits>
#include <chrono>
#include <cmath>
#include <condition_variable>
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#include <immintrin.h>
#endif
#include <cstdlib>
#include <cstdio>
#include <deque>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <map>
#include <array>
#include <set>
#include <optional>
#include <functional>

namespace ap::sim::search_impl {
    // 4 seconds of play at the game's 240 steps per second: how far back a restart or a revisit kill still counts as recent
    constexpr int kFourSeconds = 4 * 240;

    struct Key {
        int32_t x;
        int32_t y;
        int32_t v;
        uint32_t flags;
        uint64_t extra;
        // true if both search keys are equal
        bool operator==(Key const& other) const {
            return x == other.x && y == other.y && v == other.v && flags == other.flags && extra == other.extra;
        }
    };

    struct KeyHash {
        // splitmix64 mixer
        static uint64_t splitmix(uint64_t z) {
            z += 0x9e3779b97f4a7c15ull;
            z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
            z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
            return z ^ (z >> 31);
        }

        // hash of a search key
        size_t operator()(Key const& k) const {
            uint64_t h =
                    splitmix((static_cast<uint64_t>(static_cast<uint32_t>(k.x)) << 32) | static_cast<uint32_t>(k.y));
            h ^= splitmix((static_cast<uint64_t>(static_cast<uint32_t>(k.v)) << 32) | k.flags);
            h = splitmix(h ^ k.extra);
            return static_cast<size_t>(h);
        }
    };

    template <class V>
    class KeyTable {
    public:
        // empties the table
        void clear() {
            ++m_gen;
            if (m_gen == 0) {
                for (auto& e : m_slots) e.gen = 0;
                m_gen = 1;
            }
            m_count = 0;
        }

        // finds (key, trigH) or inserts it with value, returns (value pointer, was already there)
        std::pair<V*, bool> findOrInsert(Key const& k, uint32_t trigH, uint64_t hash, V value) {
            if ((m_count + 1) * 2 > m_slots.size()) grow();
            size_t const mask = m_slots.size() - 1;
            size_t i = static_cast<size_t>(hash) & mask;
            for (;;) {
                Slot& s = m_slots[i];
                if (s.gen != m_gen) {
                    s.gen = m_gen;
                    s.key = k;
                    s.hash = hash;
                    s.value = value;
                    s.trigH = trigH;
                    ++m_count;
                    return {&s.value, false};
                }
                if (s.hash == hash && s.trigH == trigH && s.key == k) return {&s.value, true};
                i = (i + 1) & mask;
            }
        }

        std::pair<V*, bool> findOrInsert(Key const& k, V value) {
            return findOrInsert(k, 0u, static_cast<uint64_t>(KeyHash{}(k)), value);
        }

    private:
        struct Slot {
            Key key;
            uint64_t hash = 0;
            V value;
            uint32_t trigH = 0;
            uint32_t gen = 0;
        };
        std::vector<Slot> m_slots = std::vector<Slot>(1024);
        uint32_t m_gen = 1;
        size_t m_count = 0;

        // doubles the size and puts back the current keys without re-hashing
        void grow() {
            std::vector<Slot> old = std::move(m_slots);
            m_slots.assign(old.size() * 2, Slot{});
            m_count = 0;
            size_t const mask = m_slots.size() - 1;
            for (auto const& e : old) {
                if (e.gen != m_gen) continue;
                size_t i = static_cast<size_t>(e.hash) & mask;
                while (m_slots[i].gen == m_gen) i = (i + 1) & mask;
                m_slots[i] = e;
                ++m_count;
            }
        }
    };

    Key makeKey(Game const& g, float quantY, float quantV);

    struct Band {
        float lo = 0;
        float hi = 0;
        int n = 0;
    };

    constexpr float kBandW = 300.f;

    constexpr float kBandMargin = 210.f;

    struct EmptyGrid {
        static constexpr float kCell = 30.f;
        float x0 = 0;
        float y0 = 0;
        int nx = 0;
        int ny = 0;
        std::vector<uint8_t> d;

        // distance at a point, 255 outside the grid
        int at(float x, float y) const {
            int const cx = static_cast<int>(std::floor((x - x0) / kCell));
            int const cy = static_cast<int>(std::floor((y - y0) / kCell));
            if (cx < 0 || cy < 0 || cx >= nx || cy >= ny) return 255;
            return d[static_cast<size_t>(cy) * static_cast<size_t>(nx) + static_cast<size_t>(cx)];
        }
    };

    constexpr int kEmptyCells = 5;

    struct Extent {
        float x0 = 0;
        float groundY = 105.f;
        std::vector<float> lo;
        std::vector<float> hi;
    };

    void buildExtent(World const& w, Extent& extent, float groundY);

    // returns true if a player is above or below the level extent by more than margin (half margin when flying)
    inline bool outsideExtent(Game const& g, Extent const& extent, float margin) {
        if (extent.lo.empty() || g.p1.isSideways) return false;
        auto out = [&](Player const& p) {
            float const localMargin = (p.isShip || p.isBird || p.isDart || p.isSwing) ? margin * 0.5f : margin;
            long const col = static_cast<long>((p.x - extent.x0) / 30.f);
            if (col < 0 || col >= static_cast<long>(extent.lo.size())) return false;
            if (extent.hi[static_cast<size_t>(col)] < extent.lo[static_cast<size_t>(col)]) return false;
            if (p.y < extent.groundY + margin) return false;
            return p.y > extent.hi[static_cast<size_t>(col)] + localMargin || p.y < extent.lo[static_cast<size_t>(col)] - localMargin;
        };
        return out(g.p1) || (g.isDualMode && out(g.p2));
    }

    // returns true if a player outside the extent still has trigger moved gameplay on its side
    inline bool movedGameplayNear(Game& g, Extent const& extent, float margin) {
        if (extent.lo.empty() || !g.trig.on || g.p1.isSideways) return false;
        auto side = [&](Player const& p) -> int {
            float const localMargin = (p.isShip || p.isBird || p.isDart || p.isSwing) ? margin * 0.5f : margin;
            long const col = static_cast<long>((p.x - extent.x0) / 30.f);
            if (col < 0 || col >= static_cast<long>(extent.lo.size())) return 0;
            if (extent.hi[static_cast<size_t>(col)] < extent.lo[static_cast<size_t>(col)]) return 0;
            if (p.y < extent.groundY + margin) return 0;
            return p.y > extent.hi[static_cast<size_t>(col)] + localMargin ? 1 : (p.y < extent.lo[static_cast<size_t>(col)] - localMargin ? -1 : 0);
        };
        auto nearOne = [&](Player const& p, int dir) {
            float const localMargin = (p.isShip || p.isBird || p.isDart || p.isSwing) ? margin * 0.5f : margin;
            return dir > 0 ? trigMovedGameplayIn(g, p.x - 150.f, p.x + 150.f, p.y - localMargin, 1e7f) : trigMovedGameplayIn(g, p.x - 150.f, p.x + 150.f, -1e7f, p.y + localMargin);
        };
        int const side1 = side(g.p1);
        int const side2 = g.isDualMode ? side(g.p2) : 0;
        if (side1 == 0 && side2 == 0) return false;
        return (side1 == 0 || nearOne(g.p1, side1)) && (side2 == 0 || nearOne(g.p2, side2));
    }

    struct VoidHull {
        static constexpr float kCol = 30.f;
        static constexpr float kAhead = 3000.f;
        static constexpr float kMargin = 300.f;
        float x0 = 0;
        std::vector<float> top;
        std::vector<float> bot;

        // returns true if the player can never land again
        bool doomed(Player const& p) const {
            if (top.empty() || p.isShip || p.isBird || p.isDart || p.isSwing || p.isSideways) return false;
            int const col = static_cast<int>(std::floor((p.x - x0) / kCol));
            if (col < 0 || static_cast<size_t>(col) >= top.size()) return false;
            if (!p.isUpsideDown) return p.y < bot[static_cast<size_t>(col)] - kMargin && p.yVelocity <= 0.0;
            return p.y > top[static_cast<size_t>(col)] + kMargin && p.yVelocity >= 0.0;
        }
    };

    void buildVoidHull(World const& w, VoidHull& hull, std::vector<std::array<float, 4>> const& excluded = {});

    struct LevelPresence {
        static constexpr float kBin = 50.f;
        float yBase = 0.f;
        int nBins = 0;
        int nWords = 0;
        int nCols = 0;
        bool ySec = false;
        std::vector<uint64_t> col;
        std::vector<uint8_t> geoCol;
        std::vector<uint8_t> game;

        // true if the presence map was built
        bool ok() const { return nCols > 0 && nWords > 0; }

        // returns true if the object counts for presence
        static bool isGame(Obj const& o) {
            if (o.isSpeedPortal()) return true;
            switch (o.type) {
            case Decoration:
            case Modifier:
            case CollisionObject:
            case EnterEffectObject:
                return false;
            default:
                break;
            }
            return !(o.rect.w > 3000.f || o.rect.h > 3000.f);
        }

        // height bin of y
        int binOf(float y) const { return static_cast<int>(std::floor((y - yBase) / kBin)); }

        // sets bits first to last
        static void setRange(uint64_t* bits, int first, int last) {
            for (int b = first; b <= last; ++b) bits[static_cast<size_t>(b) >> 6] |= 1ull << (b & 63);
        }

        // returns true if any bit from first to last is set, one word at a time
        static bool anyRange(uint64_t const* bits, int first, int last) {
            for (int b = first; b <= last;) {
                int const word = b >> 6;
                int const lo = b & 63;
                int const hi = std::min(63, last - (word << 6));
                uint64_t const mask = (hi == 63 ? ~0ull : ((1ull << (hi + 1)) - 1)) & ~((1ull << lo) - 1);
                if (bits[word] & mask) return true;
                b = (word + 1) << 6;
            }
            return false;
        }

        // fills the map from the level objects at their start position
        void build(World const& w) {
            game.assign(w.objs.size(), 0);
            float lo = 1e30f;
            float hi = -1e30f;
            float maxX = 0.f;
            for (size_t i = 0; i < w.objs.size(); ++i) {
                Obj const& o = w.objs[i];
                if (!isGame(o)) continue;
                game[i] = 1;
                lo = std::min(lo, o.rect.y);
                hi = std::max(hi, o.rect.maxY());
                maxX = std::max(maxX, o.rect.maxX());
            }
            if (!(lo < hi)) return;
            ySec = w.ySection;
            yBase = std::floor((lo - 3000.f) / kBin) * kBin;
            nBins = std::min(static_cast<int>((hi + 3000.f - yBase) / kBin) + 1, 64 * 64);
            nWords = (nBins + 63) / 64;
            nCols = World::cellOfF(maxX) + 2;
            col.assign(static_cast<size_t>(nCols) * static_cast<size_t>(nWords), 0ull);
            geoCol.assign(static_cast<size_t>(nCols), 0);
            for (size_t i = 0; i < w.objs.size(); ++i) {
                if (!game[i]) continue;
                Rect const& r = w.objs[i].rect;
                int const c0 = World::cellOfF(r.x);
                int const c1 = std::min(std::min(World::cellOfF(r.maxX()), c0 + 30), nCols - 1);
                int const b0 = std::clamp(binOf(r.y), 0, nBins - 1);
                int const b1 = std::clamp(binOf(r.maxY()), 0, nBins - 1);
                for (int c = c0; c <= c1; ++c)
                    setRange(&col[static_cast<size_t>(c) * static_cast<size_t>(nWords)], b0, b1);
                if (isGeometry(w.objs[i]))
                    for (int c = std::max(c0, 0); c <= c1; ++c) geoCol[static_cast<size_t>(c)] = 1;
            }
        }

        // solid blocks, hazards, slopes and breakables (no portals or orbs)
        static bool isGeometry(Obj const& o) {
            switch (o.type) {
            case Solid:
            case Hazard:
            case Slope:
            case AnimatedHazard:
            case Breakable:
                break;
            default:
                return false;
            }
            return !(o.rect.w > 3000.f || o.rect.h > 3000.f);
        }

        // height bins used by the objects of a moved cell at their current position, cached per tick in a flat slab
        uint64_t const* dynBits(Game const& g, std::vector<int> const& cellObjs) const {
            struct E {
                void const* lst;
                uint64_t mv;
                uint64_t dv;
            };
            struct Slot {
                uint64_t h;
                uint32_t idx;
                uint32_t gen;
            };
            static thread_local std::vector<E> entries;
            static thread_local std::vector<uint64_t> flatBits;
            static thread_local std::vector<Slot> table(1024);
            static thread_local uint32_t gen = 1;
            static thread_local int cacheTick = -1;
            static thread_local int cacheWords = 0;
            static thread_local WKey cacheWorld;
            if (cacheTick != g.tick || cacheWorld != g.world || cacheWords != nWords || entries.size() >= 4096) {
                entries.clear();
                ++gen;
                if (gen == 0) {
                    for (auto& s : table) s.gen = 0;
                    gen = 1;
                }
                cacheTick = g.tick;
                cacheWorld = g.world;
                cacheWords = nWords;
            }
            uint64_t const motionVer = g.trig.r().M().ver;
            uint64_t const dynVer = g.trig.d ? g.trig.rd().ver : 0;
            uint64_t const ptr = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(&cellObjs));
            uint64_t const h = KeyHash::splitmix(ptr ^ KeyHash::splitmix(motionVer ^ (dynVer * 0x9e3779b97f4a7c15ull)));
            if ((entries.size() + 1) * 2 > table.size()) {
                std::vector<Slot> old = std::move(table);
                table.assign(old.size() * 2, Slot{});
                size_t const mask = table.size() - 1;
                for (auto const& s : old) {
                    if (s.gen != gen) continue;
                    size_t j = static_cast<size_t>(s.h) & mask;
                    while (table[j].gen == gen) j = (j + 1) & mask;
                    table[j] = s;
                }
            }
            size_t const mask = table.size() - 1;
            size_t pos = static_cast<size_t>(h) & mask;
            for (;;) {
                Slot const& s = table[pos];
                if (s.gen != gen) break;
                if (s.h == h) {
                    E const& e = entries[s.idx];
                    if (e.lst == &cellObjs && e.mv == motionVer && e.dv == dynVer)
                        return flatBits.data() + static_cast<size_t>(s.idx) * static_cast<size_t>(nWords);
                }
                pos = (pos + 1) & mask;
            }
            uint32_t const idx = static_cast<uint32_t>(entries.size());
            size_t const off = static_cast<size_t>(idx) * static_cast<size_t>(nWords);
            size_t const need = off + static_cast<size_t>(nWords);
            if (flatBits.size() < need) flatBits.resize(std::max(need, flatBits.size() * 2));
            uint64_t* bits = flatBits.data() + off;
            std::memset(bits, 0, static_cast<size_t>(nWords) * sizeof(uint64_t));
            World const& w = *g.world;
            for (int objIdx : cellObjs) {
                if (objIdx < 0 || static_cast<size_t>(objIdx) >= game.size() || !game[static_cast<size_t>(objIdx)]) continue;
                Obj const& o = w.objs[static_cast<size_t>(objIdx)];
                double x;
                double y;
                trigSharedPos(g, objIdx, x, y);
                float const dy = static_cast<float>(y - o.posY);
                int const b0 = std::clamp(binOf(o.rect.y + dy), 0, nBins - 1);
                int const b1 = std::clamp(binOf(o.rect.maxY() + dy), 0, nBins - 1);
                setRange(bits, b0, b1);
            }
            entries.push_back(E{&cellObjs, motionVer, dynVer});
            table[pos] = Slot{h, idx, gen};
            return bits;
        }

        // gameplay object in the box x +- rx, y +- ry ? 0 no, 1 yes, 2 no and the stretch has no geometry at all
        int any(Game const& g, float x, float y, float rx, float ry) const {
            int const c0 = World::cellOfF(x - rx);
            int const c1 = World::cellOfF(x + rx);
            int b0 = binOf(y - ry);
            int b1 = binOf(y + ry);
            if (b1 < 0 || b0 >= nBins) return 0;
            b0 = std::max(b0, 0);
            b1 = std::min(b1, nBins - 1);
            for (int c = c0; c <= std::min(c1, nCols - 1); ++c) {
                if (anyRange(&col[static_cast<size_t>(c) * static_cast<size_t>(nWords)], b0, b1)) {
                    return 1;
                }
            }
            if (!g.trig.on || !g.trig.h) return 0;
            if (TrigMotion const& motion = g.trig.r().M(); motion.pset && !motion.pset->collObjs.empty()) {
                for (int idx : motion.pset->collObjs) {
                    if (idx < 0 || static_cast<size_t>(idx) >= game.size() || !game[static_cast<size_t>(idx)]) continue;
                    if (!isGeometry(g.world->objs[static_cast<size_t>(idx)])) continue;
                    Rect const r = trigRect(g, idx);
                    if (r.maxX() >= x - rx && r.x <= x + rx && r.maxY() >= y - ry && r.y <= y + ry) {
                        return 1;
                    }
                }
            }
            auto const& overrides = g.trig.r().M().cellOv;
            if (overrides.items.empty()) return 0;
            for (int c = c0; c <= c1; ++c) {
                auto it = overrides.lower(World::cellKey(c, 0));
                for (; it != overrides.items.end() && it->first < World::cellKey(c + 1, 0); ++it) {
                    if (!it->second.v) continue;
                    if (ySec) {
                        float const cellY = static_cast<float>(it->first - World::cellKey(c, 0)) * 100.f;
                        if (cellY + 300.f < y - ry || cellY - 200.f > y + ry) continue;
                    }
                    if (anyRange(dynBits(g, it->second.v->v), b0, b1)) {
                        return 1;
                    }
                }
            }
            {
                bool const empty = emptyStretch(g, c0, c1);
                return empty ? 2 : 0;
            }
        }

        // returns true if cell columns c0 to c1 have no geometry (static, moved or in the player set)
        bool emptyStretch(Game const& g, int c0, int c1) const {
            if (c0 < 0) return false;
            c1 = std::min(c1, nCols - 1);
            if (c0 > c1) return true;
            for (int c = c0; c <= c1; ++c)
                if (geoCol[static_cast<size_t>(c)]) return false;
            if (g.trig.on && g.trig.h) {
                World const& w = *g.world;
                auto const& overrides = g.trig.r().M().cellOv;
                auto it = overrides.lower(World::cellKey(c0, 0));
                for (; it != overrides.items.end() && it->first < World::cellKey(c1 + 1, 0); ++it)
                    if (it->second.v)
                        for (int idx : it->second.v->v)
                            if (idx >= 0 && static_cast<size_t>(idx) < w.objs.size() &&
                                isGeometry(w.objs[static_cast<size_t>(idx)]))
                                return false;
                if (TrigMotion const& motion = g.trig.r().M(); motion.pset)
                    for (int idx : motion.pset->collObjs) {
                        if (idx < 0 || static_cast<size_t>(idx) >= w.objs.size() ||
                            !isGeometry(w.objs[static_cast<size_t>(idx)]))
                            continue;
                        Rect const r = trigRect(g, idx);
                        if (World::cellOfF(r.maxX()) >= c0 && World::cellOfF(r.x) <= c1) return false;
                    }
            }
            return true;
        }
    };

    struct Attract {
        float x;
        float yLo;
        float yHi;
        bool cone = false;
    };

    struct StructureMap {
        float x0 = 0;
        size_t numCols = 0;
        std::vector<uint32_t> colOff;
        std::vector<std::pair<float, float>> colData;
        std::vector<float> colMinSec;
        std::vector<float> colMaxFirst;
        std::vector<uint32_t> triOff;
        std::vector<std::pair<float, float>> triData;
        std::vector<float> triMaxSec;
        std::vector<uint8_t> triAllTwoLayers;
        std::vector<float> intentLo;
        std::vector<float> intentHi;
        std::vector<uint8_t> intentFromGuide;

        // true if the structure map has no column
        bool empty() const { return numCols == 0; }

        void buildIntent(World const& w);

        // Penalty when player 1 escapes the intended corridor envelope (0 when inside or unconstrained).
        int intentPenalty(Player const& p) const {
            if (intentLo.empty() || numCols == 0 || p.isSideways) return 0;
            long const c = static_cast<long>(std::floor((p.x - x0) / 30.f));
            if (c < 0 || c >= static_cast<long>(numCols)) return 0;
            size_t const cu = static_cast<size_t>(c);
            float const lo = intentLo[cu];
            float const hi = intentHi[cu];
            if (!(lo <= hi)) return 0;
            bool const fly = p.isShip || p.isBird || p.isDart || p.isSwing;
            float const margin = fly ? 90.f : 120.f;
            bool const sep = separated(p.x, p.y, lo, hi);
            float excess = 0.f;
            if (p.y > hi + margin)
                excess = p.y - (hi + margin);
            else if (p.y < lo - margin)
                excess = (lo - margin) - p.y;
            if (!sep && excess <= 0.f) return 0;
            int const dist = static_cast<int>(std::min(200.f, excess / 15.f));
            return (sep ? 18 : 10) + dist;
        }

        // fills the map from the level geometry, flattening columns and pre-sorting 3-column escaped windows
        void build(World const& w) {
            float minX = 1e30f;
            float maxX = -1e30f;
            auto geo = [](Obj const& o) {
                switch (o.type) {
                case Solid:
                case Hazard:
                case Slope:
                case AnimatedHazard:
                case Breakable:
                    break;
                default:
                    return false;
                }
                return !(o.rect.w > 3000.f || o.rect.h > 3000.f);
            };
            for (auto const& o : w.objs)
                if (geo(o)) {
                    minX = std::min(minX, o.rect.x);
                    maxX = std::max(maxX, o.rect.x + o.rect.w);
                }
            if (!(minX < maxX) || maxX - minX > 3.0e6f) return;
            x0 = std::floor(minX / 30.f) * 30.f;
            size_t const n = static_cast<size_t>((maxX - x0) / 30.f) + 2;
            numCols = n;
            std::vector<uint32_t> counts(n, 0);
            for (auto const& o : w.objs) {
                if (!geo(o)) continue;
                size_t const firstCol = static_cast<size_t>(std::max(0.f, (o.rect.x - x0) / 30.f));
                size_t const lastCol =
                        std::min(n - 1, static_cast<size_t>(std::max(0.f, (o.rect.x + o.rect.w - x0) / 30.f)));
                for (size_t c = firstCol; c <= lastCol; ++c) ++counts[c];
            }
            colOff.assign(n + 1, 0);
            for (size_t c = 0; c < n; ++c) colOff[c + 1] = colOff[c] + counts[c];
            std::vector<std::pair<float, float>> raw(colOff[n]);
            std::vector<uint32_t> cursor = colOff;
            for (auto const& o : w.objs) {
                if (!geo(o)) continue;
                size_t const firstCol = static_cast<size_t>(std::max(0.f, (o.rect.x - x0) / 30.f));
                size_t const lastCol =
                        std::min(n - 1, static_cast<size_t>(std::max(0.f, (o.rect.x + o.rect.w - x0) / 30.f)));
                std::pair<float, float> const iv{o.rect.y, o.rect.y + o.rect.h};
                for (size_t c = firstCol; c <= lastCol; ++c) raw[cursor[c]++] = iv;
            }
            // Sort & unique each column, compact into colData.
            colData.clear();
            colData.reserve(raw.size());
            colMinSec.assign(n, 1e30f);
            colMaxFirst.assign(n, -1e30f);
            std::vector<uint32_t> newOff(n + 1, 0);
            for (size_t c = 0; c < n; ++c) {
                auto b = raw.begin() + colOff[c];
                auto e = raw.begin() + colOff[c + 1];
                std::sort(b, e);
                e = std::unique(b, e);
                float mnS = 1e30f;
                float mxF = -1e30f;
                for (auto it = b; it != e; ++it) {
                    if (it->second < mnS) mnS = it->second;
                    if (it->first > mxF) mxF = it->first;
                    colData.push_back(*it);
                }
                colMinSec[c] = mnS;
                colMaxFirst[c] = mxF;
                newOff[c + 1] = static_cast<uint32_t>(colData.size());
            }
            colOff.swap(newOff);
            // Build pre-sorted, deduplicated 3-column windows for zero-alloc O(1)/O(log K) escaped().
            size_t totalTri = 0;
            for (size_t c = 1; c + 1 < n; ++c) totalTri += (colOff[c + 2] - colOff[c - 1]);
            triOff.clear();
            triData.clear();
            triMaxSec.clear();
            triAllTwoLayers.clear();
            if (totalTri <= 8000000u) {
                triOff.assign(n + 1, 0);
                triMaxSec.assign(n, -1e30f);
                triAllTwoLayers.assign(n, 0);
                triData.reserve(totalTri);
                std::vector<std::pair<float, float>> tmp12;
                std::vector<std::pair<float, float>> tmp123;
                for (size_t c = 1; c + 1 < n; ++c) {
                    triOff[c] = static_cast<uint32_t>(triData.size());
                    auto const b0 = colData.begin() + colOff[c - 1];
                    auto const e0 = colData.begin() + colOff[c];
                    auto const b1 = e0;
                    auto const e1 = colData.begin() + colOff[c + 1];
                    auto const b2 = e1;
                    auto const e2 = colData.begin() + colOff[c + 2];
                    if (b0 == e2) continue;
                    tmp12.clear();
                    std::merge(b0, e0, b1, e1, std::back_inserter(tmp12));
                    tmp123.clear();
                    std::merge(tmp12.begin(), tmp12.end(), b2, e2, std::back_inserter(tmp123));
                    tmp123.erase(std::unique(tmp123.begin(), tmp123.end()), tmp123.end());
                    int nl = 0;
                    float top = -1e30f;
                    float mxSec = -1e30f;
                    for (auto const& iv : tmp123) {
                        if (iv.second > mxSec) mxSec = iv.second;
                        if (nl == 0 || iv.first > top + 60.f) {
                            ++nl;
                            top = iv.second;
                        } else if (iv.second > top) {
                            top = iv.second;
                        }
                        triData.push_back(iv);
                    }
                    triMaxSec[c] = mxSec;
                    triAllTwoLayers[c] = nl >= 2 ? 1 : 0;
                }
                if (n > 0) triOff[n] = static_cast<uint32_t>(triData.size());
                if (n > 1) triOff[n - 1] = static_cast<uint32_t>(triData.size());
            }
        }

        // returns true if geometry separates height y from [lo, hi] in the column of x (another floor)
        bool separated(float x, float y, float lo, float hi) const {
            long const c = static_cast<long>(std::floor((x - x0) / 30.f));
            if (c < 0 || c >= static_cast<long>(numCols)) return false;
            size_t const cu = static_cast<size_t>(c);
            for (uint32_t i = colOff[cu], e = colOff[cu + 1]; i < e; ++i) {
                auto const& iv = colData[i];
                if (y > hi && iv.first >= hi && iv.second <= y - 15.f) return true;
                if (y < lo && iv.second <= lo && iv.first >= y + 15.f) return true;
            }
            return false;
        }

        // free interval around height y in the column of x, +-1e30 when there is no geometry on that side
        std::pair<float, float> freeAt(float x, float y) const {
            float lo = -1e30f;
            float hi = 1e30f;
            long const c = static_cast<long>(std::floor((x - x0) / 30.f));
            if (c < 0 || c >= static_cast<long>(numCols)) return {lo, hi};
            size_t const cu = static_cast<size_t>(c);
            for (uint32_t i = colOff[cu], e = colOff[cu + 1]; i < e; ++i) {
                auto const& iv = colData[i];
                if (iv.second <= y + 1.f)
                    lo = std::max(lo, iv.second);
                else if (iv.first >= y - 1.f)
                    hi = std::min(hi, iv.first);
            }
            return {lo, hi};
        }

        // true if any geometry interval in columns [x, x + ahead] overlaps vertical band [yLo, yHi]
        bool anyAhead(float x, float ahead, float yLo, float yHi) const {
            long const c0 = std::max<long>(0, static_cast<long>(std::floor((x - x0) / 30.f)));
            long const c1 = std::min<long>(static_cast<long>(numCols) - 1,
                                           static_cast<long>(std::floor((x + ahead - x0) / 30.f)));
            if (c0 > c1 || numCols == 0) return false;
            for (long c = c0; c <= c1; ++c) {
                size_t const cu = static_cast<size_t>(c);
                for (uint32_t i = colOff[cu], e = colOff[cu + 1]; i < e; ++i) {
                    auto const& iv = colData[i];
                    if (iv.second > yLo && iv.first < yHi) return true;
                }
            }
            return false;
        }

        // true if supporting floor is missing directly below [x, x + ahead] (a pit/drop ahead)
        bool dropAhead(float x, float ahead, float groundY, float footY) const {
            if (footY <= groundY + 1.f) return false;
            long const c0 = std::max<long>(0, static_cast<long>(std::floor((x - x0) / 30.f)));
            long const c1 = std::min<long>(static_cast<long>(numCols) - 1,
                                           static_cast<long>(std::floor((x + ahead - x0) / 30.f)));
            if (c0 > c1 || numCols == 0) return true;
            for (long c = c0; c <= c1; ++c) {
                size_t const cu = static_cast<size_t>(c);
                bool supported = false;
                for (uint32_t i = colOff[cu], e = colOff[cu + 1]; i < e; ++i) {
                    auto const& iv = colData[i];
                    if (iv.second >= footY - 2.f && iv.second <= footY + 2.f) {
                        supported = true;
                        break;
                    }
                }
                if (!supported) return true;
            }
            return false;
        }

        // 1 on the roof of the structure, 2 under its bottom, 0 inside (or nothing around); zero-alloc O(1)/O(log K)
        int escaped(float x, float y, float groundY) const {
            long const c = static_cast<long>(std::floor((x - x0) / 30.f));
            if (c < 1 || c + 1 >= static_cast<long>(numCols)) return 0;
            size_t const cu = static_cast<size_t>(c);
            bool const above = std::max({colMaxFirst[cu - 1], colMaxFirst[cu], colMaxFirst[cu + 1]}) > y + 15.f;
            bool const below = std::min({colMinSec[cu - 1], colMinSec[cu], colMinSec[cu + 1]}) < y - 15.f;
            if (above == below) return 0;
            int numLayers = 0;
            if (!triOff.empty()) {
                auto const* begin = triData.data() + triOff[cu];
                auto const* end = triData.data() + triOff[cu + 1];
                if (begin == end) return 0;
                if (above) {
                    float const thresh = y + 15.f;
                    if (begin->first > thresh) {
                        numLayers = triAllTwoLayers[cu] ? 2 : 1;
                    } else {
                        auto it = std::upper_bound(begin, end, thresh, [](float val, auto const& e) { return val < e.first; });
                        float top = -1e30f;
                        for (; it != end; ++it) {
                            if (numLayers == 0 || it->first > top + 60.f) {
                                ++numLayers;
                                top = it->second;
                            } else if (it->second > top) {
                                top = it->second;
                            }
                            if (numLayers >= 2) break;
                        }
                    }
                } else {
                    float const thresh = y - 15.f;
                    if (triMaxSec[cu] < thresh) {
                        numLayers = triAllTwoLayers[cu] ? 2 : 1;
                    } else {
                        float top = -1e30f;
                        for (auto it = begin; it != end; ++it) {
                            if (!(it->second < thresh)) continue;
                            if (numLayers == 0 || it->first > top + 60.f) {
                                ++numLayers;
                                top = it->second;
                            } else if (it->second > top) {
                                top = it->second;
                            }
                            if (numLayers >= 2) break;
                        }
                    }
                }
            } else {
                static thread_local std::vector<std::pair<float, float>> intervals;
                intervals.clear();
                intervals.insert(intervals.end(), colData.begin() + colOff[cu - 1], colData.begin() + colOff[cu + 2]);
                std::sort(intervals.begin(), intervals.end());
                float top = -1e30f;
                for (auto const& e : intervals) {
                    bool const side = above ? e.first > y + 15.f : e.second < y - 15.f;
                    if (!side) continue;
                    if (numLayers == 0 || e.first > top + 60.f) {
                        ++numLayers;
                        top = e.second;
                    } else {
                        top = std::max(top, e.second);
                    }
                    if (numLayers >= 2) break;
                }
            }
            if (numLayers < 2) return 0;
            if (below) return 1;
            return y > groundY + 600.f ? 2 : 0;
        }
    };

    constexpr float kAttractAhead = 2400.f;

    constexpr float kAttractTol = 90.f;
    constexpr float kAttractCone = 0.3f;
    constexpr int kAttractConeCost = 8;

    constexpr int kRingGap = 6;

    constexpr int kVariants = 2;

    struct Trap {
        float x0;
        float x1;
        int idx;
    };

    struct Cues {
        std::vector<Trap> traps;
        std::vector<World::PortalCluster> const* clusters = nullptr;
        std::vector<World::PortalCluster> extra;
        std::vector<std::pair<float, int>> passX;
        std::vector<std::pair<float, int>> approachX;
        std::vector<Band> bands;
        EmptyGrid empty;
        Extent extent;
        VoidHull voidHull;
        std::vector<Attract> attract;
        LevelPresence presence;
        StructureMap structure;
        float endZoneX = std::numeric_limits<float>::infinity();
        float voidEndX = std::numeric_limits<float>::infinity();
    };

    // lowest x of an end trigger that fires by position, infinity if none
    inline float endActivationX(World const& w) {
        std::unordered_map<int, std::vector<int>> activators;
        auto addTarget = [&](int group, int idx) {
            if (group > 0) activators[group].push_back(idx);
        };
        for (size_t i = 0; i < w.objs.size(); ++i) {
            Obj const& o = w.objs[i];
            if (o.cls != 1) continue;
            switch (o.id) {
            case ObjId::SpawnTrigger:
            case 1595: // Touch
            case ObjId::EventTrigger:
            case ObjId::CountTrigger:
            case ObjId::InstantCountTrigger:
            case ObjId::TimeEventTrigger:
            case ObjId::CollisionTrigger:
                addTarget(w.trigOf(o).targetGroup, static_cast<int>(i));
                break;
            case ObjId::ItemCompareTrigger:
            case ObjId::InstantCollisionTrigger:
            case ObjId::RandomTrigger:
                addTarget(w.trigOf(o).targetGroup, static_cast<int>(i));
                addTarget(w.trigOf(o).centerGroup, static_cast<int>(i));
                break;
            case 3607: // Sequence
                if (ExtProps const* ex = w.extOf(o))
                    if (std::vector<double> const* list = ex->list(435))
                        for (size_t k = 0; k + 1 < list->size(); k += 2)
                            addTarget(static_cast<int>((*list)[k]), static_cast<int>(i));
                break;
            case ObjId::AdvancedRandomTrigger:
                if (ExtProps const* ex = w.extOf(o))
                    if (std::vector<double> const* list = ex->list(152))
                        for (size_t k = 0; k + 1 < list->size(); k += 2)
                            addTarget(static_cast<int>((*list)[k]), static_cast<int>(i));
                break;
            default:
                break;
            }
        }
        float best = std::numeric_limits<float>::infinity();
        for (size_t i = 0; i < w.objs.size(); ++i) {
            if (!(w.objs[i].cls == 1 && w.objs[i].id == ObjId::EndTrigger)) continue;
            std::vector<int> frontier{static_cast<int>(i)};
            std::vector<int> seen;
            for (int depth = 0; depth < 8 && !frontier.empty(); ++depth) {
                std::vector<int> next;
                for (int k : frontier) {
                    if (std::find(seen.begin(), seen.end(), k) != seen.end()) continue;
                    seen.push_back(k);
                    Obj const& o = w.objs[static_cast<size_t>(k)];
                    if (!o.spawnTriggered && !o.touchTriggered) {
                        best = std::min(best, o.x);
                        continue;
                    }
                    if (o.spawnTriggered)
                        for (short group : w.groupsOf(o)) {
                            auto it = activators.find(group);
                            if (it != activators.end()) next.insert(next.end(), it->second.begin(), it->second.end());
                        }
                }
                frontier.swap(next);
            }
        }
        return best;
    }

    // 1 if a learned trigger ahead wants the player at another height, 0 otherwise
    inline int attractCost(Game const& g, Cues const& cues) {
        Player const& p = g.p1;
        if (p.isSideways) return 0;
        bool any = false;
        bool coneMiss = false;
        for (auto const& a : cues.attract) {
            float const ahead = p.isGoingLeft ? (p.x - a.x) : (a.x - p.x);
            if (!(ahead > 0.f && ahead < kAttractAhead)) continue;
            float const dy = p.y < a.yLo ? a.yLo - p.y : (p.y > a.yHi ? p.y - a.yHi : 0.f);
            if (dy <= kAttractTol + (a.cone ? ahead * kAttractCone : 0.f)) return 0;
            any = true;
            if (a.cone) coneMiss = true;
        }
        return any ? (coneMiss ? kAttractConeCost : 1) : 0;
    }

    void buildEmpty(World const& w, EmptyGrid& grid);

    // returns true if the players are at least kEmptyCells cells from any gameplay object
    inline bool farFromLevel(Game const& g, Cues const& cues) {
        if (cues.empty.nx == 0) return false;
        Player const& p = g.p1;
        if (cues.empty.at(p.x, p.y) < kEmptyCells) return false;
        if (g.isDualMode && cues.empty.at(g.p2.x, g.p2.y) < kEmptyCells) return false;
        return true;
    }

    void buildBands(World const& w, std::vector<Band>& out);

    // returns true if player 1 is more than kBandMargin away from the play band of its slice
    inline bool outOfBand(Game const& g, Cues const& cues) {
        Player const& p = g.p1;
        if (p.isSideways || cues.bands.empty()) return false;
        int const b = static_cast<int>(std::floor(p.x / kBandW));
        if (b < 0 || static_cast<size_t>(b) >= cues.bands.size()) return false;
        Band const& band = cues.bands[static_cast<size_t>(b)];
        if (band.n == 0) return false;
        return p.y < band.lo - kBandMargin || p.y > band.hi + kBandMargin;
    }

    int lateSpeedCost(Game const& g, float prevX, Cues const& cues, SearchOptions const& opt);

    int antiSecretBypassCost(Game const& g, float prevX, Cues const& cues, SearchOptions const& opt);

    char modeCharOf(Player const& p);

    uint8_t modeBitOf(Player const& p);

    World::PortalCluster const& clusterOf(Cues const& cues, int k);

    // returns true if the portal would change nothing for player 1 as it is now
    inline bool portalNoOp(Game const& g, Obj const& o) {
        Player const& p = g.p1;
        if (o.cls != 0 && o.cls != 1) return false;
        switch (o.type) {
        case NormalGravityPortal:
            return !p.isUpsideDown;
        case InverseGravityPortal:
            return p.isUpsideDown;
        case RegularSizePortal:
            return !(p.vehicleSize < 1.f);
        case MiniSizePortal:
            return p.vehicleSize < 1.f;
        case ShipPortal:
            return p.isShip;
        case UfoPortal:
            return p.isBird;
        case BallPortal:
            return p.isBall;
        case WavePortal:
            return p.isDart;
        case RobotPortal:
            return p.isRobot;
        case SpiderPortal:
            return p.isSpider;
        case SwingPortal:
            return p.isSwing;
        case CubePortal:
            return !(p.isShip || p.isBird || p.isBall || p.isDart || p.isRobot || p.isSpider || p.isSwing);
        default:
            return false;
        }
    }

    bool prepaid(World::PortalCluster const& c);

    bool portalTakenBy(Game const& g, int idx);

    bool isGameModePortal(int type);

    bool clusterTaken(Game const& g, World::PortalCluster const& c);

    float clusterDy(Game const& g, World::PortalCluster const& c);

    inline std::atomic<float> g_waveExitReach{0.f};

    // vertical reach of a cluster: 160 when flying, 90 on the ground, more for a wave exit portal
    inline float portalReach(Player const& p, World::PortalCluster const& c) {
        if (p.isDart && c.modeOut) {
            float const reach = g_waveExitReach.load(std::memory_order_relaxed);
            if (reach > 160.f) return reach;
        }
        return (p.isShip || p.isBird || p.isDart || p.isSwing) ? 160.f : 90.f;
    }

    bool clusterOwed(Game const& g, World::PortalCluster const& c);

    // returns true if a portal of this type gets the player out of its flying mode
    inline bool flyExitType(Player const& p, int type) {
        bool const ground = type == CubePortal || type == BallPortal || type == RobotPortal || type == SpiderPortal;
        if (p.isDart) return ground || type == ShipPortal || type == UfoPortal || type == SwingPortal;
        return ground;
    }

    int flyExitCost(Game const& g, Cues const& cues, SearchOptions const& opt);

    void openClusters(Game const& g, float x, Cues const& cues, SmallVec<std::pair<int, bool>, 8>& out);

    int prepaidAt(Game const& g, Cues const& cues, SearchOptions const& opt);

    int portalPrepay(Game const& g, float prevX, Cues const& cues, SearchOptions const& opt, SmallVec<std::pair<int, bool>, 8> const& open);

    inline thread_local int g_portalMisses = 0;

    inline thread_local float g_lastMissX = 0;

    struct MissRect {
        int cluster;
        float playerY;
        int n;
        float x[4];
        float yLo[4];
        float yHi[4];
    };
    // Per-worker sink for dynamic portal misses during expand(), eliminating the global mutex.
    inline thread_local std::vector<MissRect>* g_missRectOut = nullptr;

    int missedPortalsCost(Game const& g, float prevX, Cues const& cues, SearchOptions const& opt, int& speedMisses, bool outside = false);

    int flyExitMisses(Game const& g, float prevX, Cues const& cues, bool outside, bool waveOnly = false, float maxReach = 1e30f);

    int missedOrbsCost(Game const& g, RingList const& prevRings1, RingList const& prevRings2, SearchOptions const& opt,
                        std::vector<int> const* optional = nullptr);

    struct Span {
        float x0 = 0;
        float x1 = 0;
        float xr = 0;
        float y0 = 0;
        float y1 = 0;
        int tick = -1;
        int esc = 0;
        int escR = 0;

        // advances the escape counter (+2 out, -1 in), returns true past kill ticks
        bool escStep(bool out, int kill) {
            if (out)
                esc += 2;
            else if (esc > 0)
                --esc;
            return esc > 2 * kill;
        }

        // same counter for the roof
        void roofStep(bool roof) {
            if (roof)
                escR += 2;
            else if (escR > 0)
                --escR;
        }
        static constexpr int kTpEsc = 2;
        uint16_t tp1 = 0;
        uint16_t tp2 = 0;
        bool tpInit = false;
        int tpAt1 = -1000000;
        int tpAt2 = -1000000;

        // remembers the tick of the last teleport of each player
        void tpNote(Game const& g) {
            if (!tpInit) {
                tp1 = g.p1.tpCount;
                tp2 = g.p2.tpCount;
                tpInit = true;
                return;
            }
            if (g.p1.tpCount != tp1) {
                tp1 = g.p1.tpCount;
                tpAt1 = g.tick;
            }
            if (g.p2.tpCount != tp2) {
                tp2 = g.p2.tpCount;
                tpAt2 = g.tick;
            }
        }

        // returns true if the player was teleported a few ticks before t
        bool tpRecent(bool second, int t) const { return t - (second ? tpAt2 : tpAt1) <= kTpEsc; }
        static constexpr int kHeldMax = 28800;
        float px = 0;
        float py = 0;
        int held = 0;
        static constexpr int kTouchMax = 16;
        uint8_t touchResets = 0;
        bool touchGrace = false;
        uint64_t touchSig = 0;
        int cdFrom = -1;
        uint64_t choiceSig = 0;
        int choiceTick = -1000000;

        // a new set of active touch triggers restarts the stuck timer (at most kTouchMax times)
        void touchCheck(uint64_t sig, int t) {
            if (sig == touchSig) return;
            bool const first = touchSig == 0;
            touchSig = sig;
            if (!first && tick >= 0 && touchResets < kTouchMax) {
                ++touchResets;
                tick = t;
                touchGrace = true;
            }
        }
        static constexpr float kCell = 120.f;
        static constexpr int kRecent = 8;
        static constexpr float kCellBack = 3000.f;
        static constexpr float kRunMin = 1200.f;
        int16_t rcx[kRecent] = {};
        int16_t rcy[kRecent] = {};
        uint8_t rn = 0;
        uint8_t rpos = 0;

        // returns true if the cell of (x, y) is not one of the recent cells, and adds it
        bool newCell(float x, float y) {
            int16_t const cx = static_cast<int16_t>(std::clamp(std::floor(x / kCell), -32000.f, 32000.f));
            int16_t const cy = static_cast<int16_t>(std::clamp(std::floor(y / kCell), -32000.f, 32000.f));
            for (int i = 0; i < rn; ++i)
                if (rcx[i] == cx && rcy[i] == cy) return false;
            rcx[rpos] = cx;
            rcy[rpos] = cy;
            rpos = static_cast<uint8_t>((rpos + 1) % kRecent);
            if (rn < kRecent) ++rn;
            return true;
        }

        // advances one tick, returns true if the lineage hasn't grown its area (by margin) for kill ticks
        bool step(float x, float y, int t, int kill, float margin, bool goingLeft = false) {
            if (tick < 0) {
                x0 = x1 = xr = x;
                y0 = y1 = y;
                tick = t;
                px = x;
                py = y;
                newCell(x, y);
                return false;
            }
            bool const still = x == px && y == py;
            px = x;
            py = y;
            if (still && held < kHeldMax) {
                ++held;
                tick = t;
                return false;
            }
            if (!still) held = 0;
            bool grew = false;
            if (x > x1 + margin) {
                x1 = x;
                grew = true;
            }
            if (goingLeft) {
                xr = x + kRunMin;
            } else if (x > xr + margin) {
                xr = x;
                grew = true;
            }
            if (x < x0 - margin) {
                x0 = x;
                grew = true;
            }
            if (y > y1 + margin) {
                y1 = y;
                grew = true;
            }
            if (y < y0 - margin) {
                y0 = y;
                grew = true;
            }
            if ((x >= x1 - kCellBack || goingLeft) && newCell(x, y)) grew = true;
            if (grew) {
                tick = t;
                touchGrace = false;
                touchResets = 0;
                return false;
            }
            return t - tick > (touchGrace ? kill * 5 / 2 : kill);
        }
    };

    // Contiguous block-allocated slab pool per worker; preserves Game sub-buffer capacities on reuse.
    // Releases pinned trigger/cold snapshot refs on return so dead slots never bloat RAM.
    struct alignas(64) Arena {
        static constexpr size_t kFirstBlock = 64;
        static constexpr size_t kMaxBlock = 256;
        struct Block {
            std::unique_ptr<Game[]> data;
            size_t cap = 0;
        };
        std::vector<Block> blocks;
        Game* curPtr = nullptr;
        Game* curEnd = nullptr;
        size_t nextBlockCap = kFirstBlock;
        std::vector<Game*> freeList;
        std::vector<std::vector<Game*>> incoming;
        std::vector<std::vector<Game*>> deferred;

        static void clearRefs(Game* g) noexcept {
            g->objCold.reset();
            g->trig.h.reset();
            g->trig.d.reset();
            g->trig.areaOffP.reset();
            g->trig.areaYBits.reset();
            g->trig.pv.reset();
        }

        // gives a free slot, or bump-allocates from the current contiguous slab block
        Game* alloc() {
            if (!freeList.empty()) {
                Game* g = freeList.back();
                freeList.pop_back();
                return g;
            }
            if (curPtr == curEnd) {
                size_t const cap = nextBlockCap;
                nextBlockCap = std::min(kMaxBlock, nextBlockCap * 2);
                auto mem = std::make_unique<Game[]>(cap);
                curPtr = mem.get();
                curEnd = curPtr + cap;
                blocks.push_back(Block{std::move(mem), cap});
            }
            return curPtr++;
        }

        // gives a game state back to the arena
        void release(Game* g) {
            if (g) {
                clearRefs(g);
                freeList.push_back(g);
            }
        }

        // slot given back by another worker, collected later
        void releaseFrom(int worker, Game* g) {
            if (g) incoming[static_cast<size_t>(worker)].push_back(g);
        }

        // defers returning a parent/swapped slot until backOff() finishes reading live[i]->g
        void releaseDeferred(int worker, Game* g) {
            if (g) deferred[static_cast<size_t>(worker)].push_back(g);
        }

        // moves the slots given back by other workers into the free list
        void collect() {
            for (auto& v : incoming) {
                if (v.empty()) continue;
                for (Game* g : v) clearRefs(g);
                freeList.insert(freeList.end(), v.begin(), v.end());
                v.clear();
            }
        }

        // releases deferred slots (safe once live[] from the finished layer is no longer read)
        void flushDeferred() {
            for (auto& v : deferred) {
                if (v.empty()) continue;
                for (Game* g : v) clearRefs(g);
                freeList.insert(freeList.end(), v.begin(), v.end());
                v.clear();
            }
        }
    };

    struct alignas(64) PaddedCursor {
        std::atomic<size_t> v{0};
        PaddedCursor() = default;
        PaddedCursor(PaddedCursor const&) = delete;
        PaddedCursor& operator=(PaddedCursor const&) = delete;
        PaddedCursor(PaddedCursor&& o) noexcept : v(o.v.load(std::memory_order_relaxed)) {}
        PaddedCursor& operator=(PaddedCursor&& o) noexcept {
            v.store(o.v.load(std::memory_order_relaxed), std::memory_order_relaxed);
            return *this;
        }
    };

    struct Node {
        Game* g = nullptr;
        uint8_t owner = 0;
        int parent = -1;
        uint8_t action = 0;
        int cost = 0;
        int frag = 0;
        int debt = 0;
        int pdebt = 0;
        float debtX0 = 0;
        float debtX1 = 0;
        int outTicks = 0;
        int boundTicks = 0;
        int away = -1;
        Span span;
        bool outJust = false;
        uint8_t flyMiss = 0;
        float backX = -1e30f;
        uint64_t backSig = 0;
        uint64_t backSigP = 0;
        uint8_t backN = 0;
        int backTick0 = 0;
        int lastPress = -1000000;
        int lastRelease = -1000000;
        int lastPress2 = -1000000;
        int lastRelease2 = -1000000;
        bool ringSincePress = false;
        bool ringSincePress2 = false;
        Key key{};
        uint64_t keyHash = 0;
        uint64_t mergeHash = 0;
        uint64_t trigSig = 0;
        uint64_t cls = 0;
        uint32_t lin0 = 0;
        uint32_t lin1 = 0;
        bool dead = false;
        bool kept = false;
        uint8_t dbgHold = 0;
        bool trigHOk = false;
        bool trigSigOk = false;
        uint32_t trigH = 0;
        int sameNext = -1;
        Node* sameNextP = nullptr;
    };

    uint64_t loopSig(Game const& g, bool withTriggers);

    // trigger state hash of a node, computed once
    inline uint32_t trigOf(Node& n) {
        if (!n.trigHOk) {
            n.trigH = n.g->trig.on ? trigHashMain(*n.g) : 0u;
            n.trigHOk = true;
        }
        return n.trigH;
    }

    // returns true if touching this trigger changes something for the path (not a decoration only toggle or move)
    inline bool touchMatters(World const& w, Obj const& o) {
        int const group = w.trigOf(o).targetGroup;
        switch (o.id) {
        case 1049:
            return group > 0 && group < static_cast<int>(w.groupObjs.size()) && !w.groupObjs[static_cast<size_t>(group)].empty();
        case 901:
        case 1346:
        case 1347:
        case 1814:
            return w.relevantGroup(group);
        default:
            return true;
        }
    }

    void offAheadOf(World const& w, int group, bool viaToggle, float x0, int depth, std::vector<char>& seenGroups,
                    int& n, float& lo, float& hi);

    bool turnsOnWallFarAhead(World const& w, Obj const& o);

    bool isTrapTouchItself(World const& w, Obj const& o);

    std::vector<Rect> trapRectsOf(World const& w);

    bool isTrapTouch(World const& w, Obj const& o);

    int trapsTouchedNear(Game const& g, Cues const& cues, float x);

    bool ringEffectMatters(World const& w, int group, int depth = 0);

    struct CauseIndex {
        World const* w = nullptr;
        std::vector<std::vector<int>> byTarget;

        // builds it once per world
        void build(World const& world) {
            if (w == &world) return;
            w = &world;
            int maxTarget = std::max(9999, world.maxGroup);
            for (Obj const& o : world.objs) {
                if (o.cls == 1 || o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) {
                    ObjTrig const& ot = world.trigOf(o);
                    if (ot.targetGroup > maxTarget) maxTarget = ot.targetGroup;
                    if (ot.centerGroup > maxTarget) maxTarget = ot.centerGroup;
                }
            }
            byTarget.assign(static_cast<size_t>(maxTarget) + 2, {});
            for (size_t i = 0; i < world.objs.size(); ++i) {
                Obj const& o = world.objs[i];
                int const tg = world.trigOf(o).targetGroup;
                if ((o.cls == 1 || o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && tg > 0 &&
                    static_cast<size_t>(tg) < byTarget.size())
                    byTarget[static_cast<size_t>(tg)].push_back(static_cast<int>(i));
            }
        }
    };

    struct CauseTake {
        short group;
        std::vector<int> orbs;
    };

    struct CauseResult {
        std::vector<CauseTake> take;
        std::vector<int> avoid;
    };

    // returns true if the object can turn on its target group
    inline bool causeActivates(World const& w, Obj const& a) {
        switch (a.id) {
        case 1049:
        case 1611:
        case 1811:
            return a.tf(Obj::TF_ActivateGroup);
        case 1594:
        case 3643:
            return !a.ringSpawnOnly && a.tf(Obj::TF_ActivateGroup);
        case 1595:
            return w.trigOf(a).touchToggleMode != 2;
        default:
            return false;
        }
    }

    // returns true if the object can turn off its target group
    inline bool causeDeactivates(World const& w, Obj const& a) {
        switch (a.id) {
        case 1049:
        case 1611:
        case 1811:
            return !a.tf(Obj::TF_ActivateGroup);
        case 1594:
        case 3643:
            return !a.ringSpawnOnly && !a.tf(Obj::TF_ActivateGroup);
        case 1595:
            return w.trigOf(a).touchToggleMode != 1;
        default:
            return false;
        }
    }

    // returns true if the object can start the triggers of its target group
    inline bool causeSpawns(World const& w, Obj const& a) {
        return a.id == ObjId::SpawnTrigger || ((a.id == ObjId::ToggleOrb || a.id == ObjId::ToggleBlock) && a.ringSpawnOnly) || causeActivates(w, a);
    }

    struct CauseWalk {
        World const& w;
        Game const& bg;
        CauseIndex const& ix;
        float fx;
        CauseResult& out;
        std::vector<int> seen;

        // true if the trigger was activated in the base game
        bool fired(int i) const { return trigActivatedBit(bg, i); }

        // true if the object is behind the dead end
        bool passed(Obj const& o) const { return o.x < fx; }

        // returns false if already visited
        bool visit(int i) {
            if (std::find(seen.begin(), seen.end(), i) != seen.end()) return false;
            seen.push_back(i);
            return true;
        }

        // avoids the passed toggle orbs that would turn this group on
        void avoidOrbsEnabling(int group) {
            for (int a : ix.byTarget[static_cast<size_t>(group)]) {
                Obj const& o = w.objs[static_cast<size_t>(a)];
                if ((o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && o.x < fx && causeActivates(w, o) &&
                    std::find(out.avoid.begin(), out.avoid.end(), a) == out.avoid.end())
                    out.avoid.push_back(a);
            }
        }

        // trigger that shouldn't have fired: turn its groups off, or don't spawn it
        void block(int trigger, int depth) {
            if (depth > 5 || !visit(trigger)) return;
            Obj const& o = w.objs[static_cast<size_t>(trigger)];
            for (short group : w.groupsOf(o)) {
                if (group <= 0) continue;
                avoidOrbsEnabling(group);
                if (!trigGroupOn(bg, group)) continue;
                std::vector<int> take;
                for (int a : ix.byTarget[static_cast<size_t>(group)]) {
                    Obj const& t = w.objs[static_cast<size_t>(a)];
                    if ((t.id == ObjId::ToggleOrb || t.id == ObjId::ToggleBlock) && t.x < fx && causeDeactivates(w, t))
                        take.push_back(a);
                }
                if (!take.empty()) out.take.push_back(CauseTake{group, std::move(take)});
            }
            if (o.spawnTriggered)
                for (short group : w.groupsOf(o)) {
                    if (group <= 0) continue;
                    for (int s : ix.byTarget[static_cast<size_t>(group)]) {
                        Obj const& t = w.objs[static_cast<size_t>(s)];
                        if (!causeSpawns(w, t)) continue;
                        if (t.id == ObjId::ToggleOrb || t.id == ObjId::ToggleBlock) {
                            if (std::find(out.avoid.begin(), out.avoid.end(), s) == out.avoid.end() && t.x < fx)
                                out.avoid.push_back(s);
                        } else if (fired(s))
                            block(s, depth + 1);
                    }
                }
        }

        // trigger that should have fired: who spawns it and why not, or who turned its group off
        void whyNot(int trigger, int depth) {
            if (depth > 5 || !visit(trigger)) return;
            Obj const& o = w.objs[static_cast<size_t>(trigger)];
            if (o.spawnTriggered) {
                for (short group : w.groupsOf(o)) {
                    if (group <= 0) continue;
                    for (int s : ix.byTarget[static_cast<size_t>(group)]) {
                        Obj const& a = w.objs[static_cast<size_t>(s)];
                        if (!causeSpawns(w, a) || a.id == ObjId::ToggleOrb || a.id == ObjId::ToggleBlock) continue;
                        if (!fired(s)) whyNot(s, depth + 1);
                    }
                }
                return;
            }
            if (o.touchTriggered || !passed(o) || fired(trigger)) return;
            for (short group : w.groupsOf(o)) {
                if (group <= 0 || trigGroupOn(bg, group)) continue;
                for (int a : ix.byTarget[static_cast<size_t>(group)]) {
                    Obj const& d = w.objs[static_cast<size_t>(a)];
                    if (d.id == ObjId::ToggleOrb || d.id == ObjId::ToggleBlock || !causeDeactivates(w, d)) continue;
                    block(a, depth + 1);
                }
            }
        }
    };

    CauseResult impasseCauses(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx);

    struct ItemTarget {
        int idx = -1;
        int item = 0;
        int count = 0;
        int mode = 0;
        short group = 0;
        float x = 0;
        float x0 = 0;
        int cmp = -1;
        bool avoid = false;

        // how far value v is from meeting the condition (0 when met)
        int dist(int v) const {
            switch (mode) {
            case 1:
                return std::max(0, count + 1 - v);
            case 2:
                return std::max(0, v - (count - 1));
            case 3:
                return count >= 0 ? std::max(0, count - v) : std::max(0, v - count);
            default:
                return std::abs(v - count);
            }
        }
    };
    
    std::vector<ItemTarget> itemTargetsFor(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx);
    bool findUpstreamCauseX(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx, float& outMinX, int& outCauseUid);

    // returns the item targets that are not met, or that are met but have a trigger that should not have fired
    void compareTargets(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx, std::vector<ItemTarget>& out);
    // returns the item targets that are not met, or that are met but have a trigger that should not have fired, and that can be avoided by not touching some triggers
    void avoidTargets(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx, std::vector<ItemTarget>& out);

    // how far the game is from meeting an item target (0 when met): the compare gap or the counter distance
    inline int itemTargetGap(Game const& g, ItemTarget const& t) {
        if (t.cmp >= 0) return trigCompareGap(g, g.world->objs[static_cast<size_t>(t.cmp)]);
        return t.dist(trigItemValue(g, t.item));
    }

    // returns true if both nodes have the same trigger state
    inline bool sameTrig(Node& a, Node& b) {
        if (trigOf(a) != trigOf(b)) return false;
        if (a.g->trig.on && b.g->trig.on && !trigPvEqual(a.g->trig, b.g->trig)) return false;
        TrigDyn const* dynA = a.g->trig.on ? a.g->trig.d.get() : nullptr;
        TrigDyn const* dynB = b.g->trig.on ? b.g->trig.d.get() : nullptr;
        if (dynA == dynB) return true;
        if (!dynA || !dynB) return false;
        return trigDynEqual(*dynA, *dynB);
    }

    // quantized trigger diversity signature for pruneLayer, reusing cached H.offHash and memoized by H.hashValue
    inline uint64_t computeTrigSig(Game const& g) {
        if (!g.trig.on || !g.trig.h) return uint64_t{0};
        TrigHeavy const& H = g.trig.r();
        if (!H.hashValid.load(std::memory_order_acquire) || !H.offHashValid.load(std::memory_order_acquire))
            (void)trigHeavyHash(H);
        struct SigEntry {
            uint64_t hval = 0;
            uint64_t sig = 0;
            bool valid = false;
        };
        static thread_local std::array<SigEntry, 256> cache{};
        uint64_t const hval = H.hashValue;
        SigEntry& slot = cache[static_cast<size_t>(hval ^ (hval >> 32)) & 255u];
        if (slot.valid && slot.hval == hval) return slot.sig;
        auto mix = [](uint64_t h, uint64_t v) {
            h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
            h *= 0xff51afd7ed558ccdull;
            return h;
        };
        uint64_t sig = 0x6c62272e07bb0142ull ^ H.offHash;
        if (!H.items.items.empty() || !H.counts.empty() || !H.timers.empty() || !H.seqs.items.empty() || !H.spawnQueue.empty()) {
            for (auto const& kv : H.items.items) {
                sig = mix(sig, static_cast<uint64_t>(static_cast<uint32_t>(kv.first)));
                sig = mix(sig, static_cast<uint64_t>(static_cast<uint32_t>(kv.second)));
            }
            for (CountAction const& ca : H.counts) {
                uint64_t const packed =
                        (static_cast<uint64_t>(static_cast<uint32_t>(ca.item)) << 32) ^
                        (static_cast<uint64_t>(static_cast<uint32_t>(ca.target)) << 8) ^
                        static_cast<uint64_t>(ca.stopped ? 1u : 0u) ^
                        static_cast<uint64_t>(ca.paused ? 2u : 0u) ^
                        (static_cast<uint64_t>(static_cast<uint32_t>(ca.prev)) << 2);
                sig = mix(sig, packed);
            }
            for (TimerItem const& tm : H.timers) {
                int64_t const tq = static_cast<int64_t>(std::floor(tm.time * 20.0));
                uint64_t const packed =
                        (static_cast<uint64_t>(static_cast<uint32_t>(tm.id)) << 32) ^
                        static_cast<uint64_t>(tq) ^
                        (tm.running ? (1ull << 62) : 0ull) ^
                        (tm.disabled ? (1ull << 63) : 0ull);
                sig = mix(sig, packed);
            }
            for (auto const& sq : H.seqs.items) {
                sig = mix(sig, static_cast<uint64_t>(sq.first));
                sig = mix(sig, static_cast<uint64_t>(static_cast<uint32_t>(sq.second.count)));
            }
            for (SpawnAction const& sp : H.spawnQueue) {
                if (sp.finished) continue;
                int64_t const rem = static_cast<int64_t>(std::floor((sp.delay - sp.elapsed) * 20.0));
                uint64_t const packed =
                        (static_cast<uint64_t>(static_cast<uint32_t>(sp.group)) << 32) ^
                        static_cast<uint64_t>(rem) ^
                        (sp.paused ? (1ull << 63) : 0ull);
                sig = mix(sig, packed);
            }
        }
        slot = SigEntry{hval, sig, true};
        return sig;
    }

    inline bool g_debtFirst = true;

    // returns true if a is better than b (debt, cost, fragility, then a stable tie break)
    inline bool nodeLess(Node const& a, Node const& b) {
        if (g_debtFirst && a.debt != b.debt) return a.debt < b.debt;
        if (a.cost != b.cost) return a.cost < b.cost;
        if (a.frag != b.frag) return a.frag < b.frag;
        if (a.lastPress != b.lastPress) return a.lastPress < b.lastPress;
        if (a.key.x != b.key.x) return a.key.x < b.key.x;
        if (a.key.y != b.key.y) return a.key.y < b.key.y;
        if (a.key.v != b.key.v) return a.key.v < b.key.v;
        if (a.key.flags != b.key.flags) return a.key.flags < b.key.flags;
        if (a.key.extra != b.key.extra) return a.key.extra < b.key.extra;
        if (a.parent != b.parent) return a.parent < b.parent;
        return a.action < b.action;
    }

    // class of a state for the beam quotas (64-bit, non-overlapping bitfields):
    // mode/ud(0..7), mini(8), dual(9), hold(10), goingLeft(11), speedIdx(12..14),
    // y/10(15..24), x/60(25..34), vy/2(35..39), sideways(40), p2 summary(41..63)
    inline uint64_t classOfState(Key const& k, Game const& g) {
        uint32_t const flags = k.flags;
        float const vAxis = g.p1.isSideways ? g.p1.x : g.p1.y;
        float const fAxis = g.p1.isSideways ? g.p1.y : g.p1.x;
        uint64_t const yBits =
                static_cast<uint64_t>(std::max(0, static_cast<int>(std::floor(vAxis / 10.f)) + 64) & 0x3ff);
        uint64_t const xBits =
                static_cast<uint64_t>(std::max(0, static_cast<int>(std::floor(fAxis / 60.f))) & 0x3ff);
        uint64_t const vBits =
                static_cast<uint64_t>(std::clamp(static_cast<int>(std::floor(g.p1.yVelocity / 2.0)) + 16, 0, 31));
        uint64_t cls = static_cast<uint64_t>(flags & 0xffu) |
                       (static_cast<uint64_t>((flags >> 16) & 1u) << 8) |
                       (static_cast<uint64_t>((flags >> 21) & 1u) << 9) |
                       (static_cast<uint64_t>((flags >> 17) & 1u) << 10) |
                       (static_cast<uint64_t>((flags >> 28) & 1u) << 11) |
                       (static_cast<uint64_t>((flags >> 24) & 0x7u) << 12) |
                       (yBits << 15) |
                       (xBits << 25) |
                       (vBits << 35) |
                       (static_cast<uint64_t>((flags >> 27) & 1u) << 40);
        if (g.isDualMode) {
            Player const& p2 = g.p2;
            uint64_t const p2Mode = p2.isShip     ? 1u
                                  : p2.isBall   ? 2u
                                  : p2.isBird   ? 3u
                                  : p2.isDart   ? 4u
                                  : p2.isRobot  ? 5u
                                  : p2.isSpider ? 6u
                                  : p2.isSwing  ? 7u
                                                : 0u;
            uint64_t const p2Sum = p2Mode |
                                   (static_cast<uint64_t>(p2.isUpsideDown ? 1u : 0u) << 3) |
                                   (static_cast<uint64_t>(p2.holdingJump ? 1u : 0u) << 4) |
                                   (static_cast<uint64_t>(p2.isGoingLeft ? 1u : 0u) << 5) |
                                   (static_cast<uint64_t>(p2.isDead ? 1u : 0u) << 6);
            uint64_t const p2Y =
                    static_cast<uint64_t>(std::clamp(static_cast<int>(std::floor(p2.y / 30.f)) + 64, 0, 255));
            uint64_t const p2Dx =
                    static_cast<uint64_t>(std::clamp(static_cast<int>(std::lround((p2.x - g.p1.x) / 30.f)) + 128, 0, 255));
            cls |= (p2Sum << 41) | (p2Y << 48) | (p2Dx << 56);
        }
        return cls;
    }

    class CountTable {
    public:
        // empties the table (new generation)
        void clear() {
            ++m_gen;
            if (m_gen == 0) {
                for (auto& e : m_slots) e.gen = 0;
                m_gen = 1;
            }
            m_count = 0;
        }

        // counter of k, inserted at 0 if missing
        int& operator[](uint64_t k) {
            if ((m_count + 1) * 2 > m_slots.size()) grow();
            size_t const mask = m_slots.size() - 1;
            size_t i = slotOf(k);
            for (;;) {
                Slot& s = m_slots[i];
                if (s.gen != m_gen) {
                    s.gen = m_gen;
                    s.key = k;
                    s.value = 0;
                    ++m_count;
                    return s.value;
                }
                if (s.key == k) return s.value;
                i = (i + 1) & mask;
            }
        }

        // true if k is already in the table
        bool contains(uint64_t k) const {
            size_t const mask = m_slots.size() - 1;
            size_t i = slotOf(k);
            for (;;) {
                Slot const& s = m_slots[i];
                if (s.gen != m_gen) return false;
                if (s.key == k) return true;
                i = (i + 1) & mask;
            }
        }

        // number of keys in the table
        size_t size() const { return m_count; }

    private:
        struct Slot {
            uint64_t key = 0;
            int value = 0;
            uint32_t gen = 0;
        };
        std::vector<Slot> m_slots = std::vector<Slot>(1024);
        int m_shift = 54;
        uint32_t m_gen = 1;
        size_t m_count = 0;

        size_t slotOf(uint64_t k) const {
            uint64_t const h = k ^ (k >> 32);
            return static_cast<size_t>((h * 0x9e3779b97f4a7c15ull) >> m_shift);
        }

        // doubles the size and puts back the current keys
        void grow() {
            std::vector<Slot> old = std::move(m_slots);
            m_slots.assign(old.size() * 2, Slot{});
            --m_shift;
            size_t const mask = m_slots.size() - 1;
            m_count = 0;
            for (auto const& e : old) {
                if (e.gen != m_gen) continue;
                size_t i = slotOf(e.key);
                while (m_slots[i].gen == m_gen) i = (i + 1) & mask;
                m_slots[i] = e;
                ++m_count;
            }
        }
    };

    struct Checkpoint {
        Game g;
        int tick = 0;
        size_t inputsLen = 0;
        Span span{};
        bool keep = false;
    };

    // one busy wait step (x86 pause instruction)
    inline void cpuRelax() {
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
        _mm_pause();
#endif
    }

    constexpr long kSpinUs = 350;

    // Spin-then-park lock-free atomic open-gate generation pool:
    // - cache-line-isolated shared atomics eliminate false sharing
    // - pause-count adaptive spin (no steady_clock in hot spin loop; short spin on SMT oversubscription)
    // - per-worker condvars + parked bitmask avoid spurious wakeups
    // - open-gate CAS lets late workers skip already-drained work-stealing layers cleanly
    class Pool {
    public:
        // starts the worker threads
        explicit Pool(int threads, std::function<void()> init = {})
            : m_T(std::max(1, threads)), m_init(std::move(init)), m_cvs(static_cast<size_t>(std::max(1, threads))) {
            unsigned const hw = std::thread::hardware_concurrency();
            int const targetUs = (hw >= 2 && static_cast<unsigned>(m_T) > hw / 2) ? 100 : 350;
            constexpr uint32_t kProbe = 4096u;
            auto const t0 = std::chrono::steady_clock::now();
            for (uint32_t i = 0; i < kProbe; ++i) cpuRelax();
            auto const ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                    std::chrono::steady_clock::now() - t0)
                                    .count();
            double const perIterNs = ns > 0 ? (static_cast<double>(ns) / static_cast<double>(kProbe)) : 20.0;
            double const want = (static_cast<double>(targetUs) * 1000.0) / std::max(1.0, perIterNs);
            m_spinIters = static_cast<uint32_t>(std::clamp(want, 512.0, 200000.0));
            for (int worker = 1; worker < m_T; ++worker) m_workers.emplace_back([this, worker] { loop(worker); });
        }

        // stops and joins all the workers
        ~Pool() {
            m_quit.store(true, std::memory_order_seq_cst);
            {
                std::lock_guard<std::mutex> lock(m_mx);
            }
            for (auto& cv : m_cvs) cv.notify_all();
            for (auto& t : m_workers) t.join();
        }

        double waitSeconds = 0;
        long slowWaits = 0;
        std::atomic<long> lateStarts{0};

        // runs job(worker) on workers 0 to use - 1; callers MUST be work-stealing (late workers may skip after job(0) returns)
        template <class F>
        void run(F&& job, int use) {
            use = std::max(1, std::min(use, std::min(m_T, 4095)));
            if (use == 1) {
                job(0);
                return;
            }
            using Fn = std::remove_reference_t<F>;
            m_ctx = const_cast<void*>(static_cast<void const*>(std::addressof(job)));
            m_fn = [](void* ctx, int w) { (*static_cast<Fn*>(ctx))(w); };
            uint64_t const nextGen = ++m_gen;
            m_gate.store((nextGen << kGenShift) | kOpenBit | (static_cast<uint64_t>(use) << kUseShift),
                         std::memory_order_seq_cst);
            uint64_t const wakeAll = use >= 64 ? ~1ull : (((1ull << use) - 1ull) & ~1ull);
            uint64_t const mask = m_parkedMask.load(std::memory_order_seq_cst) & wakeAll;
            if (mask != 0) {
                std::lock_guard<std::mutex> lock(m_mx);
                if (use > 64) {
                    for (int w = 1; w < use; ++w) m_cvs[static_cast<size_t>(w)].notify_one();
                } else {
                    uint64_t bits = mask;
                    while (bits) {
                        int const w = __builtin_ctzll(bits);
                        m_cvs[static_cast<size_t>(w)].notify_one();
                        bits &= bits - 1;
                    }
                }
            }
            job(0);
            uint64_t const closed = m_gate.fetch_and(~kOpenBit, std::memory_order_acq_rel);
            if ((closed & kActiveMask) != 0u) {
                uint32_t const limit = m_spinIters;
                for (uint32_t spin = 0; spin < limit; ++spin) {
                    if ((m_gate.load(std::memory_order_acquire) & kActiveMask) == 0u) break;
                    cpuRelax();
                }
                if ((m_gate.load(std::memory_order_acquire) & kActiveMask) != 0u) {
                    auto const waitStart = std::chrono::steady_clock::now();
                    ++slowWaits;
                    m_mainWaiting.store(true, std::memory_order_seq_cst);
                    if ((m_gate.load(std::memory_order_seq_cst) & kActiveMask) != 0u) {
                        std::unique_lock<std::mutex> lock(m_mx);
                        m_done.wait(lock, [this] { return (m_gate.load(std::memory_order_acquire) & kActiveMask) == 0u; });
                    }
                    m_mainWaiting.store(false, std::memory_order_relaxed);
                    waitSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - waitStart).count();
                }
            }
            m_fn = nullptr;
            m_ctx = nullptr;
        }

        // runs the job on every worker
        template <class F>
        void run(F&& job) { run(std::forward<F>(job), m_T); }

    private:
        static constexpr uint64_t kActiveMask = 0xfffu;
        static constexpr int kUseShift = 12;
        static constexpr uint64_t kUseMask = 0xfffu;
        static constexpr uint64_t kOpenBit = 1ull << 24;
        static constexpr int kGenShift = 25;

        // worker loop, until the pool is destroyed
        void loop(int worker) {
            if (m_init) m_init();
            uint64_t seen = 0;
            bool spinNext = false;
            uint64_t const myBit = worker < 64 ? (1ull << worker) : 0ull;
            uint32_t const limit = m_spinIters;
            while (true) {
                bool got = false;
                if (spinNext) {
                    for (uint32_t spin = 0; spin < limit; ++spin) {
                        if (m_quit.load(std::memory_order_acquire)) return;
                        uint64_t const s = m_gate.load(std::memory_order_acquire);
                        if ((s >> kGenShift) != seen) {
                            got = true;
                            break;
                        }
                        cpuRelax();
                    }
                }
                if (!got) {
                    lateStarts.fetch_add(1, std::memory_order_relaxed);
                    std::unique_lock<std::mutex> lock(m_mx);
                    if (myBit) m_parkedMask.fetch_or(myBit, std::memory_order_seq_cst);
                    m_cvs[static_cast<size_t>(worker)].wait(lock, [&] {
                        if (m_quit.load(std::memory_order_acquire)) return true;
                        uint64_t const s = m_gate.load(std::memory_order_acquire);
                        return (s >> kGenShift) != seen && (s & kOpenBit) != 0u &&
                               worker < static_cast<int>((s >> kUseShift) & kUseMask);
                    });
                    if (myBit) m_parkedMask.fetch_and(~myBit, std::memory_order_relaxed);
                }
                if (m_quit.load(std::memory_order_acquire)) return;
                uint64_t s = m_gate.load(std::memory_order_acquire);
                bool claimed = false;
                while ((s >> kGenShift) != seen && (s & kOpenBit) != 0u &&
                       worker < static_cast<int>((s >> kUseShift) & kUseMask)) {
                    if (m_gate.compare_exchange_weak(s, s + 1, std::memory_order_acq_rel, std::memory_order_acquire)) {
                        claimed = true;
                        break;
                    }
                }
                uint64_t const gen = s >> kGenShift;
                if (!claimed) {
                    if (gen != seen) seen = gen;
                    spinNext = false;
                    continue;
                }
                seen = gen;
                auto const fn = m_fn;
                void* const ctx = m_ctx;
                fn(ctx, worker);
                uint64_t const prev = m_gate.fetch_sub(1, std::memory_order_acq_rel);
                if ((prev & kActiveMask) == 1u && (prev & kOpenBit) == 0u) {
                    std::atomic_thread_fence(std::memory_order_seq_cst);
                    if (m_mainWaiting.load(std::memory_order_relaxed)) {
                        std::lock_guard<std::mutex> lock(m_mx);
                        m_done.notify_one();
                    }
                }
                spinNext = true;
            }
        }
        int m_T;
        uint32_t m_spinIters = 2048u;
        std::function<void()> m_init;
        std::vector<std::thread> m_workers;
        std::mutex m_mx;
        std::vector<std::condition_variable> m_cvs;
        std::condition_variable m_done;
        alignas(64) void (*m_fn)(void*, int) = nullptr;
        void* m_ctx = nullptr;
        uint64_t m_gen = 0;
        alignas(64) std::atomic<uint64_t> m_gate{0};
        alignas(64) std::atomic<uint64_t> m_parkedMask{0};
        alignas(64) std::atomic<bool> m_mainWaiting{false};
        alignas(64) std::atomic<bool> m_quit{false};
    };

    struct SoftState {
        Game g;
        std::vector<uint8_t> tail;
        int debt = 0;
        int pdebt = 0;
        int away = -1;
        Span span{};
    };

    struct PubSnap {
        Game g;
        std::vector<uint8_t> path;
        Span span{};
    };

    struct Soft {
        int tick = 0;
        std::vector<SoftState> states;
    };

    constexpr size_t kSoftStates = 96;

    constexpr int kLineagePeriod = 120;

    constexpr int kSoftRoom = 240;

    struct Rung {
        int back;
        int mul;
        int q;
        int gapDiv;
        bool anchor;
    };

    // Rungs 0..4 stay at beam x4 (testing longer back, anchor, q/2, q/4, gap=1 cheaply before exploding to beam x16).
    // gapDiv == 0 forces gap = 1 tick on deep backoff rungs while rung 0 (gapDiv == 1) strictly keeps opt.minPressGap
    constexpr Rung kLadder[] = {{240, 4, 0, 1, false},   {720, 4, 0, 2, true},   {720, 4, 0, 2, false},
                                {240, 4, 1, 0, false},   {240, 4, 2, 0, false},  {240, 16, 0, 2, false},
                                {1440, 16, 0, 1, true},  {1440, 16, 0, 4, false},{2400, 16, 1, 0, false}};

    constexpr int kNLadder = static_cast<int>(sizeof(kLadder) / sizeof(kLadder[0]));
    constexpr size_t kMaxItemTargets = 16;

    struct Tracker {
        bool on = false;
        std::map<int, Game> snaps;
        bool alive = true;
        int rankPre = -1;
        int costPre = 0;
        int nPre = 0;

        // replays the macro from start and keeps its states between the from and to ticks
        void init(Game const& start) {
            char const* path = debugOptions().track;
            if (!path) return;
            FILE* file = std::fopen(path, "r");
            if (!file) return;
            std::vector<uint8_t> macro;
            int ch;
            while ((ch = std::fgetc(file)) != EOF)
                if (ch >= '0' && ch <= '3') macro.push_back(static_cast<uint8_t>(ch - '0'));
            std::fclose(file);
            int const from = debugOptions().trackFrom >= 0 ? debugOptions().trackFrom : start.tick;
            int const to = debugOptions().trackTo >= 0 ? debugOptions().trackTo : start.tick + 3000;
            Game g = start;
            for (int t = start.tick; t <= to && t < static_cast<int>(macro.size()) && !g.died; ++t) {
                if (t >= from) snaps[t] = g;
                stepTick(g, macro[static_cast<size_t>(t)]);
            }
            on = true;
            std::fprintf(stderr, "[track] %zu states of the tracked path (ticks %d..%d)\n", snaps.size(), from, to);
        }

        // tracked state at tick t, or nullptr
        Game const* at(int t) const {
            auto it = snaps.find(t);
            return it == snaps.end() ? nullptr : &it->second;
        }
    };

    int menuStartValue(World const& w, int item);

    enum class Flow { Next, Continue, Break, Return };

    // One run of searchPath. The search keeps a lot of state across ticks (beam width, kill zones, restart points...), so its locals are members here and each stage of a tick is a member function.
    struct SearchRun {
        SearchRun(Game const& start, SearchOptions const& opt, std::atomic<bool> const* cancel,
                std::function<void(int, int)> const& progress) : start(start), opt(opt), cancel(cancel), progress(progress) {}

        Game const& start;
        SearchOptions const& opt;
        std::atomic<bool> const* cancel;
        std::function<void(int, int)> const& progress;
        SearchResult finalResult;

        std::chrono::steady_clock::time_point startTime;
        SearchResult res;
        int endTick;
        Cues cues;
        std::vector<float> dynSpeedX;
        Tracker track;
        uint64_t tieSalt;
        struct CountTarget {
            int item;
            int count;
            float x;
            bool instant;
        };
        std::vector<CountTarget> countTargets;
        struct ClickZone {
            float x0;
            float x1;
            int item;
            int count;
        };
        std::vector<ClickZone> clickZones;
        bool hasClickCountGoal = false;
        std::vector<int> watchCountItems;
        struct MonoGoal {
            int item = 0;
            int targetCount = 0;
            int hardMax = 0;
            float startX = 0.f;
            float endX = 0.f;
            bool clickDriven = false;
            bool exactEq = false;
            bool fromWallPair = false;
        };
        std::vector<MonoGoal> monoGoals;
        bool monoPruneOn = true;
        int monoOvershootDeadEnds = 0;
        static constexpr int kMonoOvershootKiller = -22;
        float itemRewardUntilX;
        struct PaceItem {
            int item;
            std::vector<std::pair<float, int>> th;
        };
        std::vector<PaceItem> paceItems;
        int escapeSide(Game const& g, Span const& span);
        bool escapedNow(Game const& g, Span const& span);
        void spanReplay(Span& span, Game const& g);
        std::vector<uint8_t> inputs;
        std::vector<Checkpoint> hard;
        std::deque<Soft> soft;
        std::vector<std::vector<uint8_t>> rootTails;
        std::vector<Game> rootGamesDbg;
        float lastLiveX;
        int rootTick;
        static size_t commonPrefixLen(std::vector<uint8_t> const& a, std::vector<uint8_t> const& b);
        double tps = 240.0;
        double tpsScale = 1.0;
        int scaleTicks(int t240) const {
            if (tpsScale == 1.0) return t240;
            return std::max(1, static_cast<int>(std::llround(static_cast<double>(t240) * tpsScale)));
        }
        int scaleTicks0(int t240) const {
            if (tpsScale == 1.0) return t240;
            return t240 <= 0 ? 0 : std::max(1, static_cast<int>(std::llround(static_cast<double>(t240) * tpsScale)));
        }
        std::array<Rung, kNLadder> scaledLadder{};
        int fourSeconds = kFourSeconds;
        int softRoom = kSoftRoom;
        int cutsceneTicks = kCutsceneTicks;
        int fixedAhead = kFixedAhead;
        int ringGap = kRingGap;
        int lineagePeriod = kLineagePeriod;
        int revisitAge = kRevisitAge;
        int decisionSettle = kDecisionSettle;
        int stallTicks = kStallTicks;
        int stallKeep = kStallKeep;
        int choiceFresh = kChoiceFresh;
        int freeOutKill = kFreeOutKill;
        int liveRungLead = kLiveRungLead;
        int learnedBack = 720;
        int commitInterval = 240;
        int commitLag = 2400;
        int softInterval = 240;
        int minLead = 480;
        int minLeadLow = 48;
        int leadResume = 1200;
        int stuckKill = 960;
        int awayKill = 120;
        int escapeKill = 140;
        int escapeGrace = 60;
        int currentRung = 0;
        int completedSettleStart = -1;
        int completedBestDebt = (1 << 30);
        int beam;
        int widenedAtTick;
        int basePressGap = 8;
        int gapNow;
        Rung const* ladder;
        int gapForRung(int rung);
        int ladderRoot;
        int capLiftedAt;
        int lastReducedTick;
        int noReduceUntil;
        std::vector<int> nominalSpots;
        struct ScoutZone {
            float x0 = 0.f;
            float x1 = 0.f;
            int minBeam = 0;
        };
        std::vector<ScoutZone> scoutZones;
        int lastBeamEff = 0;
        int scoutZoneFloor(float x) const {
            int best = 0;
            for (auto const& z : scoutZones)
                if (x >= z.x0 && x <= z.x1 && z.minBeam > best) best = z.minBeam;
            return best;
        }
        void raiseScoutZone(float x0, float x1, int minBeam) {
            for (auto& z : scoutZones) {
                if (x0 <= z.x1 && x1 >= z.x0 && z.minBeam == minBeam) {
                    z.x0 = std::min(z.x0, x0);
                    z.x1 = std::max(z.x1, x1);
                    return;
                }
            }
            if (scoutZones.size() < 256) scoutZones.push_back(ScoutZone{x0, x1, minBeam});
        }
        std::vector<int> liveRetrySpots;
        bool dbgHoldTrack;
        std::vector<std::vector<int>> killersOf;
        static constexpr int kAwayKiller = -7;
        std::vector<std::vector<float>> awayKillsOf;
        static constexpr int kStuckKiller = -9;
        std::vector<std::vector<float>> stuckKillsOf;
        static constexpr int kEscapeKiller = -10;
        static constexpr int kMenuKiller = -12;
        static constexpr int kFlyKiller = -13;
        static constexpr int kTrapKiller = -14;
        std::vector<std::vector<float>> escapeKillsOf;
        std::vector<std::pair<float, float>> awayZones;
        std::vector<std::pair<float, float>> awayFreeZones;
        static constexpr float kAwayChainGap = 900.f;
        std::vector<std::pair<float, float>> flyOkZones;
        int lastFlyKillTick;
        float lastFlyKillX;
        struct MustTake {
            int cluster;
            float passX;
            float x1;
        };
        std::vector<MustTake> mustTakes;
        std::vector<float> flyTryFails;
        bool flyTriesExhausted(float x);
        static constexpr int kMustKiller = -16;
        std::vector<std::pair<float, float>> escOkZones;
        int lastEscKillTick;
        float lastEscKillX;
        int lastAwayKillTick;
        float lastAwayKillX;
        static constexpr int kRevisitKiller = -8;
        static constexpr float kRevisitJump = 900.f;
        static constexpr float kRevisitBin = 32.f;
        static constexpr float kRevisitDy = 150.f;
        static constexpr int kRevisitAge = 600;
        struct Visit {
            float y;
            int tick;
        };
        std::vector<std::vector<Visit>> visitBins;
        std::vector<int> visitOrder;
        std::vector<std::vector<float>> revisitKillsOf;
        std::vector<std::pair<float, float>> revisitOk;
        int lastRevisitKillTick;
        float lastRevisitX;
        bool revisitOn;
        int visitBinOf(float x);
        void visitPurge(int fromTick);
        void visitAddXY(float x, float y, int atTick);
        void visitAdd(Game const& g);
        bool revisited(Game const& g);
        std::vector<std::vector<int>> loopStartsOf;
        struct LoopZone {
            float x0;
            float x1;
            float y;
        };
        struct BackPortal {
            float sx;
            float sy;
            float dx;
            float dy;
        };
        std::vector<BackPortal> backPortals;
        struct DecisionZone {
            float x0;
            float x1;
            int crossTick = -1;
            bool settled = false;
            bool choice = false;
        };
        std::vector<DecisionZone> decisionZones;
        static constexpr int kDecisionSettle = 1440;
        static constexpr float kChoiceZoneBefore = 1200.f;
        bool zoneHold = false;
        bool choiceHeld = false;
        void findDecisionZones();
        void updateDecisionZones();
        size_t decisionCut(Game g, std::vector<uint8_t> const& prefix) const;
        bool backPortalsOn = true;
        int backPortalDeadEnds = 0;
        static constexpr int kSeedLoopKiller = -18;
        void findBackPortals();
        std::vector<std::vector<LoopZone>> loopZonesOf;
        std::vector<LoopZone> loopZones;
        struct TrapCorr {
            float x0 = 0;
            float xStart = 0;
            std::vector<std::array<float, 2>> band;
            std::vector<uint8_t> modes;
            int startTick = 0;
            bool off = false;
        };
        struct DeadPortal {
            int uid = 0;
            int idx = -1;
            float x = 0;
            int tick = 0;
            bool off = false;
            int offAt = 0;
            float learnX = 0;
            bool refuted = false;
        };
        std::vector<DeadPortal> deadPortals;
        std::vector<std::pair<float, int>> deadRefutedAt;
        void noteDeadRefuted(float learnX);
        int deadRefutedNear(float x) const;
        int deadLearns;
        static constexpr int kMaxDeadLearns = 32;
        static constexpr int kDeadPortalKiller = -17;
        static constexpr int kStallTicks = 24000;
        static constexpr int kStallKiller = -19;
        static constexpr int kStallKeep = 2400;
        static constexpr int kCutsceneTicks = 240;
        static constexpr int kChoiceFresh = 600;
        struct DeadChoice {
            int group = 0;
            int mode = 0;
            std::vector<int> orbs;
            float x0 = 0;
            float x1 = 0;
            int tick = 0;
            int fails = 0;
            bool off = false;
        };
        std::vector<DeadChoice> deadChoices;
        bool inDeadChoice(int idx) const;
        std::vector<std::pair<float, int>> choiceObjs;
        std::vector<float> ringX;
        std::vector<float> padX;
        bool hasEventTrigger = false;
        static constexpr int kDeadChoiceKiller = -20;
        static constexpr int kMaxDeadChoices = 32;
        static constexpr int kChoiceTries = 8;
        Flow learnDeadChoice();
        struct AvoidTouch {
            int idx = -1;
            float x = 0;
            int fails = 0;
            bool off = false;
        };
        std::vector<AvoidTouch> avoidTouches;
        static constexpr int kAvoidTouchKiller = -21;
        static constexpr int kMaxAvoidTouches = 16;
        Flow learnTouchAvoid();
        std::vector<TrapCorr> trapCorr;
        static constexpr float kTrapFloorChange = 250.f;
        static constexpr float kTrapBand = 150.f;
        int popBeforeTick;
        int trapSoftFrom;
        std::vector<std::pair<float, float>> trapWin;
        std::vector<int> trapLearned;
        CauseIndex causeIx;
        std::vector<int> avoidUids;
        std::vector<short> needOff;
        std::vector<ItemTarget> itemTargets;
        struct GroupGoal {
            short group;
            float checkX;
            std::vector<int> acts;
        };
        std::vector<GroupGoal> groupGoals;
        std::vector<std::pair<float, float>> fineZones;
        float tpsFineScale = 1.f;
        float qY;
        float qV;
        struct Passed {
            float x;
            int beam;
            float qY;
            float qV;
            int gap;
        };
        std::vector<Passed> passed;
        float spotX;
        float holdX;
        int spotTick;
        float passedNarrowX = -1e30f;
        int retryBeamSaved = 0;
        static constexpr float kZoneGap = 2000.f;
        static constexpr float kZoneLen = 2000.f;
        float zoneX0;
        float zoneX1;
        Passed zoneSet;
        void applyZone(float x);
        void applyPassed(float rootX);
        int nThreads;
        std::optional<Pool> pool;
        std::vector<std::vector<Node>> curBuckets;
        std::vector<std::vector<Node>> nextBuckets;
        std::vector<Arena> arenas;
        std::vector<Node*> live;
        std::vector<Node*> liveNext;
        void releaseUnkept(std::vector<std::vector<Node>>& buckets);
        std::vector<KeyTable<int>> localSeen;
        KeyTable<Node*> seen;
        std::vector<std::vector<std::vector<Node*>>> shardLists;
        std::vector<KeyTable<Node*>> shardSeen;
        std::vector<std::vector<std::pair<uint64_t, Node*>>> shardSort;
        bool mergeSorted = false;
        int mergeShards = 1;
        std::vector<std::vector<MissRect>> missRectsOf;
        std::vector<MissRect> missRects;
        std::vector<std::pair<uint64_t, Node*>> sortBuf;
        std::vector<uint64_t> cellsBuf;
        int adaptWidenSeen;
        std::vector<std::pair<float, float>> noAdaptZones;
        struct RolloutSpan {
            int startTick = 0;
            int endTick = 0;
            float x0 = 0.f;
            float x1 = 0.f;
        };
        std::vector<std::pair<float, float>> noRolloutZones;
        std::deque<RolloutSpan> rolloutSpans;
        int nextRolloutTick = 0;
        int lastRolloutSoftTick = -1000000;
        int highTpsStride = 1;
        long rolloutRuns = 0;
        long rolloutTicks = 0;
        std::array<long, 8> rolloutRej{};
        void markNoRolloutNear(int deadTick, float deadX);
        Flow tryCorridorRollout();
        int calmTicks = 0;
        int lastDeathTick = -1000000;
        int lastDebtRiseTick = -1000000;
        int lastTotalDeaths = 0;
        int lastTotalExpanded = 0;
        std::vector<double> busy;
        std::vector<long> nodesDone;
        double nodeCostUs;
        double busyPrev;
        long nodesPrev;
        std::vector<TrigLocalCtx> localCtx;
        std::vector<std::vector<size_t>> part;
        std::vector<PaddedCursor> partCursor;
        std::atomic<long> simulated{0};
        long debtTickMark;
        std::vector<std::vector<std::pair<int32_t, uint8_t>>> history;
        struct Root {
            Game const* g;
            std::vector<uint8_t> const* tail;
            int debt;
            int pdebt = 0;
            int away = -1;
            Span span{};
        };
        void restartFromMany(std::vector<Root> const& roots, int atTick);
        void restartFrom(Game const& g, int atTick, std::vector<uint8_t> tail, Span span = Span{});
        void restartFromSoft(Soft const& softPoint);
        int tick;
        void capFar(int restartTick);
        static constexpr int kFixedAhead = 240;
        static constexpr int kFreeOutKill = 120;
        int retractUnplayed(int keep, int played);
        std::vector<uint8_t> tailTo(int idx);
        std::vector<uint8_t> pathTo(int idx);
        int ancestorAt(int idx, size_t layer);
        std::vector<uint8_t> furthest;
        SearchResult finish(int bestIdx, bool success, std::string why);
        int bestOf(bool onlyCompleted);
        static int chkLevel();
        bool publish(size_t cutDepth);
        int lastPublishCheck;
        int lastSoft;
        int noSoftBefore;
        int impasseRecord;
        int popStreak;
        bool fromStart;
        int earlierFromStart;
        std::vector<std::pair<int, int>> spotRungs;
        int prevMinDebt;
        int prevMinSDebt;
        std::vector<std::pair<int, int>> debtSpots;
        std::vector<std::pair<int, int>> pdebtSpots;
        struct DebtTry {
            int spot;
            int from;
            int beam;
            int q;
            int missBucket = -1;
        };
        std::vector<DebtTry> debtTried;
        std::vector<int> acceptedDebtClusters;
        std::vector<int> learnedDebtClusters;
        struct JumpedCause {
            int causeUid;
            int deadXBucket;
        };
        std::vector<JumpedCause> jumpedCauses;
        struct FailedCausalSig {
            int deadXBucket;
            int killerUid;
            uint64_t choiceSig;
            float deadX;
            int fails;
            bool off;
        };
        std::vector<FailedCausalSig> failedCausalSigs;
        struct ExhaustedSpot {
            int deadXBucket;
            int killerUid;
            int fullCapAttempts = 0;
            int maxTickSeen = -1;
            int lastDeadLearns = 0;
            size_t lastLearnState = 0;
            bool triedFine = false;
            bool triedGap1 = false;
            bool triedWide = false;
            bool lowLayerWidth = true;
            bool wideProbeQueued = false;
            bool wideProbeDone = false;
        };
        std::vector<ExhaustedSpot> exhaustedSpots;
        bool runWideProbeNow = false;
        int wideProbeStartDebt = -1;
        int lastRestartRoots = 0;
        std::vector<uint64_t> triedRetries;
        size_t triedRetriesSig = 0;
        int peakLayerSinceRestart;
        int lastPopRestartTick;
        int lastLostSeen;
        CountTable classCount;
        CountTable lineageCount;
        CountTable keyCount;
        CountTable coarseCount;
        std::vector<Node*> variantsBuf;
        std::vector<uint8_t> pickMark;
        std::vector<Node*> pickedList;
        std::vector<Node*> restBuf;
        struct DivF {
            int32_t yq;
            int32_t vyq;
            uint32_t mode;
        };
        std::vector<DivF> divF;
        std::vector<int32_t> convA;
        std::vector<int32_t> convB;
        int convergenceDepth();
        int recordTick;
        std::chrono::steady_clock::time_point recordTime;
        void livePublish();
        bool anyCompleted;
        size_t nLive;
        float layerQY;
        float layerQV;
        bool fineNow;
        bool lineageBoundary;
        size_t chunk;
        void expand(int worker);
        // what expandNode needs from the worker running it (references to the locals of expand)
        struct ExpandWorker {
            int& worker;
            std::vector<Node>& out;
            KeyTable<int>& seenLocal;
            long& nSteps;
            Arena& arena;
        };
        // what the children of one state need from it, taken before the first child is stepped: the last child
        // steps the parent's own game in place to save a copy
        struct ParentInfo {
            size_t const& i;
            Node& parent;
            Game* const& parentGame;
            bool const& holdingBefore;
            bool const& holding2Before;
            int const& nCost;
            int const& nFrag;
            int const& nLastPress;
            int const& nLastRelease;
            int const& nLastPress2;
            int const& nLastRelease2;
            int const& nDebt;
            int const& nPdebt;
            int const& nOut;
            int const& nBound;
            int const& nAway;
            uint8_t const& nFlyMiss;
            char const& parentMode;
            float const& nDebtX0;
            float const& nDebtX1;
            float const& nBackX;
            uint64_t const& nBackSig;
            uint64_t const& nBackSigP;
            uint8_t const& nBackN;
            int const& nBackTick0;
            Span const& nSpan;
            uint8_t const& parentOwner;
            float const& prevX;
            uint16_t const& prevTp1;
            uint16_t const& prevTp2;
            unsigned int const& prevItemChanges;
            bool const& persistWatch;
            int const& prevPersist;
            int const& prevTraps;
            int (&itemV0)[kMaxItemTargets];
            int (&paceV0)[8];
            int (&monoV0)[8];
            std::vector<int>& countV0;
            uint32_t& needMask;
            bool const& prevObbFragile;
            float const& prevHaz;
            float const& prevSpeed;
            SmallVec<std::pair<int, bool>, 8>& openPortals;
            bool const& prevRotAmb;
            RingList const& prevRings1;
            RingList& prevRings2;
            bool const& nRing;
            bool const& nRing2;
            uint8_t (&acts)[4];
            int& nActs;
            bool const& segMode;
            int const& minSeg;
            unsigned int& relItemDelta;
            uint32_t& deadTakenP;
            uint32_t& deadChoiceP;
            uint32_t& touchAvoidP;
            size_t choiceLo = 0;
            size_t choiceHi = 0;
            uint64_t choiceAct[4] = {0, 0, 0, 0};
        };
        // expands one live state (all its inputs)
        void expandNode(ExpandWorker& wk, size_t i);
        // steps and scores the child of one input of the state
        void expandAction(ExpandWorker& wk, ParentInfo& pn, int ai);
        // state of one child while expandAction checks and scores it (shared by its stages)
        struct ChildStep {
            uint8_t act;
            bool hold;
            bool isPress;
            Game* game;
            bool inEndZone;
            int cAway;
            Span cSpan;
            int escCostNow;
            uint8_t cFlyMiss;
            int flyMissPenalty;
            float cBackX;
            uint64_t cBackSig;
            uint64_t cBackSigP;
            uint8_t cBackN;
            int cBackTick0;
            uint8_t cOwner;
            Node* child;
        };
        // steps the child: the last input reuses the parent's game, the others a copy from the worker's arena
        void stepChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // kills the child where the search learned it must not go: doomed void, dead portals, avoided objects,
        // loop zones, trap corridors and jumps back into the part already played
        void applyLearnedKills(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // counts the ticks the child spends away from every object of the level, and kills it after too many
        void checkPresence(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // stuck and must-take rules, menus and the menu goal
        void checkStuckAndMenus(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // escape rules: the child left the level's structure above or below (cost, then kill)
        void checkEscape(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // flying modes: counts the portal exits the child flew past, cost then kill
        void checkFlyMiss(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // kills the child when it passes an item target or a group goal that is not done
        void checkGoals(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // a child sent back more than 300 units: kills it when it loops on the same spot and trigger state
        void checkLoopBack(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // free modes: kills a wave that stays outside the level's extent
        void checkExtent(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // a dead child is only counted (its killer is kept for the back off)
        bool dropDead(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // creates the node of the child with the costs inherited from its parent
        void makeChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // costs of the inputs (preferFewInputs): presses, missed groups, orbs and pads
        void addInputCosts(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        // press times, key, class and lineage of the child, then merges it with an equal child of this worker
        void finishChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c);
        size_t nNodes;
        std::chrono::steady_clock::time_point expandStart;
        int perThread;
        int nWorkers;
        int useThreads = 1;
        struct WorkerTune {
            std::vector<int> choices;
            std::vector<double> wall;
            std::vector<long> nodes;
            std::vector<int> layers;
            bool measuring = true;
            int next = 0;
            int current = -1;
            int best = 0;
            int measureLayers = 0;
            std::chrono::steady_clock::time_point keptSince{};
            double keptCostUs = 0.0;
        } tune;
        static constexpr int kTuneLayers = 24;
        static constexpr double kTuneMinSeconds = 0.15;
        static constexpr double kTuneKeepSeconds = 60.0;
        static constexpr int kTuneMaxLayers = 4000;
        static constexpr double kTuneThreadUs = 1000.0;
        // chooses how many threads the layer uses
        void tuneWorkers();
        // records the expansion time of the layer
        void tuneRecord(double seconds);
        std::chrono::steady_clock::time_point expandEnd;
        float frontX;
        int narrowAfter;
        int beamEff;
        void makeSoft();
        int leadBase();
        // starts the clock and the result, and lists the speed portals that move triggers bring from afar (the search uses a finer grid near them)
        void beginRun();
        // level maps that the costs read: portal clusters, objects to touch, structure, void and end zone
        void buildCues();
        // counters the level waits for: count triggers, the clicks owed to event triggers, the pace of the items
        void findItemGoals();
        // the rest of the state: checkpoints, beam ladder, kill and revisit tables, worker pool and buffers
        void initState();
        // roots the search at the start state
        void startFromLevel();
        // stops when the caller cancels; in live mode, also takes back the unplayed path when the player loses an attempt
        Flow checkCancelled();
        // stops when no tick record was beaten for stallSeconds, or when the tick or time budget is used up
        Flow checkBudget();
        // stops when a live state finished the level (the lowest portal debt first, when debts count) or at the horizon
        Flow checkCompleted();
        // setup of the tick: front x, forced exits already passed, finer grid near moved speed portals and in the fine zones, and the split of the live states among the workers
        void prepareLayer();
        // expands every live state by its inputs on the workers
        void expandLayer();
        // adds the kills the workers counted to the stats and remembers where the last kill of each kind happened
        void countKills();
        // puts the children of all workers in the next layer; children with the same key and trigger state are merged into the cheapest one
        void mergeChildren();
        // sorts the next layer by portal debt, cost, fragility, last press and a salted hash
        void sortChildren();
        // when the lowest portal debt of the layer rises, a portal was just missed: restarts from before it, trying a
        // forced flying exit or a must-take orb first
        Flow checkDebtRise();
        // a dead end inside the zone of a forced exit lifts that exit
        void liftMustTakes();
        // every state died: learns why (kills, traps, missed portals, items) and restarts wider or from an earlier point
        Flow backOff();
        // back to the normal beam, grid and press gap once the front passed the spot that needed them
        void narrowBack();
        // beam width of this tick: smaller when far ahead of the player in live mode, adapted to recent widenings
        void chooseWidth();
        // learns a speed portal missed by the whole beam
        bool learnSpeedAttract();
        bool learnSpeedAttractFrom(std::vector<Node*> const& layer, int debt, float fromX);
        // learns a missed speed portal at a dead end and restarts
        Flow learnSpeedAtDeadEnd();
        int usedUpTick = -1000000;
        float missedClustersXOf(std::vector<Node*> const& layer, int debt);
        // predicts where moving speed portals will be
        void predictMovingPortals();
        std::vector<std::pair<int, size_t>> predictedAttracts;
        int predictPrevTick = -1;
        float predictPrevX = 0;
        std::deque<PubSnap> pubSnaps;
        float missedClustersX();
        std::vector<int> speedAttracts;
        // returns the last tick the plan may reach while the controls are off
        int choiceHoldTick();
        // keeps the best beam-width states, with quotas per state class and lineage so the layer stays varied
        void pruneLayer();
        // debug (APSIM_TRACK): reports where the tracked macro stands in the layer and why it was dropped
        void traceTracked();
        // frees the dropped states, records the layer in the history and moves to the next tick
        void advanceTick();
        // debug (APSIM_CHECK >= 2): replays the best path from the start and compares it with its state
        void checkReplay();
        // saves a soft restart point when the layer narrowed to one state
        void keepSoftPoint();
        // publishes the part of the path all states agree on, and in live mode the path to play
        void publishPrefix();
        // live mode: pauses while the search is too far ahead of the player
        void waitForPlayer();

        // state and stages of backOff()
        bool loopImpasse;
        bool trapImpasse;
        Rung const* kRungs;
        static constexpr int kNRungs = kNLadder;
        int* rungOf;
        bool anchored;
        Game anchorGame;
        std::vector<uint8_t> anchorTail;
        int anchorTick;
        int anchorDebt = 0;
        int anchorPDebt = 0;
        int anchorAway = -1;
        Span anchorSpan;
        // the layer died soon after some kills: lets the next try through the places of those kills (revisits, flying exits, escapes, away zones)
        void allowKilledZones();
        // states sent back by a loop trigger: remembers the zones of those loops
        void findLoopImpasse();
        // the layer died soon after some portals: learns those portals as dead ends and restarts from before them
        void checkDeadPortals();
        // counts what killed the states; when traps did, learns where the trap floor changes
        void findTrapImpasse();
        // keeps the furthest path; in live mode, a dead end just after the beam was reduced retries at the nominal beam first
        Flow retryNominalBeam();
        // after a trap impasse, restarts from before the trap
        Flow restartBeforeTrap();
        // when the killers are moved by count triggers whose count is not reached, learns those counters as goals
        Flow learnCounterGoals();
        // learns the items whose triggers move the killers (up to kMaxItemTargets) as targets for the next tries
        Flow learnItemTargets();
        // remembers the toggle orbs and blocks just behind the front that change the killers
        Flow learnRingGoals();
        // makes the orbs taken before a dead end optional
        Flow learnOrbsOptional();
        // learns a teleport portal to try after repeated dead ends
        Flow learnTeleports();
        std::vector<std::pair<int, int>> deadEndsAt;
        int deadEndsHere = 0;
        // goes back before x and restarts the search
        Flow restartBeforeX(float minX);
        std::vector<int> optionalOrbs;
        // checks whether the current dead end has already exhausted full-capability retries with zero progress
        Flow checkExhaustedDeadEnd();
        // jumps directly to the checkpoint before an upstream causal decision affecting the killers
        Flow jumpToUpstreamCause();
        // records a failed upstream causal choice signature when a dead end is dominated by one choice
        void noteFailedCausalSig();
        // finds the widening rung of this spot (each new dead end at a spot climbs one rung)
        void pickRung();
        // on the 4th rung, learns the portals just behind the front as places to try
        void learnPortalGoals();
        // live mode: finds a restart point that is still ahead of the player
        void findLiveAnchor();
        // live mode: all rungs used; retries once from the point the player has reached
        void retryFromLive();
        // applies the rung (wider beam, finer grid, smaller press gap) and restarts from its restart point
        Flow widenAndRestart();
        // moves the search back to the restart tick
        Flow restartTick();

        // state and stages of checkDebtRise()
        int minDebt;
        int minSDebt;
        bool portalOnly;
        bool restarted;
        bool flyExitTry;
        bool mtTry;
        // lowest portal debt of the next layer, with and without the part owed to plain portals
        void measureDebt();
        // the lowest debt rose since the last tick: a portal was missed, so tries again from before it
        void onDebtRise();
        // remembers the debt levels for the next tick (unless the search restarted)
        Flow keepDebtLevel();

        // state and stages of onDebtRise()
        bool missed;
        bool nominal;
        // checks that a state of the old lowest debt is the parent of a state whose debt rose
        void findMissedPortal();
        // the miss is a flying exit: retries it as a forced exit, once per spot (flyExitTries)
        void tryFlyExit();
        // in live mode, a miss right after a beam reduction is retried at the nominal beam
        void checkNominalBeam();
        // restarts from before the missed portal, wider each time the same spot fails
        void restartBeforeMiss();

        // state and stages of restartBeforeMiss()
        int* debtRungOf;
        int effFrom(int back);
        int effBeam(Rung const& rung, int from);
        bool skipRung(int k);
        bool liveTryAllowed(int from);
        static constexpr int kLiveRungLead = 480;
        bool touchOnlyDebt;
        bool flyDebt;
        // the rung reached at this spot, counted apart for misses of plain portals
        void findDebtRung();
        // skips the rungs that would not change anything, and accepts the debt without a try when only touch triggers were missed or the flying exit tries already failed here
        void skipDebtRungs();
        // live mode: no try for a plain portal miss when the search is short on time or close to the player
        void limitLiveDebtTries();
        // on the first rung, a missed flying exit becomes a forced exit (must take) for the try
        void forceFlyExit();
        // climbs one rung and restarts from its restart point with its beam
        void restartAtDebtRung();

        // the whole search: setup, then one stage after another for each tick
        SearchResult run();
    };

}

namespace ap::sim {
    using namespace search_impl;
}
