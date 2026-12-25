// Why the states die: loop signatures, trap touches, and the walk back from a killer to the triggers and items
// that move it; plus the worker pool.

#include "search_internal.hpp"

namespace ap::sim {
    namespace search_impl {
        // hash of a state to detect endless loops, with or without the trigger state
        uint64_t loopSig(Game const& g, bool withTriggers) {
            uint64_t h = (withTriggers && g.trig.on) ? static_cast<uint64_t>(trigHashMain(g)) : 0x51f15e5u;
            auto mix = [&](double v) {
                uint64_t b;
                std::memcpy(&b, &v, sizeof b);
                h ^= b + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
            };
            Player const& p = g.p1;
            mix(p.y);
            mix(p.yVelocity);
            mix(p.playerSpeed);
            mix(p.vehicleSize);
            mix(g.isDualMode ? g.p2.y : 0.0);
            mix(static_cast<double>((p.isShip ? 1 : 0) | (p.isBird ? 2 : 0) | (p.isDart ? 4 : 0) | (p.isSwing ? 8 : 0) |
                                    (p.isBall ? 16 : 0) | (p.isRobot ? 32 : 0) | (p.isSpider ? 64 : 0) |
                                    (p.isUpsideDown ? 128 : 0) | (g.isDualMode ? 256 : 0)));
            return h;
        }

        namespace {
            struct TrapCache {
                std::mutex mutex;
                WKey key;
                size_t size = 0;
                std::vector<float> toggleOffMinX;
                std::vector<Rect> rects;
            };

            TrapCache& trapCache() {
                static TrapCache c;
                return c;
            }

            // must be called with TrapCache::mutex held or reads immutable vectors
            void ensureToggleOffMinX(World const& w, TrapCache& c) {
                if (c.key == &w && c.size == w.objs.size()) return;
                c.toggleOffMinX.assign(static_cast<size_t>(std::max(0, w.maxGroup)) + 1, 1e30f);
                for (Obj const& t : w.objs) {
                    if (t.id == ObjId::ToggleTrigger && t.cls == 1 && !t.touchTriggered && !t.spawnTriggered &&
                        !t.tf(Obj::TF_ActivateGroup) && w.trigOf(t).targetGroup > 0 && w.trigOf(t).targetGroup <= w.maxGroup) {
                        float& mn = c.toggleOffMinX[static_cast<size_t>(w.trigOf(t).targetGroup)];
                        if (t.x < mn) mn = t.x;
                    }
                }
                c.rects.clear();
                c.key = &w;
                c.size = w.objs.size();
            }

            bool turnsOnWallFarAheadWithTable(World const& w, Obj const& o, std::vector<float> const& toggleOffMinX) {
                if (w.trigOf(o).targetGroup <= 0 || w.trigOf(o).targetGroup >= static_cast<int>(toggleOffMinX.size())) return false;
                if (!(toggleOffMinX[static_cast<size_t>(w.trigOf(o).targetGroup)] <= o.x)) return false;
                int obstacles = 0;
                for (int i : w.allOfGroup(w.trigOf(o).targetGroup)) {
                    Obj const& t = w.objs[static_cast<size_t>(i)];
                    if (t.cls == 1 || t.type == Decoration) continue;
                    if (t.type != Solid && t.type != Hazard && t.type != Slope && t.type != AnimatedHazard) return false;
                    if (t.x < o.x + 3000.f) return false;
                    ++obstacles;
                }
                return obstacles > 0;
            }
        }

        // counts the objects ahead that turning on this group would turn off
        void offAheadOf(World const& w, int group, bool viaToggle, float x0, int depth,
                        std::vector<uint32_t>& seenStamp, uint32_t stamp, int& n, float& lo, float& hi) {
            if (group <= 0 || depth > 3 || static_cast<size_t>(group) >= seenStamp.size() ||
                seenStamp[static_cast<size_t>(group)] == stamp)
                return;
            seenStamp[static_cast<size_t>(group)] = stamp;
            for (int i : w.allOfGroup(group)) {
                Obj const& t = w.objs[static_cast<size_t>(i)];
                if (viaToggle) {
                    if (t.cls == 1 || t.type == Decoration || t.x <= x0) continue;
                    ++n;
                    lo = std::min(lo, t.x);
                    hi = std::max(hi, t.x);
                    continue;
                }
                if (t.cls != 1 || !t.spawnTriggered) continue;
                if (t.id == ObjId::ToggleTrigger && !t.tf(Obj::TF_ActivateGroup))
                    offAheadOf(w, w.trigOf(t).targetGroup, true, x0, depth + 1, seenStamp, stamp, n, lo, hi);
                else if (t.id == ObjId::SpawnTrigger)
                    offAheadOf(w, w.trigOf(t).targetGroup, false, x0, depth + 1, seenStamp, stamp, n, lo, hi);
            }
        }

        // true if the toggle only turns on a hidden wall far ahead
        bool turnsOnWallFarAhead(World const& w, Obj const& o) {
            if (w.trigOf(o).targetGroup <= 0) return false;
            int obstacles = 0;
            for (int i : w.allOfGroup(w.trigOf(o).targetGroup)) {
                Obj const& t = w.objs[static_cast<size_t>(i)];
                if (t.cls == 1 || t.type == Decoration) continue;
                if (t.type != Solid && t.type != Hazard && t.type != Slope && t.type != AnimatedHazard) return false;
                if (t.x < o.x + 3000.f) return false;
                ++obstacles;
            }
            if (obstacles == 0) return false;
            auto& c = trapCache();
            std::lock_guard<std::mutex> lock(c.mutex);
            ensureToggleOffMinX(w, c);
            return w.trigOf(o).targetGroup < static_cast<int>(c.toggleOffMinX.size()) &&
                   c.toggleOffMinX[static_cast<size_t>(w.trigOf(o).targetGroup)] <= o.x;
        }

        // returns true if the touch trigger turns off at least 300 objects spread over 3000 units ahead (a trap)
        bool isTrapTouchItself(World const& w, Obj const& o) {
            if (o.cls != 1 || !o.touchTriggered) return false;
            if (o.id == ObjId::ToggleTrigger && o.tf(Obj::TF_ActivateGroup)) return turnsOnWallFarAhead(w, o);
            if (o.id != ObjId::ToggleTrigger && o.id != ObjId::SpawnTrigger) return false;
            static thread_local std::vector<uint32_t> tl_seenStamp;
            static thread_local uint32_t tl_stamp = 0;
            size_t const need = static_cast<size_t>(std::max(0, w.maxGroup)) + 2;
            if (tl_seenStamp.size() < need) tl_seenStamp.resize(need, 0u);
            if (++tl_stamp == 0) {
                std::fill(tl_seenStamp.begin(), tl_seenStamp.end(), 0u);
                tl_stamp = 1;
            }
            int n = 0;
            float lo = 1e30f;
            float hi = -1e30f;
            if (o.id == ObjId::ToggleTrigger)
                offAheadOf(w, w.trigOf(o).targetGroup, true, o.x, 0, tl_seenStamp, tl_stamp, n, lo, hi);
            else
                offAheadOf(w, w.trigOf(o).targetGroup, false, o.x, 0, tl_seenStamp, tl_stamp, n, lo, hi);
            return n >= 300 && hi - lo > 3000.f;
        }

        // hitboxes of the trap touch triggers of a level, worked out once per level
        std::vector<Rect> trapRectsOf(World const& w) {
            auto& c = trapCache();
            std::lock_guard<std::mutex> lock(c.mutex);
            bool const rebuilt = !(c.key == &w && c.size == w.objs.size());
            ensureToggleOffMinX(w, c);
            if (rebuilt) {
                std::vector<uint32_t> seenStamp(static_cast<size_t>(std::max(0, w.maxGroup)) + 2, 0u);
                uint32_t stamp = 0;
                for (Obj const& t : w.objs) {
                    if (t.cls != 1 || !t.touchTriggered) continue;
                    bool trap = false;
                    if (t.id == ObjId::ToggleTrigger && t.tf(Obj::TF_ActivateGroup)) {
                        trap = turnsOnWallFarAheadWithTable(w, t, c.toggleOffMinX);
                    } else if (t.id == ObjId::ToggleTrigger || t.id == ObjId::SpawnTrigger) {
                        if (++stamp == 0) {
                            std::fill(seenStamp.begin(), seenStamp.end(), 0u);
                            stamp = 1;
                        }
                        int n = 0;
                        float lo = 1e30f;
                        float hi = -1e30f;
                        offAheadOf(w, w.trigOf(t).targetGroup, t.id == ObjId::ToggleTrigger, t.x, 0, seenStamp, stamp, n, lo, hi);
                        trap = n >= 300 && hi - lo > 3000.f;
                    }
                    if (trap) c.rects.push_back(t.rect);
                }
            }
            return c.rects;
        }

        // a trap, or a touch trigger stacked on one: touching it means touching the trap
        bool isTrapTouch(World const& w, Obj const& o) {
            if (o.cls != 1 || !o.touchTriggered) return false;
            if (isTrapTouchItself(w, o)) return true;
            for (Rect const& r : trapRectsOf(w))
                if (o.rect.x < r.x + r.w && r.x < o.rect.x + o.rect.w && o.rect.y < r.y + r.h &&
                    r.y < o.rect.y + o.rect.h)
                    return true;
            return false;
        }

        // number of traps around x that were touched in this state
        int trapsTouchedNear(Game const& g, Cues const& cues, float x) {
            int n = 0;
            for (auto const& t : cues.traps) {
                if (t.x0 > x) break;
                if (t.x1 < x) continue;
                if (g.trig.on && trigActivatedBit(g, t.idx)) ++n;
            }
            return n;
        }

        namespace {
            bool ringEffectMattersWalk(World const& w, int group, int depth, std::vector<int>& seenGroups) {
                if (group <= 0 || depth > 5) return false;
                if (std::find(seenGroups.begin(), seenGroups.end(), group) != seenGroups.end()) return false;
                seenGroups.push_back(group);
                for (int i : w.allOfGroup(group)) {
                    Obj const& t = w.objs[static_cast<size_t>(i)];
                    if (!t.trigger && t.cls != 1) {
                        if (t.type != Decoration) return true;
                        continue;
                    }
                    switch (t.id) {
                    case 901:
                    case 1346:
                    case 1347:
                    case 1814:
                    case 3016:
                        if (w.relevantGroup(w.trigOf(t).targetGroup)) return true;
                        break;
                    case 3006:
                    case 3007:
                    case 3008:
                    case 3009:
                    case 3010:
                    case 3011:
                    case 3012:
                    case 3013:
                        if (w.trigOf(t).targetGroup <= 0 || w.relevantGroup(w.trigOf(t).targetGroup)) return true;
                        break;
                    case 1817:
                    case 3619:
                    case 3614:
                    case 3616:
                    case 3617:
                    case 3022:
                    case 2900:
                    case 2899:
                    case 1616:
                        return true;
                    case 3615:
                        if (w.trigOf(t).targetGroup <= 0 || ringEffectMattersWalk(w, w.trigOf(t).targetGroup, depth + 1, seenGroups)) return true;
                        break;
                    case 1811:
                    case 1049:
                    case 1268:
                    case 3643:
                        if (ringEffectMattersWalk(w, w.trigOf(t).targetGroup, depth + 1, seenGroups)) return true;
                        break;
                    case 3620:
                    case 1912:
                        if (ringEffectMattersWalk(w, w.trigOf(t).targetGroup, depth + 1, seenGroups) ||
                            ringEffectMattersWalk(w, w.trigOf(t).centerGroup, depth + 1, seenGroups))
                            return true;
                        break;
                    case 2068:
                        if (ExtProps const* ex = w.extOf(t))
                            if (std::vector<double> const* list = ex->list(152))
                                for (size_t k = 0; k + 1 < list->size(); k += 2)
                                    if (ringEffectMattersWalk(w, static_cast<int>((*list)[k]), depth + 1, seenGroups))
                                        return true;
                        break;
                    case 3607:
                        if (ExtProps const* ex = w.extOf(t))
                            if (std::vector<double> const* list = ex->list(435))
                                for (size_t k = 0; k + 1 < list->size(); k += 2)
                                    if (ringEffectMattersWalk(w, static_cast<int>((*list)[k]), depth + 1, seenGroups))
                                        return true;
                        break;
                    default:
                        break;
                    }
                }
                return false;
            }
        }

        // returns true if a toggle orb on this group changes gameplay (following spawns/chains up to 5 deep)
        bool ringEffectMatters(World const& w, int group, int depth) {
            static thread_local std::vector<int> tl_seenGroups;
            tl_seenGroups.clear();
            return ringEffectMattersWalk(w, group, depth, tl_seenGroups);
        }

        // at an impasse at x fx: which toggle orbs to take or avoid so the killer groups get moved or turned off
        CauseResult impasseCauses(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx) {
            ix.build(w);
            int const maxG = static_cast<int>(ix.byTarget.size());
            CauseResult out;
            CauseWalk walk{w, bg, ix, fx, out, {}};
            for (short killer : killerGroups) {
                if (killer <= 0 || killer >= maxG) continue;
                for (int r : ix.byTarget[static_cast<size_t>(killer)]) {
                    Obj const& o = w.objs[static_cast<size_t>(r)];
                    bool const rescue = o.id == ObjId::MoveTrigger || o.id == ObjId::RotateTrigger ||
                                        o.id == ObjId::FollowTrigger || o.id == ObjId::FollowPlayerYTrigger ||
                                        (o.id == ObjId::ToggleTrigger && causeDeactivates(w, o));
                    if (!rescue || o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) continue;
                    if (!(o.x > fx - 2400.f && o.x < fx + 600.f)) continue;
                    if (!o.spawnTriggered && walk.fired(r)) continue;
                    walk.whyNot(r, 0);
                }
            }
            return out;
        }

        // item conditions that would have avoided the impasse (same arguments as impasseCauses)
        std::vector<ItemTarget> itemTargetsFor(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx) {
            ix.build(w);
            int const maxG = static_cast<int>(ix.byTarget.size());
            std::vector<ItemTarget> out;
            auto fromCounters = [&](short group) {
                for (int a : ix.byTarget[static_cast<size_t>(group)]) {
                    Obj const& c = w.objs[static_cast<size_t>(a)];
                    if ((c.id != ObjId::InstantCountTrigger && c.id != ObjId::CountTrigger) || !causeActivates(w, c) ||
                        c.spawnTriggered || c.touchTriggered || !(c.x < fx))
                        continue;
                    if (trigGroupDisabled(bg, c)) continue;
                    if (std::any_of(out.begin(), out.end(), [&](ItemTarget const& t) {
                            return t.idx == a || (t.item == std::clamp(w.trigOf(c).itemID, 0, 9999) && t.count == w.trigOf(c).count && t.group == group);
                        }))
                        continue;
                    ItemTarget t;
                    t.idx = a;
                    t.item = std::clamp(w.trigOf(c).itemID, 0, 9999);
                    t.count = w.trigOf(c).count;
                    t.group = group;
                    t.x = c.x;
                    for (int a2 : ix.byTarget[static_cast<size_t>(group)]) {
                        Obj const& c2 = w.objs[static_cast<size_t>(a2)];
                        if ((c2.id == ObjId::InstantCountTrigger || c2.id == ObjId::CountTrigger) &&
                            causeActivates(w, c2) && !c2.spawnTriggered && !c2.touchTriggered && c2.x < fx)
                            t.x = std::max(t.x, c2.x);
                    }
                    t.mode = c.id == ObjId::CountTrigger ? 3 : (w.trigOf(c).compare == 1 ? 1 : w.trigOf(c).compare == 2 ? 2 : 0);
                    t.x0 = c.x;
                    if (c.id == ObjId::CountTrigger) t.x = std::max(t.x, fx - 90.f);
                    if (t.dist(trigItemValue(bg, t.item)) == 0) continue;
                    out.push_back(t);
                }
            };
            {
                float const px = bg.p1.x;
                float const py = bg.p1.y;
                std::vector<short> offGroups;
                for (auto const& o : w.objs) {
                    if (o.type != Solid && o.type != Slope) continue;
                    if (o.rect.maxX() < px - 240.f || o.rect.x > px + 240.f || o.rect.maxY() < py - 150.f ||
                        o.rect.y > py + 150.f)
                        continue;
                    for (short group : w.groupsOf(o))
                        if (group > 0 && group < maxG && !trigGroupOn(bg, group) &&
                            std::find(offGroups.begin(), offGroups.end(), group) == offGroups.end())
                            offGroups.push_back(group);
                    if (offGroups.size() > 16) break;
                }
                for (short group : offGroups) fromCounters(group);
            }
            for (short killer : killerGroups) {
                if (killer <= 0 || killer >= maxG) continue;
                for (int r : ix.byTarget[static_cast<size_t>(killer)]) {
                    Obj const& o = w.objs[static_cast<size_t>(r)];
                    bool const rescue =
                            ((o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && causeDeactivates(w, o)) ||
                            (o.id == ObjId::ToggleTrigger && causeDeactivates(w, o));
                    if (!rescue) continue;
                    if (!o.spawnTriggered && !(o.x > fx - 2400.f && o.x < fx + 600.f)) continue;
                    for (short group : w.groupsOf(o)) {
                        if (group <= 0 || group >= maxG || (!o.spawnTriggered && trigGroupOn(bg, group))) continue;
                        fromCounters(group);
                    }
                }
            }
            avoidTargets(w, bg, ix, killerGroups, fx, out);
            compareTargets(w, bg, ix, killerGroups, fx, out);
            return out;
        }

        // walks CauseIndex backward from killer groups across spawn/toggle/counter/compare/collision/pickup chains
        // to find the earliest activated or relevant upstream causal decision x in [fx - 15000, fx - 120]
        bool findUpstreamCauseX(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups,
                                  float fx, float& outMinX, int& outCauseUid) {
            ix.build(w);
            int const maxG = static_cast<int>(ix.byTarget.size());
            outMinX = 1e30f;
            outCauseUid = 0;
            if (killerGroups.empty()) return false;
            std::vector<uint8_t> seenObj(w.objs.size(), 0);
            std::vector<uint8_t> seenGroup(static_cast<size_t>(maxG), 0);
            auto noteCandidate = [&](int idx) {
                Obj const& o = w.objs[static_cast<size_t>(idx)];
                if (o.x >= fx - 120.f || o.x < fx - 15000.f) return;
                bool active = false;
                if (o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) {
                    if (auto const* st = bg.osFind(idx); st && st->activated) active = true;
                } else if (o.cls == 1 && trigActivatedBit(bg, idx)) {
                    active = true;
                }
                if (active && o.x < outMinX) {
                    outMinX = o.x;
                    outCauseUid = o.uid;
                }
            };
            std::vector<int> frontier;
            for (short g : killerGroups) {
                if (g <= 0 || g >= maxG || seenGroup[static_cast<size_t>(g)]) continue;
                seenGroup[static_cast<size_t>(g)] = 1;
                for (int idx : ix.byTarget[static_cast<size_t>(g)]) {
                    Obj const& o = w.objs[static_cast<size_t>(idx)];
                    if (o.x > fx + 600.f || o.x < fx - 15000.f) continue;
                    bool const causal = o.id == ObjId::ToggleTrigger || o.id == ObjId::ToggleOrb ||
                                        o.id == ObjId::ToggleBlock || o.id == ObjId::SpawnTrigger ||
                                        o.id == ObjId::CountTrigger || o.id == ObjId::InstantCountTrigger ||
                                        o.id == ObjId::ItemCompareTrigger || o.id == ObjId::InstantCollisionTrigger ||
                                        o.id == ObjId::CollisionTrigger || o.id == ObjId::MoveTrigger;
                    if (!causal || seenObj[static_cast<size_t>(idx)]) continue;
                    seenObj[static_cast<size_t>(idx)] = 1;
                    frontier.push_back(idx);
                }
            }
            for (int depth = 0; depth < 6 && !frontier.empty(); ++depth) {
                std::vector<int> next;
                for (int idx : frontier) {
                    Obj const& o = w.objs[static_cast<size_t>(idx)];
                    bool const decision = o.touchTriggered || o.id == ObjId::ToggleOrb ||
                                          o.id == ObjId::ToggleBlock || o.id == ObjId::CountTrigger ||
                                          o.id == ObjId::InstantCountTrigger || o.id == ObjId::ItemCompareTrigger ||
                                          o.id == ObjId::InstantCollisionTrigger || o.id == ObjId::CollisionTrigger;
                    if (decision) noteCandidate(idx);
                    if (o.spawnTriggered || o.id == ObjId::ToggleTrigger || o.id == ObjId::CountTrigger ||
                        o.id == ObjId::InstantCountTrigger || o.id == ObjId::ItemCompareTrigger ||
                        o.id == ObjId::InstantCollisionTrigger || o.id == ObjId::CollisionTrigger) {
                        for (short g : w.groupsOf(o)) {
                            if (g <= 0 || g >= maxG || seenGroup[static_cast<size_t>(g)]) continue;
                            seenGroup[static_cast<size_t>(g)] = 1;
                            for (int src : ix.byTarget[static_cast<size_t>(g)]) {
                                if (seenObj[static_cast<size_t>(src)]) continue;
                                Obj const& s = w.objs[static_cast<size_t>(src)];
                                if (s.x > fx + 60.f || s.x < fx - 15000.f) continue;
                                bool const link = s.id == ObjId::SpawnTrigger || s.id == ObjId::ToggleTrigger ||
                                                  s.id == ObjId::ToggleOrb || s.id == ObjId::ToggleBlock ||
                                                  s.id == ObjId::CountTrigger || s.id == ObjId::InstantCountTrigger ||
                                                  s.id == ObjId::ItemCompareTrigger ||
                                                  s.id == ObjId::InstantCollisionTrigger ||
                                                  s.id == ObjId::CollisionTrigger;
                                if (!link) continue;
                                seenObj[static_cast<size_t>(src)] = 1;
                                next.push_back(src);
                            }
                        }
                    }
                    // Also follow item producers for counters/compares
                    if (o.id == ObjId::CountTrigger || o.id == ObjId::InstantCountTrigger ||
                        o.id == ObjId::ItemCompareTrigger) {
                        int const item1 = std::clamp(w.trigOf(o).itemID, 0, 9999);
                        int const item2 = o.id == ObjId::ItemCompareTrigger ? std::clamp(w.trigOf(o).itemID2, 0, 9999) : 0;
                        if (item1 > 0 || item2 > 0) {
                            for (size_t k = 0; k < w.objs.size(); ++k) {
                                Obj const& p = w.objs[k];
                                if (p.x >= o.x || p.x < fx - 15000.f) continue;
                                if ((p.id == ObjId::PickupTrigger || p.type == Collectible || p.type == UserCoin) &&
                                    ((item1 > 0 && w.trigOf(p).itemID == item1) || (item2 > 0 && w.trigOf(p).itemID == item2))) {
                                    if (p.type == Collectible || p.type == UserCoin) {
                                        if (auto const* st = bg.osFind(static_cast<int>(k)); st && st->activated && p.x < outMinX) {
                                            outMinX = p.x;
                                            outCauseUid = p.uid;
                                        }
                                    } else if (!seenObj[k]) {
                                        seenObj[k] = 1;
                                        next.push_back(static_cast<int>(k));
                                    }
                                }
                            }
                        }
                    }
                }
                frontier.swap(next);
            }
            return outCauseUid > 0 && outMinX < 1e29f;
        }

        // returns the item targets that are not met, or that are met but have a trigger that should not have fired, and that can be avoided by not touching some triggers
        void avoidTargets(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx, std::vector<ItemTarget>& out) {
            int const maxG = static_cast<int>(ix.byTarget.size());
            std::vector<short> groups(killerGroups.begin(), killerGroups.end());
            {
                float const py = bg.p1.y;
                for (auto const& o : w.objs) {
                    if (o.type != Hazard && o.type != Solid) continue;
                    if (o.rect.maxX() < fx - 150.f || o.rect.x > fx + 300.f || o.rect.maxY() < py - 600.f ||
                        o.rect.y > py + 600.f)
                        continue;
                    for (short gr : w.groupsOf(o))
                        if (gr > 0 && gr < maxG && trigGroupOn(bg, gr) &&
                            std::find(groups.begin(), groups.end(), gr) == groups.end())
                            groups.push_back(gr);
                    if (groups.size() > 64) break;
                }
            }
            for (short killer : groups) {
                if (killer <= 0 || killer >= maxG) continue;
                for (int a : ix.byTarget[static_cast<size_t>(killer)]) {
                    Obj const& c = w.objs[static_cast<size_t>(a)];
                    if ((c.id != ObjId::InstantCountTrigger && c.id != ObjId::CountTrigger) || !causeActivates(w, c) ||
                        c.spawnTriggered || c.touchTriggered || !(c.x < fx + 600.f) || c.x < fx - 6000.f)
                        continue;
                    ItemTarget t;
                    t.idx = a;
                    t.item = std::clamp(w.trigOf(c).itemID, 0, 9999);
                    t.group = killer;
                    t.avoid = true;
                    if (c.id == ObjId::InstantCountTrigger) {
                        if (w.trigOf(c).compare == 2) {
                            t.mode = 1;
                            t.count = w.trigOf(c).count - 1;
                        } else if (w.trigOf(c).compare == 1) {
                            t.mode = 2;
                            t.count = w.trigOf(c).count + 1;
                        } else
                            continue;
                    } else if (w.trigOf(c).count >= 0) {
                        t.mode = 2;
                        t.count = w.trigOf(c).count;
                    } else {
                        t.mode = 1;
                        t.count = w.trigOf(c).count;
                    }
                    if (t.dist(trigItemValue(bg, t.item)) == 0) continue;
                    if (std::any_of(out.begin(), out.end(), [&](ItemTarget const& o) { return o.idx == a; })) continue;
                    t.x = c.x;
                    float x0 = c.x;
                    for (auto const& o : w.objs) {
                        if (w.trigOf(o).itemID != t.item || o.x > c.x || o.x < c.x - 15000.f) continue;
                        if ((o.type == Collectible || o.type == UserCoin) && o.tf(Obj::TF_PickupItem))
                            x0 = std::min(x0, o.x);
                        else if (o.id == ObjId::PickupTrigger && o.spawnTriggered)
                            for (short gr : w.groupsOf(o)) {
                                if (gr <= 0 || gr >= maxG) continue;
                                for (int s : ix.byTarget[static_cast<size_t>(gr)]) {
                                    Obj const& act = w.objs[static_cast<size_t>(s)];
                                    if ((act.id == 1595 || act.id == ObjId::ToggleOrb) && act.x < c.x &&
                                        act.x > c.x - 15000.f)
                                        x0 = std::min(x0, act.x);
                                }
                            }
                    }
                    t.x0 = x0;
                    out.push_back(t);
                }
            }
        }

        // tries to find item compare triggers that would have avoided the impasse
        void compareTargets(World const& w, Game const& bg, CauseIndex& ix, std::vector<short> const& killerGroups, float fx, std::vector<ItemTarget>& out) {
            constexpr int kDepth = 5;
            int const maxG = static_cast<int>(ix.byTarget.size());
            std::vector<char> inChain(static_cast<size_t>(maxG), 0);
            std::vector<short> chain;
            std::vector<short> todo;
            for (short killer : killerGroups)
                if (killer > 0 && killer < maxG && !inChain[static_cast<size_t>(killer)]) {
                    inChain[static_cast<size_t>(killer)] = 1;
                    todo.push_back(killer);
                    chain.push_back(killer);
                }
            for (int depth = 0; depth < kDepth && !todo.empty() && chain.size() < 256; ++depth) {
                std::vector<short> next;
                for (short group : todo)
                    for (int a : ix.byTarget[static_cast<size_t>(group)]) {
                        Obj const& o = w.objs[static_cast<size_t>(a)];
                        bool const turnsOn =
                                o.id == ObjId::SpawnTrigger || (o.id == ObjId::ToggleTrigger && causeActivates(w, o));
                        if (!turnsOn) continue;
                        for (short g2 : w.groupsOf(o))
                            if (g2 > 0 && g2 < maxG && !inChain[static_cast<size_t>(g2)]) {
                                inChain[static_cast<size_t>(g2)] = 1;
                                next.push_back(g2);
                                chain.push_back(g2);
                            }
                    }
                todo = std::move(next);
            }
            for (short group : chain) {
                if (!trigGroupOn(bg, group)) continue;
                for (int r : ix.byTarget[static_cast<size_t>(group)]) {
                    Obj const& rescue = w.objs[static_cast<size_t>(r)];
                    if (rescue.id != ObjId::ToggleTrigger || !causeDeactivates(w, rescue) || !rescue.spawnTriggered)
                        continue;
                    for (short rg : w.groupsOf(rescue)) {
                        if (rg <= 0 || rg >= maxG) continue;
                        for (int ci : ix.byTarget[static_cast<size_t>(rg)]) {
                            Obj const& c = w.objs[static_cast<size_t>(ci)];
                            if (c.id != ObjId::ItemCompareTrigger || w.trigOf(c).targetGroup != rg || c.spawnTriggered ||
                                c.touchTriggered || !(c.x < fx))
                                continue;
                            if (trigCompareGap(bg, c) == 0) continue;
                            if (std::any_of(out.begin(), out.end(), [&](ItemTarget const& t) { return t.idx == ci; }))
                                continue;
                            ItemTarget t;
                            t.idx = ci;
                            t.cmp = ci;
                            t.item = std::clamp(w.trigOf(c).itemID2 > 0 ? w.trigOf(c).itemID2 : w.trigOf(c).itemID, 0, 9999);
                            t.group = rg;
                            t.x = c.x;
                            t.x0 = c.x - 600.f;
                            for (auto const& p : w.objs) {
                                if (p.id != ObjId::PickupTrigger || (w.trigOf(p).itemID != w.trigOf(c).itemID && w.trigOf(p).itemID != w.trigOf(c).itemID2))
                                    continue;
                                if (!p.spawnTriggered && p.x < c.x && p.x > c.x - 3000.f) t.x0 = std::min(t.x0, p.x);
                                for (short pg : w.groupsOf(p)) {
                                    if (pg <= 0 || pg >= maxG) continue;
                                    for (int ai : ix.byTarget[static_cast<size_t>(pg)]) {
                                        Obj const& a = w.objs[static_cast<size_t>(ai)];
                                        if (!a.spawnTriggered && a.x < c.x && a.x > c.x - 3000.f)
                                            t.x0 = std::min(t.x0, a.x);
                                    }
                                }
                            }
                            out.push_back(t);
                        }
                    }
                }
            }
        }

    }
}
