// Beam search for a full input path through the level, offline and live (several threads). This file has the
// entry point, the setup of a run and its main loop; the other search_*.cpp files have the level maps, the costs and the stages of one tick.

#include "search_internal.hpp"
#include "robust.hpp"
#if defined(__linux__)
#include <sched.h>
#endif

namespace ap::sim {
    namespace search_impl {
        // value of a persistent item when the level starts (0 if not saved)
        int menuStartValue(World const& w, int item) {
            for (auto const& e : w.persistentItems)
                if (e.first == item) return e.second;
            return 0;
        }

    }

    // returns true if the state set a forbidden menu value or touched a low detail mode object
    bool menuViolation(Game const& g) {
        World const& w = *g.world;
        for (int idx : w.ldmTouch) {
            Obj const& o = w.objs[static_cast<size_t>(idx)];
            if (o.cls == 1 && o.touchTriggered) {
                if (g.trig.on && trigActivatedBit(g, idx)) return true;
                continue;
            }
            auto const* state = g.osFind(idx);
            if (state &&
                (state->activatedByPlayer1 || state->activatedByPlayer2 || state->activated || state->destroyed))
                return true;
        }
        for (auto const& menu : w.menus) {
            if (menu.forbid.empty()) continue;
            int const value = trigItemValue(g, menu.item);
            if (value == menuStartValue(w, menu.item)) continue;
            if (std::find(menu.forbid.begin(), menu.forbid.end(), value) != menu.forbid.end()) return true;
        }
        return false;
    }

    // returns true if every wanted menu value is set (and saved when the level can save it)
    bool menuGoalReached(Game const& g) {
        World const& w = *g.world;
        if (!g.trig.on || !g.trig.h) return false;
        bool any = false;
        for (auto const& menu : w.menus) {
            if (!menu.hasPrefer) continue;
            any = true;
            if (trigItemValue(g, menu.item) != menu.prefer) return false;
            bool const canPersist =
                    std::find(w.persistItemIds.begin(), w.persistItemIds.end(), menu.item) != w.persistItemIds.end();
            auto const& persisted = g.trig.r().persistItems;
            if (canPersist && std::find(persisted.begin(), persisted.end(), menu.item) == persisted.end()) return false;
        }
        return any;
    }

    // returns true if the wanted menu values differ from the starting ones
    bool menuWanted(World const& w) {
        for (auto const& menu : w.menus)
            if (menu.hasPrefer && menuStartValue(w, menu.item) != menu.prefer) return true;
        return false;
    }

    // persistent items (item, value) as the next attempt will start with them
    std::vector<std::pair<int, int>> persistAfterOf(Game const& g) {
        World const& w = *g.world;
        std::vector<std::pair<int, int>> out = w.persistentItems;
        if (!g.trig.on || !g.trig.h) return out;
        for (int id : g.trig.r().persistItems) {
            int const value = trigItemValue(g, id);
            bool found = false;
            for (auto& e : out) {
                if (e.first == id) {
                    e.second = value;
                    found = true;
                    break;
                }
            }
            if (!found) out.emplace_back(id, value);
        }
        std::sort(out.begin(), out.end());
        return out;
    }

    // starts the clock and the result, and lists the speed portals that move triggers bring from afar (the search uses a finer grid near them)
    auto SearchRun::beginRun() -> void {
        startTime = std::chrono::steady_clock::now();
        res.startTick = start.tick;
        tps = (opt.tps == 240.0 && start.world && start.world->tps != 240.0) ? start.world->tps : opt.tps;
        if (!(tps > 0.0) || !std::isfinite(tps)) tps = 240.0;
        tpsScale = (tps == 240.0) ? 1.0 : (tps / 240.0);
        tpsFineScale = (tps > 240.0) ? static_cast<float>(std::clamp(1.0 / tpsScale, 0.05, 1.0)) : 1.f;
        highTpsStride = (tps > 240.0) ? std::clamp(static_cast<int>(std::llround(tps / 240.0)), 1, 8) : 1;
        basePressGap = std::max(1, opt.minPressGap);
        if (opt.scalePressGap && tpsScale != 1.0)
            basePressGap = std::clamp(scaleTicks(opt.minPressGap), 1, 32);
        for (int i = 0; i < kNLadder; ++i) {
            scaledLadder[static_cast<size_t>(i)] = kLadder[i];
            scaledLadder[static_cast<size_t>(i)].back = scaleTicks(kLadder[i].back);
        }
        fourSeconds = scaleTicks(kFourSeconds);
        softRoom = scaleTicks(kSoftRoom);
        cutsceneTicks = scaleTicks(kCutsceneTicks);
        fixedAhead = scaleTicks(kFixedAhead);
        ringGap = scaleTicks(kRingGap);
        lineagePeriod = scaleTicks(kLineagePeriod);
        revisitAge = scaleTicks(kRevisitAge);
        decisionSettle = scaleTicks(kDecisionSettle);
        stallTicks = scaleTicks(kStallTicks);
        stallKeep = scaleTicks(kStallKeep);
        choiceFresh = scaleTicks(kChoiceFresh);
        freeOutKill = scaleTicks(kFreeOutKill);
        liveRungLead = scaleTicks(kLiveRungLead);
        learnedBack = scaleTicks(720);
        commitInterval = scaleTicks0(opt.commitInterval);
        commitLag = scaleTicks0(opt.commitLag);
        softInterval = scaleTicks0(opt.softInterval);
        minLead = scaleTicks0(opt.minLead);
        minLeadLow = scaleTicks0(opt.minLeadLow);
        leadResume = scaleTicks0(opt.leadResume);
        stuckKill = scaleTicks0(opt.stuckKill);
        awayKill = scaleTicks0(opt.awayKill);
        escapeKill = scaleTicks0(opt.escapeKill);
        escapeGrace = scaleTicks0(opt.escapeGrace);
        g_debtFirst = opt.portalDebt;
        g_waveExitReach.store(opt.waveExitReach, std::memory_order_relaxed);
        endTick = opt.horizonTicks > 0 ? start.tick + opt.horizonTicks : (1 << 30);
        if (start.world) {
            World const& world = *start.world;

            std::unordered_map<int, float> maxMoveOfGroup;
            for (auto const& o : world.objs)
                if (o.id == ObjId::MoveTrigger && o.cls == 1 && world.trigOf(o).targetGroup > 0) {
                    float const dist = std::fabs(world.trigOf(o).mvX) + std::fabs(world.trigOf(o).mvY);
                    float& maxMove = maxMoveOfGroup[world.trigOf(o).targetGroup];
                    maxMove = std::max(maxMove, dist);
                }
            for (auto const& cluster : world.portalClusters) {
                if (!cluster.speed || !cluster.dyn) continue;
                float moved = 0.f;
                for (int member : cluster.members)
                    for (short group : world.groupsOf(world.objs[static_cast<size_t>(member)]))
                        if (auto it = maxMoveOfGroup.find(group); it != maxMoveOfGroup.end())
                            moved = std::max(moved, it->second);
                if (moved > 300.f) dynSpeedX.push_back(cluster.passX);
            }
        }
        std::sort(dynSpeedX.begin(), dynSpeedX.end());
        if (debugOptions().check && start.world)
            std::fprintf(stderr, "[level] %zu speed portal cluster(s) brought from afar, %zu persistent item(s), %d inert interface object(s)\n", dynSpeedX.size(), start.world->persistItemIds.size(), start.world->uiObjects);
    }

    // level maps that the costs read: portal clusters, objects to touch, structure, void and end zone
    auto SearchRun::buildCues() -> void {
        track.init(start);
        tieSalt = opt.tieSalt;
        if (start.world) {
            cues.clusters = &start.world->portalClusters;
            cues.passX = start.world->clusterPassX;
            std::vector<int> toTouch = opt.mustTouch;

            if (opt.autoTouch && start.trig.on) {
                World const& w = *start.world;
                for (size_t i = 0; i < w.objs.size(); ++i) {
                    Obj const& o = w.objs[i];
                    if (o.cls != 1 || !o.touchTriggered || o.spawnTriggered || !hasSimEffect(o.id) ||
                        !touchMatters(w, o))
                        continue;
                    if (o.id == ObjId::SpeedSlow || o.id == ObjId::SpeedNormal || o.id == ObjId::SpeedFast ||
                        o.id == ObjId::SpeedFaster || o.id == ObjId::SpeedFastest)
                        continue;
                    if (o.rect.w > 600.f || o.rect.h > 600.f) continue;
                    if (isTrapTouch(w, o)) continue;
                    if (o.multiTriggered) continue;
                    toTouch.push_back(static_cast<int>(i));
                }
                std::sort(toTouch.begin(), toTouch.end());
                toTouch.erase(std::unique(toTouch.begin(), toTouch.end()), toTouch.end());
            }

            if (opt.trapTouchCost > 0 && start.trig.on) {
                World const& w = *start.world;
                for (size_t i = 0; i < w.objs.size(); ++i) {
                    Obj const& o = w.objs[i];
                    if (o.cls != 1 || !o.touchTriggered || o.multiTriggered || !isTrapTouch(w, o)) continue;
                    cues.traps.push_back(Trap{o.rect.x - 60.f, o.rect.x + o.rect.w + 60.f, static_cast<int>(i)});
                    if (debugOptions().check)
                        std::fprintf(stderr,"[trap] touch trigger uid %d (x %.0f, y %.0f): turns off a part of the level ahead or turns a hidden wall back on, avoided\n", o.uid, o.x, o.y);
                }
                std::sort(cues.traps.begin(), cues.traps.end(), [](Trap const& a, Trap const& b) { return a.x0 < b.x0; });
            }

            for (int idx : toTouch) {
                if (idx < 0 || static_cast<size_t>(idx) >= start.world->objs.size()) continue;
                Obj const& o = start.world->objs[static_cast<size_t>(idx)];
                World::PortalCluster cluster;
                cluster.passX = o.rect.x + o.rect.w + 15.f;
                cluster.approachX = o.rect.x - 15.f;
                cluster.yLo = o.rect.y;
                cluster.yHi = o.rect.y + o.rect.h;
                cluster.members.push_back(idx);
                cues.extra.push_back(std::move(cluster));
                cues.passX.emplace_back(cues.extra.back().passX, -static_cast<int>(cues.extra.size()));
            }
            std::sort(cues.passX.begin(), cues.passX.end());

            if (opt.missedPortalCost > 0) {
                for (auto const& e : cues.passX) {
                    World::PortalCluster const& cluster = clusterOf(cues, e.second);
                    if (prepaid(cluster) && cluster.approachX < 1e29f)
                        cues.approachX.emplace_back(cluster.approachX, e.second);
                }
                std::sort(cues.approachX.begin(), cues.approachX.end());
            }

            if (opt.bandCost > 0) buildBands(*start.world, cues.bands);
            for (size_t k = 0; k < start.world->objs.size(); ++k) {
                Obj const& o = start.world->objs[k];
                if ((o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && start.world->trigOf(o).targetGroup > 0)
                    choiceObjs.emplace_back(o.x, static_cast<int>(k));
                if (o.isRing()) ringX.push_back(o.x);
                if (o.isPad()) padX.push_back(o.x);
                if (o.cls == 1 && o.id == ObjId::EventTrigger) hasEventTrigger = true;
            }
            std::sort(choiceObjs.begin(), choiceObjs.end());
            std::sort(ringX.begin(), ringX.end());
            std::sort(padX.begin(), padX.end());
            if (opt.emptyCost > 0) buildEmpty(*start.world, cues.empty);
            if (opt.extentCost > 0) buildExtent(*start.world, cues.extent, 105.f);

            if (opt.pruneVoid && !start.world->platformer) buildVoidHull(*start.world, cues.voidHull);
            if (opt.awayKill > 0 && !start.world->platformer && !start.world->twoPlayer)
                cues.presence.build(*start.world);
            if ((opt.escapeKill > 0 || opt.escapeCost > 0 || opt.speedSepGround || opt.antiSecretWay || opt.humanClicks) &&
                !start.world->platformer) {
                cues.structure.build(*start.world);
                if (opt.antiSecretWay) cues.structure.buildIntent(*start.world);
            }
            if (!start.world->platformer) {
                constexpr float kEndSlack = 900.f;
                float const endX = endActivationX(*start.world);
                if (endX < std::numeric_limits<float>::infinity()) {
                    cues.endZoneX = endX - kEndSlack;
                    if (debugOptions().check)
                        std::fprintf(stderr, "[end] End trigger fires at x %.0f: void rules lifted from x %.0f\n", endX, cues.endZoneX);
                } else if (start.world->length > 0.f) {
                    float const doneX = start.world->length - 300.f;
                    cues.endZoneX = doneX - kEndSlack;
                    cues.voidEndX = doneX - 2400.f;
                    if (debugOptions().check)
                        std::fprintf(
                                stderr,
                                "[end] level complete at x %.0f: void rules lifted from x %.0f, falls into the void "
                                "allowed from x %.0f\n",
                                doneX, cues.endZoneX, cues.voidEndX);
                }
            }
        }
    }

    // counters the level waits for: count triggers, the clicks owed to event triggers, the pace of the items
    auto SearchRun::findItemGoals() -> void {
        if (start.world && start.trig.on)
            for (auto const& o : start.world->objs)
                if (o.cls == 1 && (o.id == ObjId::CountTrigger || o.id == ObjId::InstantCountTrigger) &&
                    !o.spawnTriggered && !o.touchTriggered)
                    countTargets.push_back(CountTarget{std::clamp(start.world->trigOf(o).itemID, 0, 9999), start.world->trigOf(o).count, o.x, o.id == ObjId::InstantCountTrigger});
        if (start.world && start.trig.on) {
            World const& w = *start.world;
            hasClickCountGoal = false;
            for (auto const& e : w.objs) {
                if (e.cls != 1 || (e.id != ObjId::EventTrigger && e.id != 1595) || e.spawnTriggered ||
                    e.touchTriggered || w.trigOf(e).targetGroup <= 0)
                    continue;
                for (int i : w.allOfGroup(w.trigOf(e).targetGroup)) {
                    Obj const& pick = w.objs[static_cast<size_t>(i)];
                    if (pick.cls != 1 || pick.id != ObjId::PickupTrigger) continue;
                    int const item = std::clamp(w.trigOf(pick).itemID, 0, 9999);
                    for (auto const& target : countTargets)
                        if (target.item == item && target.x >= e.x - 600.f) {
                            hasClickCountGoal = true;
                            if (e.id == ObjId::EventTrigger)
                                clickZones.push_back(
                                        ClickZone{e.x - 30.f, std::max(e.x, target.x) + 1500.f, item, target.count});
                        }
                }
            }
            if (debugOptions().check)
                for (auto const& z : clickZones)
                    std::fprintf(stderr, "[counter] clicks owed x %.0f .. %.0f (object %d -> %d)\n", z.x0, z.x1, z.item, z.count);
            watchCountItems.clear();
            monoGoals.clear();
            for (auto const& z : clickZones) watchCountItems.push_back(z.item);
            if (hasClickCountGoal)
                for (auto const& target : countTargets) watchCountItems.push_back(target.item);

            // General monotone non-decreasing counter & click-budget analysis:
            // inspect every writer to each referenced item across all trigger types.
            {
                std::set<int> nonMonoItems;
                bool allNonMono = false;
                std::map<int, std::vector<int>> pickupsByGroup;
                std::map<int, std::vector<int>> countTrigByItem;
                std::map<int, std::vector<int>> instCountByItem;
                std::set<int> comparedItems;
                std::map<int, std::vector<int>> targetsByGroup;
                std::set<int> clickItems;
                std::set<int> spawnedItems;

                for (size_t i = 0; i < w.objs.size(); ++i) {
                    Obj const& o = w.objs[i];
                    if (o.cls == 1 && o.id == ObjId::PickupTrigger) {
                        ObjTrig const& ot = w.trigOf(o);
                        int const item = std::clamp(ot.itemID, 0, 9999);
                        if (ot.compare != 0 || o.tf(Obj::TF_CountOverride) || ot.count < 0)
                            nonMonoItems.insert(item);
                        else if (ot.count > 0) {
                            for (short gr : w.groupsOf(o))
                                if (gr > 0) pickupsByGroup[gr].push_back(item);
                        }
                    } else if ((o.type == Collectible || o.type == UserCoin) && o.tf(Obj::TF_PickupItem)) {
                        int const item = std::clamp(w.trigOf(o).itemID, 0, 9999);
                        if (o.tf(Obj::TF_SubtractCount)) nonMonoItems.insert(item);
                    } else if (o.cls == 1 && o.id == 3619 && o.ext >= 0) {
                        int const targetMode0 = static_cast<int>(w.prop(o, 478));
                        int const targetMode = targetMode0 < 1 ? 1 : targetMode0;
                        if (targetMode == 1) nonMonoItems.insert(std::clamp(w.trigOf(o).targetGroup, 0, 9999));
                    } else if (o.cls == 1 && o.id == ObjId::PersistentItemTrigger && o.ext >= 0) {
                        if (w.prop(o, 494) == 0.0 && w.prop(o, 493) != 0.0) {
                            if (w.prop(o, 492) != 0.0)
                                allNonMono = true;
                            else
                                nonMonoItems.insert(std::clamp(w.trigOf(o).itemID, 0, 9999));
                        }
                    } else if (o.cls == 1 && o.id == ObjId::ItemCompareTrigger) {
                        comparedItems.insert(std::clamp(w.trigOf(o).itemID, 0, 9999));
                        comparedItems.insert(std::clamp(w.trigOf(o).itemID2, 0, 9999));
                    } else if (o.cls == 1 && o.id == ObjId::CountTrigger) {
                        if (o.spawnTriggered || o.touchTriggered)
                            spawnedItems.insert(std::clamp(w.trigOf(o).itemID, 0, 9999));
                        else
                            countTrigByItem[std::clamp(w.trigOf(o).itemID, 0, 9999)].push_back(static_cast<int>(i));
                    } else if (o.cls == 1 && o.id == ObjId::InstantCountTrigger) {
                        if (o.spawnTriggered || o.touchTriggered)
                            spawnedItems.insert(std::clamp(w.trigOf(o).itemID, 0, 9999));
                        else
                            instCountByItem[std::clamp(w.trigOf(o).itemID, 0, 9999)].push_back(static_cast<int>(i));
                    }
                    if (o.cls == 1 && (o.id == ObjId::ToggleTrigger || o.id == ObjId::SpawnTrigger)) {
                        int const tg = w.trigOf(o).targetGroup;
                        if (tg > 0) targetsByGroup[tg].push_back(static_cast<int>(i));
                    }
                }
                // Identify click-driven items via TouchTrigger (1595) or EventTrigger (3604) -> PickupTrigger (1817).
                std::map<int, float> clickStartX;
                auto markClickGroup = [&](int group, float trigX, int depth, auto&& self) -> void {
                    if (group <= 0 || depth > 2) return;
                    if (auto it = pickupsByGroup.find(group); it != pickupsByGroup.end()) {
                        for (int item : it->second) {
                            clickItems.insert(item);
                            auto sit = clickStartX.find(item);
                            if (sit == clickStartX.end() || trigX < sit->second) clickStartX[item] = trigX;
                        }
                    }
                    for (int idx : w.allOfGroup(group)) {
                        Obj const& ch = w.objs[static_cast<size_t>(idx)];
                        if (ch.cls == 1 && ch.id == ObjId::SpawnTrigger && w.trigOf(ch).targetGroup > 0)
                            self(w.trigOf(ch).targetGroup, trigX, depth + 1, self);
                    }
                };
                for (auto const& o : w.objs) {
                    if (o.cls != 1 || (o.id != 1595 && o.id != ObjId::EventTrigger) || o.spawnTriggered ||
                        o.touchTriggered)
                        continue;
                    markClickGroup(w.trigOf(o).targetGroup, o.x, 0, markClickGroup);
                }

                // Collect toggle effects reachable (<=2 hops) from a CountTrigger's target group.
                auto collectToggles = [&](int group) {
                    std::vector<std::pair<int, bool>> eff;
                    if (group <= 0) return eff;
                    std::vector<std::pair<int, int>> q{{group, 0}};
                    std::set<int> seenG{group};
                    for (size_t qi = 0; qi < q.size(); ++qi) {
                        int const gr = q[qi].first;
                        int const d = q[qi].second;
                        for (int idx : w.allOfGroup(gr)) {
                            Obj const& m = w.objs[static_cast<size_t>(idx)];
                            if (m.cls != 1) continue;
                            if (m.id == ObjId::ToggleTrigger) {
                                int const tg = w.trigOf(m).targetGroup;
                                if (tg > 0) eff.emplace_back(tg, m.tf(Obj::TF_ActivateGroup));
                            } else if (m.id == ObjId::SpawnTrigger && d < 2) {
                                int const tg = w.trigOf(m).targetGroup;
                                if (tg > 0 && seenG.insert(tg).second) q.emplace_back(tg, d + 1);
                            }
                        }
                    }
                    return eff;
                };
                auto minGeoXOfGroup = [&](int group) -> float {
                    float minX = 1e30f;
                    for (int idx : w.allOfGroup(group)) {
                        Obj const& m = w.objs[static_cast<size_t>(idx)];
                        if (m.type == Solid || m.type == Hazard || m.type == AnimatedHazard || m.type == Slope)
                            if (m.rect.x > start.p1.x) minX = std::min(minX, m.rect.x);
                    }
                    return minX;
                };
                auto isUniqueDeactivator = [&](int targetGrp, int okTrigIdx) {
                    auto it = targetsByGroup.find(targetGrp);
                    if (it == targetsByGroup.end()) return true;
                    for (int idx : it->second) {
                        Obj const& o = w.objs[static_cast<size_t>(idx)];
                        if (o.id != ObjId::ToggleTrigger || o.tf(Obj::TF_ActivateGroup)) continue;
                        if (o.spawnTriggered) {
                            // Allow only toggles owned by okTrigIdx's direct target group.
                            int const okGroup = w.trigOf(w.objs[static_cast<size_t>(okTrigIdx)]).targetGroup;
                            bool owned = false;
                            for (short gr : w.groupsOf(o))
                                if (gr == okGroup) {
                                    owned = true;
                                    break;
                                }
                            if (!owned) return false;
                        } else if (!o.touchTriggered) {
                            return false;
                        }
                    }
                    return true;
                };

                if (!allNonMono) {
                    // Case A: paired CountTrigger (1611) wall guard on a monotone non-decreasing item.
                    for (auto const& kv : countTrigByItem) {
                        int const item = kv.first;
                        if (nonMonoItems.count(item) || comparedItems.count(item) || spawnedItems.count(item)) continue;
                        int const initVal = menuStartValue(w, item);
                        struct CtInfo {
                            int idx;
                            int count;
                            std::vector<std::pair<int, bool>> toggles;
                        };
                        std::vector<CtInfo> cts;
                        for (int idx : kv.second) {
                            Obj const& o = w.objs[static_cast<size_t>(idx)];
                            if (o.tf(Obj::TF_CountMulti)) continue;
                            int const cnt = w.trigOf(o).count;
                            if (cnt <= initVal) continue;
                            cts.push_back(CtInfo{idx, cnt, collectToggles(w.trigOf(o).targetGroup)});
                        }
                        std::sort(cts.begin(), cts.end(), [](CtInfo const& a, CtInfo const& b) { return a.count < b.count; });
                        bool added = false;
                        for (size_t i = 0; i < cts.size() && !added; ++i) {
                            for (auto const& effOk : cts[i].toggles) {
                                if (effOk.second) continue; // need deactivation of wall group
                                int const wallGrp = effOk.first;
                                float const wallX = minGeoXOfGroup(wallGrp);
                                if (!(wallX < 1e29f)) continue;
                                if (!isUniqueDeactivator(wallGrp, cts[i].idx)) continue;
                                int badCount = std::numeric_limits<int>::max();
                                for (size_t j = i + 1; j < cts.size(); ++j) {
                                    if (cts[j].count <= cts[i].count) continue;
                                    for (auto const& effBad : cts[j].toggles) {
                                        if (effBad.first == wallGrp && effBad.second) {
                                            badCount = std::min(badCount, cts[j].count);
                                            break;
                                        }
                                    }
                                }
                                if (badCount < std::numeric_limits<int>::max() && monoGoals.size() < 8) {
                                    bool const isClick = clickItems.count(item) != 0;
                                    float const sx = isClick ? std::max(start.p1.x, clickStartX[item]) : start.p1.x;
                                    monoGoals.push_back(MonoGoal{item, cts[i].count, badCount - 1, sx, wallX, isClick,
                                                                 true, true});
                                    watchCountItems.push_back(item);
                                    added = true;
                                    break;
                                }
                            }
                        }
                    }
                    // Case B: InstantCountTrigger (1811) exact-equality (compare==0) or smaller (compare==2).
                    for (auto const& kv : instCountByItem) {
                        int const item = kv.first;
                        if (nonMonoItems.count(item) || comparedItems.count(item) || spawnedItems.count(item)) continue;
                        if (std::any_of(monoGoals.begin(), monoGoals.end(),
                                        [&](MonoGoal const& g) { return g.item == item; }))
                            continue;
                        if (kv.second.size() != 1) continue;
                        Obj const& o = w.objs[static_cast<size_t>(kv.second[0])];
                        ObjTrig const& ot = w.trigOf(o);
                        if (!(o.x > start.p1.x)) continue;
                        if (ot.compare != 0 && ot.compare != 2) continue;
                        int const initVal = menuStartValue(w, item);
                        int const targetCount = ot.compare == 0 ? ot.count : (ot.count - 1);
                        if (targetCount <= initVal) continue;
                        bool higherCountExists = false;
                        if (auto cit = countTrigByItem.find(item); cit != countTrigByItem.end()) {
                            for (int ci : cit->second)
                                if (w.trigOf(w.objs[static_cast<size_t>(ci)]).count > targetCount)
                                    higherCountExists = true;
                        }
                        if (higherCountExists || monoGoals.size() >= 8) continue;
                        bool const isClick = clickItems.count(item) != 0;
                        float const sx = isClick ? std::max(start.p1.x, clickStartX[item]) : start.p1.x;
                        monoGoals.push_back(MonoGoal{item, targetCount, targetCount, sx, o.x, isClick,
                                                     ot.compare == 0, false});
                        watchCountItems.push_back(item);
                    }
                }
                if (debugOptions().check)
                    for (auto const& mg : monoGoals)
                        std::fprintf(stderr,
                                     "[mono] item %d : target %d, hardMax %d, x %.0f..%.0f, click=%d exact=%d wall=%d\n",
                                     mg.item, mg.targetCount, mg.hardMax, mg.startX, mg.endX, mg.clickDriven ? 1 : 0,
                                     mg.exactEq ? 1 : 0, mg.fromWallPair ? 1 : 0);
            }

            std::sort(watchCountItems.begin(), watchCountItems.end());
            watchCountItems.erase(std::unique(watchCountItems.begin(), watchCountItems.end()), watchCountItems.end());
            if (watchCountItems.size() > 8) watchCountItems.resize(8);
        }
        itemRewardUntilX = std::numeric_limits<float>::infinity();
        if (start.world && start.trig.on) {
            float lastCounterX = -std::numeric_limits<float>::infinity();
            for (auto const& o : start.world->objs) {
                if (o.cls != 1 || (o.id != ObjId::CountTrigger && o.id != ObjId::InstantCountTrigger && o.id != ObjId::ItemCompareTrigger))
                    continue;
                if (o.spawnTriggered || o.touchTriggered) {
                    lastCounterX = std::numeric_limits<float>::infinity();
                    break;
                }
                lastCounterX = std::max(lastCounterX, o.x);
            }
            if (lastCounterX > -std::numeric_limits<float>::infinity()) itemRewardUntilX = lastCounterX + 60.f;
        }
        if (start.world && start.trig.on) {
            std::map<int, PaceItem> byItem;
            std::set<int> unknownItems;
            for (auto const& o : start.world->objs) {
                if (o.cls != 1 || (o.id != ObjId::CountTrigger && o.id != ObjId::InstantCountTrigger))
                continue;
                int const item = std::clamp(start.world->trigOf(o).itemID, 0, 9999);
                if (o.spawnTriggered || o.touchTriggered) {
                    unknownItems.insert(item);
                    continue;
                }
                int threshold = start.world->trigOf(o).count;
                if (o.id == ObjId::InstantCountTrigger) threshold = start.world->trigOf(o).compare == 1 ? start.world->trigOf(o).count + 1 : start.world->trigOf(o).count;
                if (threshold <= 0) continue;
                auto& pace = byItem[item];
                pace.item = item;
                pace.th.emplace_back(o.x, threshold);
            }
            for (auto const& o : start.world->objs)
                if (o.cls == 1 && o.id == ObjId::ItemCompareTrigger) {
                    unknownItems.insert(std::clamp(start.world->trigOf(o).itemID, 0, 9999));
                    unknownItems.insert(std::clamp(start.world->trigOf(o).itemID2, 0, 9999));
                }
            for (auto& e : byItem) {
                if (unknownItems.count(e.first) || paceItems.size() >= 8) continue;
                if (std::any_of(monoGoals.begin(), monoGoals.end(),
                                [&](MonoGoal const& g) { return g.item == e.first; }))
                    continue;
                std::sort(e.second.th.begin(), e.second.th.end());
                paceItems.push_back(std::move(e.second));
            }
        }
    }

    // drops jumps that send the player back to a far away part of the level
    auto SearchRun::findBackPortals() -> void {
        if (!start.world || start.world->platformer) return;
        World const& w = *start.world;
        for (auto const& o : w.objs) {
            if (o.id != ObjId::TeleportArea || w.trigOf(o).targetGroup <= 0 || o.spawnTriggered || o.disabled) continue;
            auto const& dest = w.allOfGroup(w.trigOf(o).targetGroup);
            if (dest.empty()) continue;
            Obj const& d = w.objs[static_cast<size_t>(dest.front())];
            float const back = o.x - d.x;
            if (!(back > 6000.f)) continue;
            backPortals.push_back(BackPortal{o.x, o.y, d.x, d.y});
            if (debugOptions().check)
                std::fprintf(
                        stderr,
                        "[loop] teleport uid %d (x %.0f y %.0f) sends the player back to x %.0f y %.0f ; a lineage "
                        "taking it is dropped\n",
                        o.uid, o.x, o.y, d.x, d.y);
            if (backPortals.size() >= 32) break;
        }
    }

    // finds the item compare triggers that would have avoided the impasse, and returns them sorted by x
    auto SearchRun::findDecisionZones() -> void {
        if (!opt.playedTicks || !start.world || !start.trig.on || start.world->platformer) return;
        World const& w = *start.world;
        causeIx.build(w);
        int const maxG = static_cast<int>(causeIx.byTarget.size());
        std::map<int, std::vector<float>> playerSources;
        auto spawnedByPlayer = [&](Obj const& p) {
            for (short g : w.groupsOf(p)) {
                if (g <= 0 || g >= maxG) continue;
                for (int a : causeIx.byTarget[static_cast<size_t>(g)]) {
                    Obj const& act = w.objs[static_cast<size_t>(a)];
                    if (act.id == 1595 || act.id == ObjId::ToggleOrb) return act.x;
                }
            }
            return std::numeric_limits<float>::quiet_NaN();
        };
        for (auto const& o : w.objs) {
            if ((o.type == Collectible || o.type == UserCoin) && o.tf(Obj::TF_PickupItem) && w.trigOf(o).itemID > 0)
                playerSources[w.trigOf(o).itemID].push_back(o.x);
            else if (o.id == ObjId::PickupTrigger && o.spawnTriggered && w.trigOf(o).itemID > 0) {
                float const x = spawnedByPlayer(o);
                if (!std::isnan(x)) playerSources[w.trigOf(o).itemID].push_back(x);
            }
        }
        auto firstEffectX = [&](int group, float fromX) {
            float best = std::numeric_limits<float>::infinity();
            std::vector<char> seen(static_cast<size_t>(maxG), 0);
            std::vector<int> todo{group};
            for (int depth = 0; depth < 6 && !todo.empty(); ++depth) {
                std::vector<int> next;
                for (int g : todo) {
                    if (g <= 0 || g >= maxG || seen[static_cast<size_t>(g)]) continue;
                    seen[static_cast<size_t>(g)] = 1;
                    for (int i : w.allOfGroup(g)) {
                        Obj const& m = w.objs[static_cast<size_t>(i)];
                        if (m.cls == 1) {
                            if (m.id == ObjId::SpawnTrigger || m.id == ObjId::ToggleTrigger ||
                                m.id == ObjId::MoveTrigger)
                                next.push_back(w.trigOf(m).targetGroup);
                            continue;
                        }
                        if ((m.type == Solid || m.type == Hazard) && m.x > fromX) best = std::min(best, m.x);
                    }
                }
                todo = std::move(next);
            }
            return best;
        };
        auto addZone = [&](float x0, float x1, bool choice) {
            for (auto& z : decisionZones)
                if (x0 <= z.x1 && x1 >= z.x0) {
                    z.x0 = std::min(z.x0, x0);
                    z.x1 = std::max(z.x1, x1);
                    z.choice = z.choice || choice;
                    return;
                }
            if (decisionZones.size() < 32) decisionZones.push_back(DecisionZone{x0, x1, -1, false, choice});
        };
        auto turnsControlsOff = [&](int group) {
            std::vector<char> seen(static_cast<size_t>(maxG), 0);
            std::vector<int> todo{group};
            for (int depth = 0; depth < 3 && !todo.empty(); ++depth) {
                std::vector<int> next;
                for (int g : todo) {
                    if (g <= 0 || g >= maxG || seen[static_cast<size_t>(g)]) continue;
                    seen[static_cast<size_t>(g)] = 1;
                    for (int i : w.allOfGroup(g)) {
                        Obj const& m = w.objs[static_cast<size_t>(i)];
                        if (m.cls != 1) continue;
                        if (m.id == ObjId::OptionsTrigger && w.trigOf(m).optValues >= 0 && (w.trigOf(m).optFlags & 2) && (w.trigOf(m).optValues & 2))
                            return true;
                        if (causeSpawns(w, m)) next.push_back(w.trigOf(m).targetGroup);
                    }
                }
                todo = std::move(next);
            }
            return false;
        };
        for (auto const& o : w.objs)
            if ((o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && w.trigOf(o).targetGroup > 0 && causeSpawns(w, o) &&
                turnsControlsOff(w.trigOf(o).targetGroup))
                addZone(o.x - kChoiceZoneBefore, o.x + 300.f, true);
        for (auto const& c : w.objs) {
            if (playerSources.empty()) break;
            if (c.cls != 1 || c.spawnTriggered || c.touchTriggered) continue;
            bool const counter = c.id == ObjId::CountTrigger || c.id == ObjId::InstantCountTrigger;
            if (!counter && c.id != ObjId::ItemCompareTrigger) continue;
            float x0 = std::numeric_limits<float>::infinity();
            for (int item : {w.trigOf(c).itemID, c.id == ObjId::ItemCompareTrigger ? w.trigOf(c).itemID2 : 0}) {
                auto it = playerSources.find(item);
                if (it == playerSources.end()) continue;
                for (float x : it->second)
                    if (x < c.x + 600.f && x > c.x - 6000.f) x0 = std::min(x0, x);
            }
            if (!std::isfinite(x0)) continue;
            float x1 = firstEffectX(w.trigOf(c).targetGroup, c.x);
            if (c.id == ObjId::ItemCompareTrigger) x1 = std::min(x1, firstEffectX(w.trigOf(c).centerGroup, c.x));
            if (!std::isfinite(x1) || x1 - x0 > 15000.f || x1 - x0 < 1000.f) continue;
            addZone(x0 - 300.f, x1 + 300.f, false);
        }
        if (debugOptions().check)
            for (auto const& z : decisionZones)
                std::fprintf(stderr,
                            "[decision] x %.0f .. %.0f : %s ; the plan only goes past x %.0f once the search has lived "
                            "past x %.0f%s\n",
                            z.x0, z.x1, z.choice ? "a toggle orb here turns the controls off" : "the inputs here decide what happens there",
                            z.x0, z.x1, z.choice ? " with the controls on" : "");
    }

    // updates the settled state of the decision zones: a zone is settled once the search has lived past its end
    auto SearchRun::updateDecisionZones() -> void {
        for (auto& z : decisionZones) {
            if (lastLiveX < z.x0) {
                z.settled = false;
                z.crossTick = -1;
            } else if (lastLiveX >= z.x1 && (!z.choice || (!live.empty() && live[0]->g && !live[0]->g->p1.controlsDisabled))) {
                if (z.crossTick < 0) z.crossTick = tick;
                if (tick - z.crossTick >= decisionSettle) z.settled = true;
            } else if (!z.settled)
                z.crossTick = -1;
        }
    }

    // how much of the prefix can be played: it stops before the first unsettled zone it would enter
    auto SearchRun::decisionCut(Game g, std::vector<uint8_t> const& prefix) const -> size_t {
        if (decisionZones.empty()) return prefix.size();
        for (size_t i = 0; i < prefix.size(); ++i) {
            float const before = g.p1.x;
            stepTick(g, prefix[i]);
            for (auto const& z : decisionZones)
                if (!z.settled && before < z.x0 && g.p1.x >= z.x0) return i;
        }
        return prefix.size();
    }


    // the rest of the state: checkpoints, beam ladder, kill and revisit tables, worker pool and buffers
    auto SearchRun::initState() -> void {
        hard.push_back(Checkpoint{start, start.tick, 0});
        missRects.clear();
        lastLiveX = 0.f;
        rootTick = start.tick;
        beam = opt.beamWidth;
        widenedAtTick = -1;
        gapNow = basePressGap;
        currentRung = 0;
        completedSettleStart = -1;
        completedBestDebt = (1 << 30);
        ladder = scaledLadder.data();
        ladderRoot = -1;
        capLiftedAt = -2;
        lastReducedTick = std::numeric_limits<int>::min() / 2;
        noReduceUntil = std::numeric_limits<int>::min() / 2;
        dbgHoldTrack = debugOptions().check >= 3;
        lastFlyKillTick = std::numeric_limits<int>::min() / 2;
        lastFlyKillX = 0.f;
        lastEscKillTick = std::numeric_limits<int>::min() / 2;
        lastEscKillX = 0.f;
        lastAwayKillTick = std::numeric_limits<int>::min() / 2;
        lastAwayKillX = -1e30f;
        lastRevisitKillTick = std::numeric_limits<int>::min() / 2;
        lastRevisitX = 0.f;
        revisitOn = opt.revisitKill && !(start.world && start.world->platformer);
        if (revisitOn)
            for (auto const& v : opt.priorPath) visitAddXY(v[0], v[1], static_cast<int>(v[2]));
        deadLearns = 0;
        peakLayerSinceRestart = 0;
        popBeforeTick = std::numeric_limits<int>::max();
        trapSoftFrom = -1;
        qY = opt.quantY;
        qV = opt.quantV;
        spotX = -1e30f;
        holdX = -1e30f;
        spotTick = -1;
        zoneX0 = 1e30f;
        zoneX1 = -1e30f;
        zoneSet = Passed{0.f, 0, 0.f, 0.f, 0};
        int autoThreads = static_cast<int>(std::thread::hardware_concurrency());
#if defined(__linux__)
        {
            cpu_set_t cpuset;
            CPU_ZERO(&cpuset);
            if (sched_getaffinity(0, sizeof(cpuset), &cpuset) == 0) {
                int const avail = CPU_COUNT(&cpuset);
                if (avail > 0 && (autoThreads <= 0 || avail < autoThreads)) autoThreads = avail;
            }
        }
#endif
        nThreads = opt.threads > 0 ? opt.threads : std::max(1, autoThreads);
        g_spillEnabled.store(nThreads > 1, std::memory_order_relaxed);
        useThreads = nThreads;
        tune = WorkerTune{};
        for (int choice : opt.threadChoices)
            if (choice >= 1 && choice <= nThreads) tune.choices.push_back(choice);
        std::sort(tune.choices.begin(), tune.choices.end());
        tune.choices.erase(std::unique(tune.choices.begin(), tune.choices.end()), tune.choices.end());
        if (tune.choices.size() < 2) tune.choices.clear();
        tune.wall.assign(tune.choices.size(), 0.0);
        tune.nodes.assign(tune.choices.size(), 0);
        tune.layers.assign(tune.choices.size(), 0);
        tune.best = tune.choices.empty() ? 0 : static_cast<int>(tune.choices.size()) - 1;
        res.stats.threadsUsed = tune.choices.empty() ? nThreads : tune.choices[static_cast<size_t>(tune.best)];
        killersOf.resize(static_cast<size_t>(nThreads));
        awayKillsOf.resize(static_cast<size_t>(nThreads));
        stuckKillsOf.resize(static_cast<size_t>(nThreads));
        escapeKillsOf.resize(static_cast<size_t>(nThreads));
        revisitKillsOf.resize(static_cast<size_t>(nThreads));
        loopStartsOf.resize(static_cast<size_t>(nThreads));
        loopZonesOf.resize(static_cast<size_t>(nThreads));
        trigMemoNewEpoch();
        pool.emplace(nThreads, opt.threadInit);
        curBuckets = std::vector<std::vector<Node>>(static_cast<size_t>(nThreads));
        nextBuckets = std::vector<std::vector<Node>>(static_cast<size_t>(nThreads));
        arenas = std::vector<Arena>(static_cast<size_t>(nThreads));
        for (auto& a : arenas) {
            a.incoming.resize(static_cast<size_t>(nThreads));
            a.deferred.resize(static_cast<size_t>(nThreads));
        }
        localSeen = std::vector<KeyTable<int>>(static_cast<size_t>(nThreads));
        shardLists.assign(static_cast<size_t>(nThreads), std::vector<std::vector<Node*>>(static_cast<size_t>(nThreads)));
        shardSeen = std::vector<KeyTable<Node*>>(static_cast<size_t>(nThreads));
        shardSort.assign(static_cast<size_t>(nThreads), {});
        missRectsOf.assign(static_cast<size_t>(nThreads), {});
        adaptWidenSeen = 0;
        scoutZones.clear();
        lastBeamEff = opt.beamWidth;
        passedNarrowX = -1e30f;
        retryBeamSaved = 0;
        monoPruneOn = true;
        monoOvershootDeadEnds = 0;
        runWideProbeNow = false;
        triedRetries.clear();
        triedRetriesSig = 0;
        noRolloutZones.clear();
        rolloutSpans.clear();
        nextRolloutTick = start.tick;
        lastRolloutSoftTick = std::numeric_limits<int>::min() / 2;
        calmTicks = 0;
        lastDeathTick = start.tick;
        lastDebtRiseTick = std::numeric_limits<int>::min() / 2;
        lastTotalDeaths = 0;
        lastTotalExpanded = 0;
        acceptedDebtClusters.clear();
        learnedDebtClusters.clear();
        jumpedCauses.clear();
        failedCausalSigs.clear();
        exhaustedSpots.clear();
        busy = std::vector<double>(static_cast<size_t>(nThreads), 0.0);
        nodesDone = std::vector<long>(static_cast<size_t>(nThreads), 0);
        nodeCostUs = 0.0;
        busyPrev = 0.0;
        nodesPrev = 0;
        localCtx = std::vector<TrigLocalCtx>(static_cast<size_t>(nThreads));
        part = std::vector<std::vector<size_t>>(static_cast<size_t>(nThreads));
        partCursor = std::vector<PaddedCursor>(static_cast<size_t>(nThreads));
        debtTickMark = -1;
    }

    // roots the search at the start state
    auto SearchRun::startFromLevel() -> void {
        restartFrom(start, start.tick, {});
        tick = start.tick;
        lastPublishCheck = tick;
        lastSoft = tick;
        noSoftBefore = -1;
        impasseRecord = -1;
        popStreak = 0;
        fromStart = false;
        earlierFromStart = 0;
        prevMinDebt = -1;
        prevMinSDebt = -1;
        lastPopRestartTick = std::numeric_limits<int>::max();
        lastLostSeen = -1;
        recordTick = tick;
        recordTime = startTime;
    }

    auto SearchRun::run() -> SearchResult {
        beginRun();
        buildCues();
        findItemGoals();
        findBackPortals();
        findDecisionZones();
        initState();
        startFromLevel();
        while (true) {
            if (checkCancelled() == Flow::Return) return std::move(finalResult);
            if (checkBudget() == Flow::Return) return std::move(finalResult);
            if (checkCompleted() == Flow::Return) {
                if ((opt.centerClicks || opt.humanClicks) && !opt.playedTicks && finalResult.success &&
                    !finalResult.inputs.empty() && !(cancel && cancel->load())) {
                    RobustOptions rOpt;
                    rOpt.apply = true;
                    rOpt.minPressGap = std::max(1, basePressGap);
                    rOpt.recoverySafe = true;
                    rOpt.recoveryHorizon = 84;
                    rOpt.recoveryBeam = 20;
                    rOpt.tps = tps;
                    rOpt.threads = nThreads;
                    rOpt.threadInit = opt.threadInit;
                    pool.reset();
                    RobustReport rep;
                    std::vector<uint8_t> centered = robustifyPlan(start, finalResult.inputs, rOpt, &rep, cancel);
                    finalResult.robustSegments = rep.segments;
                    finalResult.robustMoved = rep.moved;
                    finalResult.robustNarrow = rep.narrow;
                    finalResult.robustMinWindow = rep.minWindow;
                    finalResult.robustAvgWindow = rep.avgWindow;
                    finalResult.robustRecoveryUsed = rep.recoveryUsed;
                    finalResult.robustRecoveryCentered = rep.recoveryCentered;
                    finalResult.robustValidated = rep.validated;
                    if (rep.validated && rep.moved > 0 && !(cancel && cancel->load())) {
                        finalResult.inputs = std::move(centered);
                        finalResult.endTick = finalResult.startTick + static_cast<int>(finalResult.inputs.size());
                        int presses = 0;
                        uint8_t prevButtons = static_cast<uint8_t>((start.p1Btn ? 1 : 0) | (start.p2Btn ? 2 : 0));
                        for (uint8_t buttons : finalResult.inputs) {
                            if ((buttons & 1) && !(prevButtons & 1)) ++presses;
                            if ((buttons & 2) && !(prevButtons & 2)) ++presses;
                            prevButtons = buttons;
                        }
                        finalResult.presses = presses;
                    }
                }
                return std::move(finalResult);
            }
            if (tryCorridorRollout() == Flow::Continue) continue;
            prepareLayer();
            expandLayer();
            countKills();
            mergeChildren();
            sortChildren();
            if (checkDebtRise() == Flow::Continue) continue;
            liftMustTakes();
            if (Flow const flow = backOff(); flow != Flow::Next) {
                if (flow == Flow::Continue) continue;
                return std::move(finalResult);
            }
            narrowBack();
            chooseWidth();
            pruneLayer();
            traceTracked();
            advanceTick();
            predictMovingPortals();
            checkReplay();
            keepSoftPoint();
            publishPrefix();
            waitForPlayer();
        }
    }

    namespace {
        // tie order of one portfolio port; port 0 keeps the caller's salt, so a portfolio still contains the
        // historical search and its result is exactly what a one-thread run would have found
        uint64_t portSalt(uint64_t base, int port) {
            if (port == 0) return base;
            return KeyHash::splitmix(base + 0x9e3779b97f4a7c15ull * static_cast<uint64_t>(port));
        }

        // Several independent searches, one tie order each, all at once; the first one to finish wins.
        // The tie order decides which of the equally cheap states the beam keeps, and a hard level amplifies that
        // choice without bound: the same level costs two or three times the simulated ticks depending on it, while
        // going from one thread to four buys 1.2 times at best. So the cores go to independent draws instead: on the
        // levels that bifurcate the best of K cheap searches finishes well before one search would, and on the ones
        // that do not, the portfolio costs the single-thread rate.
        SearchResult searchPortfolio(Game const& start, SearchOptions const& opt, std::atomic<bool> const* cancel,
                                     std::function<void(int, int)> const& progress) {
            // a portfolio wants every core on an independent draw, so auto means all of them, not the usual half
            int const threads = opt.threads > 0 ? opt.threads
                                                : std::max(2, static_cast<int>(std::thread::hardware_concurrency()));
            int const ports = std::max(2, std::min({opt.portfolio, threads, 16}));
            int const perPort = std::max(1, threads / ports);
            std::atomic<bool> stopAll{false};
            std::mutex mx;
            std::condition_variable cv;
            std::vector<SearchResult> results(static_cast<size_t>(ports));
            std::vector<std::pair<int, int>> reached(static_cast<size_t>(ports), std::pair<int, int>{0, 0});
            int finished = 0;
            int winner = -1;
            std::vector<std::thread> workers;
            workers.reserve(static_cast<size_t>(ports));
            for (int port = 0; port < ports; ++port) {
                workers.emplace_back([&, port] {
                    if (opt.threadInit) opt.threadInit();
                    SearchOptions portOpt = opt;
                    portOpt.portfolio = 0;
                    portOpt.threads = perPort;
                    portOpt.tieSalt = portSalt(opt.tieSalt, port);
                    auto portProgress = [&, port](int tick, int layer) {
                        bool moved = false;
                        {
                            std::lock_guard<std::mutex> lock(mx);
                            auto& seen = reached[static_cast<size_t>(port)];
                            if (tick > seen.first) {
                                seen = {tick, layer};
                                moved = true;
                            }
                        }
                        if (moved) cv.notify_all();
                    };
                    SearchResult found = searchPath(start, portOpt, &stopAll, portProgress);
                    std::lock_guard<std::mutex> lock(mx);
                    bool const first = found.success && winner < 0;
                    if (first) winner = port;
                    results[static_cast<size_t>(port)] = std::move(found);
                    ++finished;
                    if (first) stopAll.store(true);
                    cv.notify_all();
                });
            }
            // with the ports running, this thread only follows them and reports the furthest one
            int lastTick = -1;
            while (true) {
                std::pair<int, int> best{0, 0};
                bool done = false;
                {
                    std::unique_lock<std::mutex> lock(mx);
                    cv.wait_for(lock, std::chrono::milliseconds(50), [&] { return finished >= ports || winner >= 0; });
                    if (cancel && cancel->load()) stopAll.store(true);
                    for (auto const& seen : reached)
                        if (seen.first > best.first) best = seen;
                    done = finished >= ports || winner >= 0;
                }
                if (progress && best.first > lastTick) {
                    lastTick = best.first;
                    progress(best.first, best.second);
                }
                if (done) break;
            }
            for (auto& worker : workers) worker.join();
            if (winner >= 0) return std::move(results[static_cast<size_t>(winner)]);
            // none finished: report the port that got the furthest, with what all of them cost together
            int furthest = 0;
            for (int port = 1; port < ports; ++port)
                if (reached[static_cast<size_t>(port)].first > reached[static_cast<size_t>(furthest)].first)
                    furthest = port;
            SearchResult out = std::move(results[static_cast<size_t>(furthest)]);
            SearchStats total;
            total.threadsUsed = ports * perPort;
            for (auto const& done : results) {
                SearchStats const& s = done.stats;
                total.ticksSimulated += s.ticksSimulated;
                total.maxLayer = std::max(total.maxLayer, s.maxLayer);
                total.widenings += s.widenings;
                total.softRestarts += s.softRestarts;
                total.hardPops += s.hardPops;
                total.seconds = std::max(total.seconds, s.seconds);
                total.expandSeconds += s.expandSeconds;
                total.mergeSeconds += s.mergeSeconds;
                total.pausedSeconds = std::max(total.pausedSeconds, s.pausedSeconds);
                total.awayKills += s.awayKills;
                total.revisitKills += s.revisitKills;
                total.stuckKills += s.stuckKills;
                total.escapeKills += s.escapeKills;
                total.debtRungs = std::max(total.debtRungs, s.debtRungs);
                total.adaptTicks += s.adaptTicks;
                total.adaptNarrow += s.adaptNarrow;
                total.debtAccepted += s.debtAccepted;
                total.debtTicks += s.debtTicks;
            }
            out.stats = total;
            out.success = false;
            if (!out.why.empty()) out.why += " (best of " + std::to_string(ports) + " search orders)";
            return out;
        }
    }

    SearchResult searchPath(Game const& start, SearchOptions const& opt, std::atomic<bool> const* cancel, std::function<void(int, int)> const& progress) {
        if (opt.portfolio > 1 && opt.horizonTicks <= 0) return searchPortfolio(start, opt, cancel, progress);
        if (opt.carryOver.valid) {
            Game carryStart = start;
            resetGameWithCarryOver(carryStart, opt.carryOver);
            SearchOptions cleanOpt = opt;
            cleanOpt.carryOver = CarryOverState{};
            SearchRun run(carryStart, cleanOpt, cancel, progress);
            return run.run();
        }
        SearchRun run(start, opt, cancel, progress);
        return run.run();
    }

    namespace {
        void sortUnique(std::vector<int>& v) {
            std::sort(v.begin(), v.end());
            v.erase(std::unique(v.begin(), v.end()), v.end());
        }

        bool containsInt(std::vector<int> const& v, int x) {
            return std::binary_search(v.begin(), v.end(), x);
        }

        void addClamped(std::vector<int>& v, int id) {
            if (id < 0 || id > 9999) return;
            v.push_back(id);
        }

        bool isTargetOnDeathUid(DeathGimmickInfo const& info, int uid) {
            return std::find(info.onDeathUids.begin(), info.onDeathUids.end(), uid) != info.onDeathUids.end() ||
                   std::find(info.directPersistUids.begin(), info.directPersistUids.end(), uid) !=
                           info.directPersistUids.end();
        }

        int valueInItems(std::vector<std::pair<int, int>> const& items, int id) {
            for (auto const& e : items)
                if (e.first == id) return e.second;
            return 0;
        }

        PersistTimerState const* findInTimers(std::vector<PersistTimerState> const& timers, int id) {
            for (auto const& t : timers)
                if (t.id == id) return &t;
            return nullptr;
        }

        bool writesAnyGated(DeathGimmickInfo const& info, CarryOverState const& initial, CarryOverState const& next) {
            for (int id : info.gatedItems) {
                if (valueInItems(initial.items, id) != valueInItems(next.items, id)) return true;
            }
            for (int id : info.gatedTimers) {
                auto const* a = findInTimers(initial.timers, id);
                auto const* b = findInTimers(next.timers, id);
                if (static_cast<bool>(a) != static_cast<bool>(b) || (a && b && !(*a == *b))) return true;
            }
            return false;
        }

        int countExtraPersistChanges(DeathGimmickInfo const& info, CarryOverState const& initial,
                                     CarryOverState const& next) {
            int extra = 0;
            for (auto const& e : next.items) {
                if (containsInt(info.gatedItems, e.first)) continue;
                if (valueInItems(initial.items, e.first) != e.second) ++extra;
            }
            for (auto const& e : initial.items) {
                if (containsInt(info.gatedItems, e.first)) continue;
                if (valueInItems(next.items, e.first) != e.second && e.second != 0) {
                    bool present = false;
                    for (auto const& n : next.items)
                        if (n.first == e.first) {
                            present = true;
                            break;
                        }
                    if (!present) ++extra;
                }
            }
            for (auto const& t : next.timers) {
                if (containsInt(info.gatedTimers, t.id)) continue;
                auto const* a = findInTimers(initial.timers, t.id);
                if (!a || !(*a == t)) ++extra;
            }
            for (auto const& t : initial.timers) {
                if (containsInt(info.gatedTimers, t.id)) continue;
                if (!findInTimers(next.timers, t.id)) ++extra;
            }
            return extra;
        }

        uint64_t setupStateKey(Game const& g, int btn, float quantY, float quantV) {
            uint64_t h = 0x9e3779b97f4a7c15ull;
            auto mix = [&](uint64_t v) {
                v += 0x9e3779b97f4a7c15ull;
                v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9ull;
                v = (v ^ (v >> 27)) * 0x94d049bb133111ebull;
                h ^= v ^ (v >> 31);
                h *= 0x100000001b3ull;
            };
            float const qy = quantY > 0.f ? quantY : 4.f;
            float const qv = quantV > 0.f ? quantV : 1.f;
            mix(static_cast<uint64_t>(std::llround(g.p1.y / qy)));
            mix(static_cast<uint64_t>(std::llround(g.p1.yVelocity / qv)));
            uint64_t flags = static_cast<uint64_t>(btn & 3);
            if (g.p1.isUpsideDown) flags |= 1u << 2;
            if (g.p1.isOnGround) flags |= 1u << 3;
            if (g.p1.isShip) flags |= 1u << 4;
            if (g.p1.isBall) flags |= 1u << 5;
            if (g.p1.isBird) flags |= 1u << 6;
            if (g.p1.isDart) flags |= 1u << 7;
            if (g.p1.isRobot) flags |= 1u << 8;
            if (g.p1.isSpider) flags |= 1u << 9;
            if (g.p1.isSwing) flags |= 1u << 10;
            if (g.p1.isGoingLeft) flags |= 1u << 11;
            if (g.p1.isDashing) flags |= 1u << 12;
            if (g.isDualMode) flags |= 1u << 13;
            mix(flags);
            if (g.isDualMode) {
                mix(static_cast<uint64_t>(std::llround(g.p2.y / qy)));
                mix(static_cast<uint64_t>(std::llround(g.p2.yVelocity / qv)));
            }
            if (g.trig.on && g.trig.h) {
                mix(trigHeavyHash(g.trig.r()));
                if (g.trig.d) mix(trigDynHash(*g.trig.d));
            }
            return h;
        }
    }

    // inspects OnDeath (1812), ItemPersist (3641), touch-triggered persistent-item chains, and downstream group/item references
    DeathGimmickInfo detectDeathGimmick(World const& w) {
        DeathGimmickInfo info;
        std::vector<int> groupQueue;
        std::vector<int> visitedStamp(static_cast<size_t>(std::max(1, w.maxGroup + 1)), 0);
        int curStamp = 0;
        auto resetWalk = [&]() {
            groupQueue.clear();
            ++curStamp;
            if (curStamp == std::numeric_limits<int>::max()) {
                std::fill(visitedStamp.begin(), visitedStamp.end(), 0);
                curStamp = 1;
            }
        };
        auto enqueueGroup = [&](int gr) {
            if (gr <= 0 || gr >= static_cast<int>(visitedStamp.size())) return;
            if (visitedStamp[static_cast<size_t>(gr)] == curStamp) return;
            visitedStamp[static_cast<size_t>(gr)] = curStamp;
            groupQueue.push_back(gr);
        };
        auto inspectTrig = [&](Obj const& o, std::vector<int>& outItems, std::vector<int>& outTimers, bool allowEnqueue) {
            ObjTrig const& ot = w.trigOf(o);
            if (o.id == 1817) {
                addClamped(outItems, ot.itemID);
            } else if (o.id == 3619 && o.ext >= 0) {
                int const targetMode = static_cast<int>(w.prop(o, 478, 1.0));
                if (targetMode <= 1)
                    addClamped(outItems, ot.targetGroup);
                else if (targetMode == 2)
                    addClamped(outTimers, ot.targetGroup);
            } else if (o.id == ObjId::TimeTrigger && o.ext >= 0) {
                addClamped(outTimers, ot.itemID);
                if (allowEnqueue) enqueueGroup(ot.targetGroup);
            } else if (o.id == 1268 || o.id == 3604 || o.id == 3609 || o.id == ObjId::TimeEventTrigger ||
                       o.id == 3640) {
                if (allowEnqueue) enqueueGroup(ot.targetGroup);
            } else if ((o.id == 1049 || o.id == 1611 || o.id == 1811 || o.id == 1815) &&
                       o.tf(Obj::TF_ActivateGroup)) {
                if (allowEnqueue) enqueueGroup(ot.targetGroup);
            } else if (o.id == 3620) {
                if (allowEnqueue) {
                    enqueueGroup(ot.targetGroup);
                    enqueueGroup(ot.centerGroup);
                }
            } else if (o.id == 3607 && o.ext >= 0 && allowEnqueue) {
                if (auto const* ext = w.extOf(o)) {
                    if (std::vector<double> const* list = ext->list(435)) {
                        for (size_t k = 0; k + 1 < list->size(); k += 2)
                            enqueueGroup(static_cast<int>((*list)[k]));
                    }
                }
            }
        };
        auto walkQueued = [&](std::vector<int>& outItems, std::vector<int>& outTimers) {
            for (size_t qi = 0; qi < groupQueue.size(); ++qi) {
                int const gr = groupQueue[qi];
                for (int idx : w.allOfGroup(gr)) {
                    Obj const& o = w.objs[static_cast<size_t>(idx)];
                    if (o.cls != 1) continue;
                    inspectTrig(o, outItems, outTimers, true);
                }
            }
        };

        for (auto const& e : w.persistentItems) addClamped(info.persistItemIds, e.first);
        for (auto const& e : w.persistentTimers) addClamped(info.persistTimerIds, e.first);
        for (auto const& ts : w.carryTimers) addClamped(info.persistTimerIds, ts.id);

        resetWalk();
        for (auto const& o : w.objs) {
            if (o.cls != 1) continue;
            if (o.id == 1812) {
                info.onDeathUids.push_back(o.uid);
                if (o.tf(Obj::TF_ActivateGroup)) enqueueGroup(w.trigOf(o).targetGroup);
            } else if (o.id == ObjId::PersistentItemTrigger && o.ext >= 0) {
                if (w.prop(o, 491, 0.0) != 0.0) {
                    int const id = w.trigOf(o).itemID;
                    if (w.prop(o, 494, 0.0) != 0.0)
                        addClamped(info.persistTimerIds, id);
                    else
                        addClamped(info.persistItemIds, id);
                }
            }
        }
        sortUnique(info.onDeathUids);
        sortUnique(info.persistItemIds);
        sortUnique(info.persistTimerIds);

        std::vector<int> onDeathItems;
        std::vector<int> onDeathTimers;
        walkQueued(onDeathItems, onDeathTimers);
        sortUnique(onDeathItems);
        sortUnique(onDeathTimers);

        for (int id : onDeathItems)
            if (containsInt(info.persistItemIds, id)) info.deathWrittenItems.push_back(id);
        for (int id : onDeathTimers)
            if (containsInt(info.persistTimerIds, id)) info.deathWrittenTimers.push_back(id);
        bool const hasOnDeathChain = !info.deathWrittenItems.empty() || !info.deathWrittenTimers.empty();

        // Also detect direct touch-triggered persistent-item writer chains (e.g., 1268 touch -> 1817/3619 -> persistent item)
        // that feed downstream gates (1611/1811/3620), even when no 1812 OnDeath trigger is on that path.
        struct DirectWriter {
            int uid;
            std::vector<int> items;
            std::vector<int> timers;
        };
        std::vector<DirectWriter> directWriters;
        std::vector<int> allWrittenItems = info.deathWrittenItems;
        std::vector<int> allWrittenTimers = info.deathWrittenTimers;
        if (!info.persistItemIds.empty() || !info.persistTimerIds.empty()) {
            std::vector<int> tmpItems;
            std::vector<int> tmpTimers;
            for (auto const& o : w.objs) {
                if (o.cls != 1 || !o.touchTriggered || o.id == 1812) continue;
                switch (o.id) {
                case 1817:
                case 3619:
                case 1268:
                case 3604:
                case 3609:
                case 3640:
                case 1049:
                case 1611:
                case 1811:
                case 1815:
                case 3620:
                case 3607:
                case ObjId::TimeTrigger:
                case ObjId::TimeEventTrigger:
                    break;
                default:
                    continue;
                }
                resetWalk();
                tmpItems.clear();
                tmpTimers.clear();
                inspectTrig(o, tmpItems, tmpTimers, true);
                walkQueued(tmpItems, tmpTimers);
                sortUnique(tmpItems);
                sortUnique(tmpTimers);
                DirectWriter dw{o.uid, {}, {}};
                for (int id : tmpItems)
                    if (containsInt(info.persistItemIds, id)) dw.items.push_back(id);
                for (int id : tmpTimers)
                    if (containsInt(info.persistTimerIds, id)) dw.timers.push_back(id);
                if (!dw.items.empty() || !dw.timers.empty()) {
                    for (int id : dw.items) allWrittenItems.push_back(id);
                    for (int id : dw.timers) allWrittenTimers.push_back(id);
                    directWriters.push_back(std::move(dw));
                }
            }
            sortUnique(allWrittenItems);
            sortUnique(allWrittenTimers);
        }

        if (!allWrittenItems.empty() || !allWrittenTimers.empty()) {
            for (auto const& o : w.objs) {
                if (o.cls != 1) continue;
                ObjTrig const& ot = w.trigOf(o);
                if (o.id == 1611 || o.id == 1811) {
                    if (containsInt(allWrittenItems, ot.itemID)) info.gatedItems.push_back(ot.itemID);
                } else if (o.id == 3620 && o.ext >= 0) {
                    int const m1 = static_cast<int>(w.prop(o, 476, 1.0));
                    int const m2 = static_cast<int>(w.prop(o, 477, 0.0));
                    if (m1 <= 1 && containsInt(allWrittenItems, ot.itemID)) info.gatedItems.push_back(ot.itemID);
                    if (m1 == 2 && containsInt(allWrittenTimers, ot.itemID)) info.gatedTimers.push_back(ot.itemID);
                    if (m2 == 1 && containsInt(allWrittenItems, ot.itemID2)) info.gatedItems.push_back(ot.itemID2);
                    if (m2 == 2 && containsInt(allWrittenTimers, ot.itemID2)) info.gatedTimers.push_back(ot.itemID2);
                }
            }
            sortUnique(info.gatedItems);
            sortUnique(info.gatedTimers);
        }

        for (auto const& dw : directWriters) {
            bool writesGated = false;
            for (int id : dw.items)
                if (containsInt(info.gatedItems, id)) writesGated = true;
            for (int id : dw.timers)
                if (containsInt(info.gatedTimers, id)) writesGated = true;
            if (writesGated) {
                info.directPersistUids.push_back(dw.uid);
                for (int id : dw.items) info.deathWrittenItems.push_back(id);
                for (int id : dw.timers) info.deathWrittenTimers.push_back(id);
            }
        }
        sortUnique(info.directPersistUids);
        sortUnique(info.deathWrittenItems);
        sortUnique(info.deathWrittenTimers);

        info.hasOnDeath = !info.onDeathUids.empty();
        info.hasPersistent = !info.persistItemIds.empty() || !info.persistTimerIds.empty();
        info.hasGate = !info.gatedItems.empty() || !info.gatedTimers.empty();
        info.hasDeathPersistentChain = hasOnDeathChain || (!info.directPersistUids.empty() && info.hasGate);
        return info;
    }

    // bounded Phase 1 search collecting distinct post-death CarryOverStates that differ from the initial state
    std::vector<DeathSetupCandidate> findDeathSetupStates(
            Game const& start, DeathGimmickInfo const& info, SearchOptions const& opt,
            int maxCandidates, std::atomic<bool> const* cancel,
            std::function<void(int, int)> const& progress) {
        std::vector<DeathSetupCandidate> candidates;
        if (!start.world || maxCandidates <= 0) return candidates;
        auto const t0 = std::chrono::steady_clock::now();
        double const tps = (opt.tps == 240.0 && start.world->tps != 240.0) ? start.world->tps : (opt.tps > 0.0 ? opt.tps : 240.0);
        double const budget = opt.timeLimit > 0.0 ? std::min(10.0, opt.timeLimit) : 10.0;
        int const maxHorizon = opt.horizonTicks > 0 ? std::min(opt.horizonTicks, static_cast<int>(std::llround(tps * 25.0)))
                                                    : static_cast<int>(std::llround(tps * 25.0));
        CarryOverState const initialCarry = captureCarryOver(start, false);
        float const setupFineScale = (tps > 240.0) ? static_cast<float>(std::clamp(240.0 / tps, 0.05, 1.0)) : 1.f;
        std::vector<CarryOverState> rolledDirectGated;

        auto elapsedSec = [&]() {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        };

        // Returns true if applying a post-death carry-over state immediately violates level menu/LDM rules.
        auto violatesMenuAfterCarryOver = [&](CarryOverState const& co) {
            if (!start.world || (start.world->menus.empty() && start.world->ldmTouch.empty())) return false;
            Game probe = start;
            resetGameWithCarryOver(probe, co);
            return menuViolation(probe);
        };

        auto recordDeath = [&](std::vector<uint8_t> const& inputs, Game const& deadGame) {
            if (!deadGame.died || !deadGame.trig.on || !deadGame.trig.h) return;
            CarryOverState co = captureCarryOver(deadGame, true);
            if (co.sameValues(initialCarry)) return;
            if (violatesMenuAfterCarryOver(co)) return;
            for (auto const& existing : candidates) {
                if (existing.carryOver.sameValues(co)) return;
            }
            DeathSetupCandidate cand;
            cand.inputs = inputs;
            cand.carryOver = std::move(co);
            cand.deathTick = deadGame.tick;
            cand.killerUid = deadGame.killerUid;
            cand.writesGated = writesAnyGated(info, initialCarry, cand.carryOver);
            cand.extraPersistChanges = countExtraPersistChanges(info, initialCarry, cand.carryOver);
            candidates.push_back(std::move(cand));
        };

        // Quick constant-input probes (handles immediate-death and hold-to-hit-trigger setups fast).
        int const maxBtn = start.twoPlayerMode ? 4 : 2;
        int const probeTicks = std::min(maxHorizon, static_cast<int>(std::llround(tps * 8.0)));
        for (int b = 0; b < maxBtn && static_cast<int>(candidates.size()) < maxCandidates; ++b) {
            if (cancel && cancel->load()) break;
            Game probe = start;
            std::vector<uint8_t> inputs;
            inputs.reserve(static_cast<size_t>(probeTicks));
            for (int t = 0; t < probeTicks && !probe.died && !probe.completed; ++t) {
                stepTick(probe, static_cast<uint8_t>(b));
                inputs.push_back(static_cast<uint8_t>(b));
            }
            if (probe.died) recordDeath(inputs, probe);
        }

        // Gather target touch/x positions for OnDeath and direct persistent-writer triggers so the setup beam steers toward them.
        struct TargetTrig {
            float x = 0.f;
            float y = 0.f;
            bool touch = false;
        };
        std::vector<TargetTrig> targets;
        for (auto const& o : start.world->objs) {
            if (o.cls == 1 && isTargetOnDeathUid(info, o.uid)) {
                targets.push_back(TargetTrig{o.x, o.y, o.touchTriggered});
            }
        }

        struct SetupNode {
            int parent = -1;
            uint8_t btn = 0;
            uint8_t gap = 0;
            Game g;
            int score = 0;
        };
        std::vector<SetupNode> arena;
        arena.reserve(16384);
        arena.push_back(SetupNode{-1, 0, static_cast<uint8_t>(std::max(1, opt.minPressGap)), start, 0});
        std::vector<int> frontier{0};
        auto reconstruct = [&](int nodeIdx) {
            std::vector<uint8_t> out;
            for (int cur = nodeIdx; cur >= 0 && arena[static_cast<size_t>(cur)].parent >= 0;
                 cur = arena[static_cast<size_t>(cur)].parent) {
                out.push_back(arena[static_cast<size_t>(cur)].btn);
            }
            std::reverse(out.begin(), out.end());
            return out;
        };

        auto scoreState = [&](Game const& g) -> int {
            int s = 0;
            bool hasArmed = false;
            if (g.trig.on && g.trig.h) {
                for (auto const& d : g.trig.r().deaths) {
                    if (!d.stopped && !d.paused) {
                        hasArmed = true;
                        break;
                    }
                }
            }
            if (hasArmed) s += 100000;
            CarryOverState cur = captureCarryOver(g, false);
            if (!cur.sameValues(initialCarry)) s += 50000;
            if (writesAnyGated(info, initialCarry, cur)) s += 100000;
            float bestBonus = 0.f;
            for (auto const& tgt : targets) {
                if (tgt.x + 80.f < g.p1.x) continue;
                float const dx = std::max(0.f, tgt.x - g.p1.x);
                float const dy = tgt.touch ? std::fabs(tgt.y - g.p1.y) : 0.f;
                float const b = 20000.f - dx * 2.f - dy * 20.f;
                if (b > bestBonus) bestBonus = b;
            }
            s += static_cast<int>(bestBonus);
            s += static_cast<int>(std::min(g.p1.x, 20000.f) * 0.25f);
            return s;
        };

        int const beamW = std::clamp(opt.beamWidth, 64, 256);
        int const minGap = std::clamp(opt.minPressGap, 1, 4);
        bool haveGated = false;
        for (auto const& c : candidates) haveGated = haveGated || c.writesGated;
        double const softStopAfterGated = std::min(budget, 1.5);

        for (int t = 0; t < maxHorizon && !frontier.empty() && static_cast<int>(candidates.size()) < maxCandidates; ++t) {
            if (cancel && cancel->load()) break;
            double const el = elapsedSec();
            if (el >= budget || (haveGated && el >= softStopAfterGated)) break;
            if (progress && (t % 256 == 0)) progress(t, static_cast<int>(frontier.size()));

            std::vector<std::pair<uint64_t, int>> nextDedup;
            std::unordered_map<uint64_t, size_t> seenPos;
            seenPos.reserve(frontier.size() * 2 + 16);
            std::vector<int> nextFrontier;
            nextFrontier.reserve(static_cast<size_t>(beamW) * 2);

            for (int parentIdx : frontier) {
                SetupNode const parent = arena[static_cast<size_t>(parentIdx)];
                for (int b = 0; b < maxBtn; ++b) {
                    if (b != parent.btn && parent.gap < minGap) continue;
                    Game child = parent.g;
                    stepTick(child, static_cast<uint8_t>(b));
                    if (child.died) {
                        std::vector<uint8_t> inp = reconstruct(parentIdx);
                        inp.push_back(static_cast<uint8_t>(b));
                        size_t const prevSize = candidates.size();
                        recordDeath(inp, child);
                        if (candidates.size() > prevSize && candidates.back().writesGated) haveGated = true;
                        continue;
                    }
                    if (child.completed) continue;
                    if (!info.directPersistUids.empty() && static_cast<int>(candidates.size()) < maxCandidates) {
                        CarryOverState const liveCo = captureCarryOver(child, false);
                        if (writesAnyGated(info, initialCarry, liveCo)) {
                            bool seenLive = false;
                            for (auto const& prev : rolledDirectGated)
                                if (prev.sameValues(liveCo)) {
                                    seenLive = true;
                                    break;
                                }
                            if (!seenLive) {
                                rolledDirectGated.push_back(liveCo);
                                int const rollTicks = std::min(maxHorizon - child.tick, static_cast<int>(std::llround(tps * 8.0)));
                                for (int rb = 0; rb < maxBtn && static_cast<int>(candidates.size()) < maxCandidates; ++rb) {
                                    Game roll = child;
                                    std::vector<uint8_t> inp = reconstruct(parentIdx);
                                    inp.push_back(static_cast<uint8_t>(b));
                                    for (int rt = 0; rt < rollTicks && !roll.died && !roll.completed; ++rt) {
                                        stepTick(roll, static_cast<uint8_t>(rb));
                                        inp.push_back(static_cast<uint8_t>(rb));
                                    }
                                    if (roll.died) {
                                        size_t const prevSize = candidates.size();
                                        recordDeath(inp, roll);
                                        if (candidates.size() > prevSize && candidates.back().writesGated)
                                            haveGated = true;
                                    }
                                }
                            }
                        }
                    }
                    uint64_t const key =
                            setupStateKey(child, b, opt.quantY * 2.f * setupFineScale, opt.quantV * 2.f * setupFineScale);
                    int const sc = scoreState(child);
                    if (auto it = seenPos.find(key); it != seenPos.end()) {
                        if (sc > nextDedup[it->second].second) {
                            int const slot = static_cast<int>(it->second);
                            nextDedup[it->second].second = sc;
                            arena[static_cast<size_t>(nextFrontier[static_cast<size_t>(slot)])] =
                                    SetupNode{parentIdx, static_cast<uint8_t>(b),
                                              static_cast<uint8_t>(b == parent.btn ? std::min<int>(255, parent.gap + 1) : 1),
                                              std::move(child), sc};
                        }
                        continue;
                    }
                    int const idx = static_cast<int>(arena.size());
                    arena.push_back(SetupNode{parentIdx, static_cast<uint8_t>(b),
                                              static_cast<uint8_t>(b == parent.btn ? std::min<int>(255, parent.gap + 1) : 1),
                                              std::move(child), sc});
                    seenPos.emplace(key, nextFrontier.size());
                    nextDedup.emplace_back(key, sc);
                    nextFrontier.push_back(idx);
                }
            }
            if (static_cast<int>(nextFrontier.size()) > beamW) {
                std::partial_sort(nextFrontier.begin(), nextFrontier.begin() + beamW, nextFrontier.end(),
                                  [&](int a, int b) {
                                      return arena[static_cast<size_t>(a)].score > arena[static_cast<size_t>(b)].score;
                                  });
                nextFrontier.resize(static_cast<size_t>(beamW));
            }
            frontier = std::move(nextFrontier);
        }

        std::sort(candidates.begin(), candidates.end(), [](DeathSetupCandidate const& a, DeathSetupCandidate const& b) {
            if (a.writesGated != b.writesGated) return a.writesGated;
            if (a.extraPersistChanges != b.extraPersistChanges) return a.extraPersistChanges < b.extraPersistChanges;
            return a.deathTick < b.deathTick;
        });
        return candidates;
    }

    // runs direct Attempt 1 solve; on failure with a death-persistent gimmick chain, searches Phase 1 setup death(s) and solves Phase 2
    SearchResult solveWithDeathGimmick(
            Game const& start, SearchOptions const& opt,
            std::atomic<bool> const* cancel,
            std::function<void(int, int)> const& progress) {
        if (opt.carryOver.valid || !opt.twoPhaseDeath || !start.world) {
            return searchPath(start, opt, cancel, progress);
        }
        DeathGimmickInfo const info = detectDeathGimmick(*start.world);
        if (!info.hasDeathPersistentChain) {
            return searchPath(start, opt, cancel, progress);
        }

        auto const t0 = std::chrono::steady_clock::now();
        auto elapsedSec = [&]() {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        };

        SearchOptions a1Opt = opt;
        if (opt.timeLimit > 0.0) a1Opt.timeLimit = std::max(1.0, opt.timeLimit * 0.65);
        SearchResult direct = searchPath(start, a1Opt, cancel, progress);
        if (direct.success || (cancel && cancel->load())) return direct;

        CarryOverState const initialCarry = captureCarryOver(start, false);
        std::vector<DeathSetupCandidate> candidates;
        auto violatesMenu = [&](CarryOverState const& co) {
            if (!start.world || (start.world->menus.empty() && start.world->ldmTouch.empty())) return false;
            Game probe = start;
            resetGameWithCarryOver(probe, co);
            return menuViolation(probe);
        };
        auto addCandidate = [&](std::vector<uint8_t> const& inp, Game const& deadGame) {
            if (!deadGame.died || !deadGame.trig.on || !deadGame.trig.h) return;
            CarryOverState co = captureCarryOver(deadGame, true);
            if (co.sameValues(initialCarry)) return;
            if (violatesMenu(co)) return;
            for (auto const& existing : candidates)
                if (existing.carryOver.sameValues(co)) return;
            DeathSetupCandidate cand;
            cand.inputs = inp;
            cand.carryOver = std::move(co);
            cand.deathTick = deadGame.tick;
            cand.killerUid = deadGame.killerUid;
            cand.writesGated = writesAnyGated(info, initialCarry, cand.carryOver);
            cand.extraPersistChanges = countExtraPersistChanges(info, initialCarry, cand.carryOver);
            candidates.push_back(std::move(cand));
        };

        // First harvest direct.inputs itself (with brief constant-input rollouts to death) — free when Attempt 1
        // already passed a direct persistent-item writer trigger before stalling or dying.
        if (!direct.inputs.empty()) {
            Game dg = start;
            for (uint8_t b : direct.inputs) {
                stepTick(dg, b);
                if (dg.died || dg.completed) break;
            }
            if (dg.died) {
                addCandidate(direct.inputs, dg);
            } else if (!dg.completed) {
                double const tps = (opt.tps == 240.0 && start.world->tps != 240.0) ? start.world->tps
                                                                                    : (opt.tps > 0.0 ? opt.tps : 240.0);
                int const maxBtn = start.twoPlayerMode ? 4 : 2;
                int const rollTicks = static_cast<int>(std::llround(tps * 8.0));
                for (int b = 0; b < maxBtn; ++b) {
                    Game roll = dg;
                    std::vector<uint8_t> inp = direct.inputs;
                    for (int rt = 0; rt < rollTicks && !roll.died && !roll.completed; ++rt) {
                        stepTick(roll, static_cast<uint8_t>(b));
                        inp.push_back(static_cast<uint8_t>(b));
                    }
                    if (roll.died) addCandidate(inp, roll);
                }
            }
        }

        bool haveHarvestedGated = false;
        for (auto const& c : candidates) haveHarvestedGated = haveHarvestedGated || c.writesGated;
        if (!haveHarvestedGated) {
            double const remAfterA1 = opt.timeLimit > 0.0 ? std::max(1.0, opt.timeLimit - elapsedSec()) : 30.0;
            SearchOptions p1Opt = opt;
            p1Opt.timeLimit = std::min(10.0, remAfterA1 * 0.30);
            auto found = findDeathSetupStates(start, info, p1Opt, 4, cancel, progress);
            for (auto& c : found) {
                bool dup = false;
                for (auto const& existing : candidates)
                    if (existing.carryOver.sameValues(c.carryOver)) {
                        dup = true;
                        break;
                    }
                if (!dup) candidates.push_back(std::move(c));
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](DeathSetupCandidate const& a, DeathSetupCandidate const& b) {
            if (a.writesGated != b.writesGated) return a.writesGated;
            if (a.extraPersistChanges != b.extraPersistChanges) return a.extraPersistChanges < b.extraPersistChanges;
            return a.deathTick < b.deathTick;
        });
        if (candidates.size() > 4) candidates.resize(4);
        if (candidates.empty()) {
            direct.why += " (death-gimmick: no changed carry-over death found)";
            direct.stats.seconds = elapsedSec();
            return direct;
        }
        long totalTicks = direct.stats.ticksSimulated;
        size_t bestP2Ticks = 0;
        int tried = 0;
        for (size_t ci = 0; ci < candidates.size(); ++ci) {
            if (cancel && cancel->load()) break;
            auto const& cand = candidates[ci];
            Game verify = start;
            for (uint8_t b : cand.inputs) {
                stepTick(verify, b);
                if (verify.died || verify.completed) break;
            }
            if (!verify.died) continue;
            CarryOverState const verified = captureCarryOver(verify, true);
            if (verified.sameValues(initialCarry)) continue;
            if (violatesMenu(verified)) continue;
            ++tried;

            double const remNow = opt.timeLimit > 0.0 ? std::max(1.0, opt.timeLimit - elapsedSec()) : 30.0;
            size_t const left = candidates.size() - ci;
            SearchOptions p2Opt = opt;
            p2Opt.carryOver = verified;
            p2Opt.twoPhaseDeath = false;
            if (opt.timeLimit > 0.0) p2Opt.timeLimit = std::max(1.0, remNow / static_cast<double>(left));
            SearchResult p2 = searchPath(start, p2Opt, cancel, progress);
            totalTicks += p2.stats.ticksSimulated;
            if (p2.inputs.size() > bestP2Ticks) bestP2Ticks = p2.inputs.size();
            if (p2.success) {
                p2.hasSetup = true;
                p2.attempts = 2;
                p2.setupInputs = cand.inputs;
                p2.carryOver = verified;
                p2.stats.ticksSimulated = totalTicks;
                p2.stats.seconds = elapsedSec();
                return p2;
            }
        }
        direct.stats.ticksSimulated = totalTicks;
        direct.stats.seconds = elapsedSec();
        direct.why += " (death-gimmick: tried " + std::to_string(tried) + " setup state(s), best Phase 2 tick " +
                      std::to_string(bestP2Ticks) + ")";
        return direct;
    }

}
