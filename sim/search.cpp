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
        tieSalt = 0;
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
                if (o.cls == 1 && o.id == ObjId::EventTrigger) hasEventTrigger = true;
            }
            std::sort(choiceObjs.begin(), choiceObjs.end());
            std::sort(ringX.begin(), ringX.end());
            if (opt.emptyCost > 0) buildEmpty(*start.world, cues.empty);
            if (opt.extentCost > 0) buildExtent(*start.world, cues.extent, 105.f);

            if (opt.pruneVoid && !start.world->platformer) buildVoidHull(*start.world, cues.voidHull);
            if (opt.awayKill > 0 && !start.world->platformer && !start.world->twoPlayer)
                cues.presence.build(*start.world);
            if ((opt.escapeKill > 0 || opt.escapeCost > 0 || opt.speedSepGround) && !start.world->platformer &&
                !start.world->twoPlayer)
                cues.structure.build(*start.world);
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
        gapNow = opt.minPressGap;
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
        revisitOn = opt.revisitKill && !(start.world && (start.world->platformer || start.world->twoPlayer));
        if (revisitOn)
            for (auto const& v : opt.priorPath) visitAddXY(v[0], v[1], static_cast<int>(v[2]));
        deadLearns = 0;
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
                if (opt.centerClicks && !opt.playedTicks && finalResult.success && !finalResult.inputs.empty() &&
                    !(cancel && cancel->load())) {
                    RobustOptions rOpt;
                    rOpt.apply = true;
                    rOpt.minPressGap = std::max(1, opt.minPressGap);
                    RobustReport rep;
                    std::vector<uint8_t> centered = robustifyPlan(start, finalResult.inputs, rOpt, &rep, cancel);
                    if (rep.validated && rep.moved > 0 && !(cancel && cancel->load())) {
                        Game origCheck = start;
                        for (uint8_t act : finalResult.inputs) {
                            stepTick(origCheck, act);
                            if (origCheck.died || origCheck.completed) break;
                        }
                        Game check = start;
                        for (uint8_t act : centered) {
                            stepTick(check, act);
                            if (check.died || check.completed) break;
                        }
                        if (!check.died && check.completed == origCheck.completed) {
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
                }
                return std::move(finalResult);
            }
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

    SearchResult searchPath(Game const& start, SearchOptions const& opt, std::atomic<bool> const* cancel, std::function<void(int, int)> const& progress) {
        SearchRun run(start, opt, cancel, progress);
        return run.run();
    }

}
