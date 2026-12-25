// Back off when every state died: learns from the kills (zones, traps, counters, items, rings, portals) and
// restarts wider or from an earlier point.

#include "search_internal.hpp"

namespace ap::sim {
    // every state died: learns why (kills, traps, missed portals, items) and restarts wider or from an earlier point
    auto SearchRun::backOff() -> Flow {
        if (liveNext.empty()) {
            markNoRolloutNear(tick, lastLiveX);
            if (Flow const flow = learnDeadChoice(); flow != Flow::Next) return flow;
            allowKilledZones();
            checkDeadPortals();
            findLoopImpasse();
            findTrapImpasse();
            if (Flow const flow = learnSpeedAtDeadEnd(); flow != Flow::Next) return flow;
            if (Flow const flow = retryNominalBeam(); flow != Flow::Next) return flow;
            if (Flow const flow = restartBeforeTrap(); flow != Flow::Next) return flow;
            if (Flow const flow = learnCounterGoals(); flow != Flow::Next) return flow;
            if (Flow const flow = learnTouchAvoid(); flow != Flow::Next) return flow;
            if (Flow const flow = learnItemTargets(); flow != Flow::Next) return flow;
            {
                deadEndsHere = 0;
                for (auto& e : deadEndsAt)
                    if (std::abs(e.first - tick) <= scaleTicks(48)) deadEndsHere = ++e.second;
                if (deadEndsHere == 0) {
                    deadEndsAt.emplace_back(tick, 1);
                    deadEndsHere = 1;
                }
            }
            if (Flow const flow = learnOrbsOptional(); flow != Flow::Next) return flow;
            if (Flow const flow = learnTeleports(); flow != Flow::Next) return flow;
            if (Flow const flow = learnRingGoals(); flow != Flow::Next) return flow;
            noteFailedCausalSig();
            if (Flow const flow = jumpToUpstreamCause(); flow != Flow::Next) return flow;
            if (Flow const flow = checkExhaustedDeadEnd(); flow != Flow::Next) return flow;
            pickRung();
            learnPortalGoals();
            findLiveAnchor();
            retryFromLive();
            if (Flow const flow = widenAndRestart(); flow != Flow::Next) return flow;
            if (Flow const flow = restartTick(); flow != Flow::Next) return flow;
        }
        return Flow::Next;
    }

    // the layer died soon after some kills: lets the next try through the places of those kills
    auto SearchRun::allowKilledZones() -> void {
        ++res.stats.widenings;
        if (monoPruneOn && !monoGoals.empty() && lastBeamEff >= opt.beamWidth &&
            beam >= std::min(opt.maxBeamWidth, 800)) {
            bool const allWallPair = std::all_of(monoGoals.begin(), monoGoals.end(),
                                                 [](MonoGoal const& mg) { return mg.fromWallPair; });
            if (!allWallPair) {
                size_t nKills = 0;
                size_t nMono = 0;
                for (auto const& v : killersOf) {
                    nKills += v.size();
                    for (int u : v)
                        if (u == kMonoOvershootKiller) ++nMono;
                }
                if (nMono > 0 && nMono * 2 >= nKills && ++monoOvershootDeadEnds >= 2) {
                    monoPruneOn = false;
                    if (debugOptions().check)
                        std::fprintf(stderr, "[mono] tick %d (x~%.0f) : dead end after monotone overshoot kills ; pruning disabled\n",
                                     tick, lastLiveX);
                }
            }
        }
        if (backPortalsOn && !backPortals.empty()) {
            size_t nKills = 0;
            size_t nSeeded = 0;
            for (auto const& v : killersOf) {
                nKills += v.size();
                for (int u : v)
                    if (u == kSeedLoopKiller) ++nSeeded;
            }
            if (nSeeded > 0 && nSeeded * 5 >= nKills && ++backPortalDeadEnds >= 2) {
                backPortalsOn = false;
                if (debugOptions().check)
                    std::fprintf(stderr, "[loop] tick %d (x~%.0f) : dead end on the teleports that send the player back ; " "they are allowed again\n", tick, lastLiveX);
            }
        }
        if (revisitOn && tick - lastRevisitKillTick <= fourSeconds) {
            bool covered = false;
            for (auto const& z : revisitOk)
                if (lastRevisitX >= z.first && lastRevisitX <= z.second) {
                    covered = true;
                    break;
                }
            if (!covered) {
                revisitOk.emplace_back(lastRevisitX - 300.f, lastRevisitX + 300.f);
                if (debugOptions().check)
                    std::fprintf(
                            stderr,
                            "[back] tick %d (x~%.0f) : dead end after dropped returns ; arrival at x %.0f allowed\n",
                            tick, lastLiveX, lastRevisitX);
            }
        }
        if (tick - lastFlyKillTick <= scaleTicks(1440)) {
            bool covered = false;
            bool widened = false;
            for (auto& z : flyOkZones)
                if (lastFlyKillX >= z.first && lastFlyKillX <= z.second && lastLiveX <= z.second) {
                    if (z.second - z.first < 1500.f) {
                        z.first = std::min(z.first, lastFlyKillX - 3000.f);
                        z.second = std::max(z.second, std::max(lastFlyKillX, lastLiveX) + 600.f);
                        widened = true;
                    }
                    covered = true;
                    break;
                }
            if (widened && debugOptions().check)
                std::fprintf(stderr, "[fly] tick %d (x~%.0f) : dead end again, relaxed zone widened\n", tick, lastLiveX);
            if (!covered) {
                flyOkZones.emplace_back(lastFlyKillX - 600.f, std::max(lastFlyKillX, lastLiveX) + 300.f);
                if (debugOptions().check)
                    std::fprintf(stderr, "[fly] tick %d (x~%.0f) : dead end after \"two missed exits\" kills (x~%.0f) ; rule relaxed from x %.0f to %.0f\n", tick, lastLiveX, lastFlyKillX, flyOkZones.back().first, flyOkZones.back().second);
            }
        }
        if (tick - lastEscKillTick <= scaleTicks(480)) {
            bool covered = false;
            for (auto const& z : escOkZones)
                if (lastEscKillX >= z.first && lastEscKillX <= z.second && lastLiveX <= z.second) {
                    covered = true;
                    break;
                }
            if (!covered) {
                escOkZones.emplace_back(lastEscKillX - 3000.f, std::max(lastEscKillX, lastLiveX) + 600.f);
                if (debugOptions().check)
                    std::fprintf(stderr, "[structure] tick %d (x~%.0f) : dead end after \"structure exit\" kills (x~%.0f) ; rule relaxed from x %.0f to %.0f\n", tick, lastLiveX, lastEscKillX, escOkZones.back().first, escOkZones.back().second);
            }
        }
        if (tick - lastAwayKillTick <= scaleTicks(480) && cues.presence.ok()) {
            bool covered = false;
            bool extended = false;
            bool chained = false;
            float const killX = std::max(lastAwayKillX, lastLiveX);
            for (auto const& z : awayZones)
                if (lastLiveX > z.second && lastLiveX <= z.second + kAwayChainGap && killX + 150.f > z.second) {
                    covered = true;
                    chained = true;
                    if (debugOptions().check)
                        std::fprintf(stderr,
                                    "[off-level] tick %d (x~%.0f) : dead end again right after the relaxed zone "
                                    "ending at x %.0f ; not relaxed further\n",
                                    tick, lastLiveX, z.second);
                    break;
                }
            for (auto& z : awayZones) {
                if (covered) break;
                if (lastLiveX >= z.first && lastLiveX <= z.second) {
                    if (killX + 150.f > z.second) {
                        z.second = killX + 900.f;
                        extended = true;
                    }
                    covered = true;
                    break;
                }
            }
            if (covered && !extended && !chained) {
                size_t nDead = 0;
                size_t nAway = 0;
                for (auto const& v : killersOf)
                    for (int u : v) {
                        ++nDead;
                        if (u == kAwayKiller) ++nAway;
                    }
                bool freeAlready = false;
                for (auto const& z : awayFreeZones)
                    if (lastLiveX >= z.first && lastLiveX <= z.second) freeAlready = true;
                if (!freeAlready && nAway > 0 && nAway * 2 >= nDead) {
                    awayFreeZones.emplace_back(lastLiveX - 1500.f, killX + 3000.f);
                    if (debugOptions().check)
                        std::fprintf(stderr,
                                    "[off-level] tick %d (x~%.0f) : off-level kills again (%zu of %zu deaths) ; rule "
                                    "lifted from x %.0f to %.0f\n",
                                    tick, lastLiveX, nAway, nDead, lastLiveX - 1500.f, killX + 3000.f);
                }
            }
            if (!covered) {
                awayZones.emplace_back(lastLiveX - 1500.f, killX + 300.f);
                if (debugOptions().check)
                    std::fprintf(stderr,
                                "[off-level] tick %d (x~%.0f) : dead end after off-level kills ; delay x4 from x %.0f "
                                "to %.0f\n",
                                tick, lastLiveX, lastLiveX - 1500.f, killX + 300.f);
            } else if (extended && debugOptions().check)
                std::fprintf(stderr,
                            "[off-level] tick %d (x~%.0f) : dead end at the end of a relaxed zone ; zone extended to "
                            "x %.0f\n",
                            tick, lastLiveX, killX + 900.f);
        }
        if (debugOptions().check)
            std::fprintf(
                    stderr,
                    "[dead end] tick %d (x~%.0f) beam %d q %.2f soft %zu hard %zu streak %d (layer : %zu states%s)\n",
                    tick, lastLiveX, beam, qY, soft.size(), hard.size(), popStreak, live.size(),
                    live.empty()
                            ? ""
                            : (live[0]->g ? (live[0]->g->died ? ", live[0] dead" : "") : ", live[0] without state"));
        if (debugOptions().check) {
            std::map<int, int> hist;
            for (auto const& v : killersOf)
                for (int u : v) ++hist[u];
            std::vector<std::pair<int, int>> top(hist.begin(), hist.end());
            std::sort(top.begin(), top.end(), [](auto const& a, auto const& b) { return a.second > b.second; });
            std::fprintf(stderr, "    killers :");
            for (size_t i = 0; i < top.size() && i < 8; ++i) {
                int const u = top[i].first;
                int const idx = u > 0 ? start.world->indexOfUid(u) : -1;
                if (idx >= 0) {
                    Obj const& o = start.world->objs[static_cast<size_t>(idx)];
                    std::fprintf(stderr, " uid %d (id %d x %.0f y %.0f) x%d ;", u, o.id, o.x, o.y, top[i].second);
                } else
                    std::fprintf(stderr, " %d x%d ;", u, top[i].second);
            }
            std::fprintf(stderr, "\n");
        }
    }

    // remembers that a portal was refuted by a dead end, to avoid retrying it too soon
    auto SearchRun::noteDeadRefuted(float learnX) -> void {
        for (auto& e : deadRefutedAt)
            if (std::fabs(e.first - learnX) < 300.f) {
                ++e.second;
                return;
            }
        deadRefutedAt.emplace_back(learnX, 1);
    }

    // returns how many times a portal was refuted by a dead end near the given x
    auto SearchRun::deadRefutedNear(float x) const -> int {
        for (auto const& e : deadRefutedAt)
            if (std::fabs(e.first - x) < 300.f) return e.second;
        return 0;
    }

    // the layer died soon after some portals: learns those portals as dead ends and restarts from before them
    auto SearchRun::checkDeadPortals() -> void {
        if (deadPortals.empty()) return;
        size_t nDead = 0;
        size_t nDeadP = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++nDead;
                if (u == kDeadPortalKiller) ++nDeadP;
            }
        for (auto& portal : deadPortals) {
            if (portal.off) continue;
            bool const atPortal = portal.x >= lastLiveX - 600.f && portal.x <= lastLiveX + 120.f;
            bool const blocks = atPortal && nDeadP > 0 && nDeadP * 2 >= nDead;
            bool const earlier = lastLiveX < portal.learnX - 300.f && lastLiveX >= portal.x - 900.f && nDeadP > 0 &&
                                 nDeadP * 4 >= nDead;
            if (!blocks && !earlier) continue;
            portal.off = true;
            portal.refuted = true;
            portal.offAt = deadLearns;
            noteDeadRefuted(portal.learnX);
            if (debugOptions().check)
                std::fprintf(stderr,
                            "[maze] tick %d (x~%.0f) : learned portal uid %d (x %.0f) is needed (%zu of %zu deaths on "
                            "it, learned at x %.0f) ; given up\n",
                            tick, lastLiveX, portal.uid, portal.x, nDeadP, nDead, portal.learnX);
        }
    }

    // states sent back by a loop trigger: remembers the zones of those loops
    auto SearchRun::findLoopImpasse() -> void {
        loopImpasse = false;
        {
            int loopStart = std::numeric_limits<int>::max();
            for (auto const& v : loopStartsOf)
                for (int loopTick : v) loopStart = std::min(loopStart, loopTick);
            loopImpasse = loopStart != std::numeric_limits<int>::max();
            if (loopStart != std::numeric_limits<int>::max()) {
                for (auto const& v : loopZonesOf)
                    for (auto const& z : v) {
                        if (!(z.x1 - z.x0 > 300.f)) continue;
                        bool merged = false;
                        for (auto& zone : loopZones)
                            if (std::fabs(zone.y - z.y) <= 30.f && z.x0 <= zone.x1 && z.x1 >= zone.x0) {
                                zone.x0 = std::min(zone.x0, z.x0);
                                zone.x1 = std::max(zone.x1, z.x1);
                                merged = true;
                                break;
                            }
                        if (!merged && loopZones.size() < 16) {
                            loopZones.push_back(z);
                            if (debugOptions().check)
                                std::fprintf(stderr,
                                            "[loop] learned zone : x %.0f .. %.0f, y %.0f (a lineage entering it is "
                                            "dropped)\n",
                                            z.x0, z.x1, z.y);
                            if (opt.pruneVoid && start.world && !start.world->platformer) {
                                std::vector<std::array<float, 4>> exclude;
                                for (auto const& zone : loopZones)
                                    exclude.push_back({zone.x0 - 30.f, zone.x1 + 30.f, zone.y - 60.f, zone.y});
                                cues.voidHull = VoidHull{};
                                buildVoidHull(*start.world, cues.voidHull, exclude);
                            }
                        }
                    }
                size_t const before = soft.size();
                while (!soft.empty() && soft.back().tick > loopStart - scaleTicks(240)) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                if (debugOptions().check)
                    std::fprintf(stderr,
                                "[loop] tick %d : endless loop entered at tick %d ; %zu restart point(s) of the loop "
                                "removed\n",
                                tick, loopStart, before - soft.size());
            }
        }
    }

    // counts what killed the states; when traps did, learns where the trap floor changes
    auto SearchRun::findTrapImpasse() -> void {
        trapImpasse = false;
        {
            size_t nDead = 0;
            size_t nStuckD = 0;
            size_t nTrapD = 0;
            for (auto const& v : killersOf) {
                nDead += v.size();
                for (int u : v) {
                    if (u == kStuckKiller)
                        ++nStuckD;
                    else if (u == kTrapKiller)
                        ++nTrapD;
                }
            }
            if (nTrapD > 0 && nTrapD * 2 >= nDead)
                for (auto& corr : trapCorr) {
                    if (corr.off || !(lastLiveX >= corr.xStart - 60.f && lastLiveX <= corr.xStart + 600.f)) continue;
                    corr.off = true;
                    fromStart = false;
                    popStreak = 0;
                    lastPopRestartTick = std::numeric_limits<int>::max();
                    if (debugOptions().check)
                        std::fprintf(stderr, "[trap] tick %d (x~%.0f) : the learned corridor (from x %.0f) kills everything as soon as it is entered ; given up\n", tick, lastLiveX, corr.xStart);
                }
            int const best = live.empty() ? -1 : bestOf(false);
            if (!loopImpasse && stuckKill > 0 && nStuckD > 0 && nStuckD * 2 >= nDead && trapCorr.size() < 8 &&
                best >= 0 && live[static_cast<size_t>(best)]->g && !start.world->platformer) {
                Game const& bestGame = *live[static_cast<size_t>(best)]->g;
                size_t hardIdx = hard.size() - 1;
                float ymin = bestGame.p1.y;
                float ymax = bestGame.p1.y;
                while (hardIdx > 0) {
                    float const y = hard[hardIdx].g.p1.y;
                    ymin = std::min(ymin, y);
                    ymax = std::max(ymax, y);
                    if (ymax - ymin > kTrapFloorChange || tick - hard[hardIdx].tick > scaleTicks(14400)) break;
                    --hardIdx;
                }
                std::vector<uint8_t> acts(
                        inputs.begin() + static_cast<long>(std::min(hard[hardIdx].inputsLen, inputs.size())),
                        inputs.end());
                {
                    std::vector<uint8_t> const tail = tailTo(best);
                    acts.insert(acts.end(), tail.begin(), tail.end());
                }

                struct PS {
                    float x;
                    float y;
                    uint8_t m;
                    int t;
                };
                std::vector<PS> path;
                path.reserve(acts.size() + 1);
                Game g = hard[hardIdx].g;
                path.push_back(PS{g.p1.x, g.p1.y, modeBitOf(g.p1), g.tick});
                for (uint8_t act : acts) {
                    if (g.died) break;
                    stepTick(g, act);
                    path.push_back(PS{g.p1.x, g.p1.y, modeBitOf(g.p1), g.tick});
                }
                bool const reachedNow = !g.died && g.tick == tick;
                size_t corrStart = path.size();
                if (reachedNow) {
                    float lo = path.back().y;
                    float hi = path.back().y;
                    for (size_t i = path.size(); i-- > 0;) {
                        lo = std::min(lo, path[i].y);
                        hi = std::max(hi, path[i].y);
                        if (hi - lo > kTrapFloorChange) {
                            corrStart = i + 1;
                            break;
                        }
                    }
                    if (corrStart == path.size()) {
                        int const tMin = tick - stuckKill - scaleTicks(240);
                        corrStart = 0;
                        while (corrStart < path.size() && path[corrStart].t < tMin) ++corrStart;
                    }
                }
                bool known = false;
                if (corrStart < path.size())
                    for (auto const& corr : trapCorr)
                        if (std::fabs(corr.xStart - path[corrStart].x) < 300.f) {
                            known = true;
                            break;
                        }
                if (corrStart < path.size() && !known && path[corrStart].t > hard.front().tick) {
                    TrapCorr corr;
                    float xmin = 1e30f;
                    float xmax = -1e30f;
                    for (size_t i = corrStart; i < path.size(); ++i) {
                        xmin = std::min(xmin, path[i].x);
                        xmax = std::max(xmax, path[i].x);
                    }
                    corr.x0 = std::floor(xmin / 30.f) * 30.f;
                    size_t const nCols = static_cast<size_t>((xmax - corr.x0) / 30.f) + 1;
                    if (nCols <= 40000) {
                        corr.band.assign(nCols, std::array<float, 2>{1e30f, -1e30f});
                        corr.modes.assign(nCols, 0);
                        for (size_t i = corrStart; i < path.size(); ++i) {
                            size_t const col = static_cast<size_t>((path[i].x - corr.x0) / 30.f);
                            if (col >= nCols) continue;
                            std::pair<float, float> const freeY = cues.structure.empty() ? std::pair<float, float>{-1e30f, 1e30f} : cues.structure.freeAt(path[i].x, path[i].y);
                            corr.band[col][0] =
                                    std::min(corr.band[col][0], std::max(freeY.first, path[i].y - kTrapBand));
                            corr.band[col][1] =
                                    std::max(corr.band[col][1], std::min(freeY.second, path[i].y + kTrapBand));
                            corr.modes[col] = static_cast<uint8_t>(corr.modes[col] | path[i].m);
                        }
                        corr.startTick = path[corrStart].t;
                        corr.xStart = path[corrStart].x;
                        if (debugOptions().check)
                            std::fprintf(stderr, "[trap] tick %d (x~%.0f) : trap with no way out ; corridor learned from x %.0f (tick %d, y %.0f) to x %.0f - a lineage entering it dies ; restart from before tick %d\n", tick, lastLiveX, corr.xStart, corr.startTick, path[corrStart].y, xmax, corr.startTick - scaleTicks(240));
                        popBeforeTick = corr.startTick - scaleTicks(240);
                        trapSoftFrom = corr.startTick;
                        trapCorr.push_back(std::move(corr));
                        trapImpasse = true;
                        loopImpasse = true;
                    }
                }
            }
        }
    }

    // keeps the furthest path; a dead end just after the beam was reduced climbs smoothly (scoutMax -> 64 -> nominal)
    auto SearchRun::retryNominalBeam() -> Flow {
        if (static_cast<size_t>(tick - res.startTick) + 1 > furthest.size()) furthest = pathTo(bestOf(false));
        if (lastReducedTick >= tick - scaleTicks(240) && tick >= noReduceUntil && !trapImpasse) {
            if (!opt.playedTicks) {
                int const zFloor = scoutZoneFloor(lastLiveX);
                int const targetMid = std::min(opt.beamWidth, 64);
                int nextFloor = 0;
                if (lastBeamEff < targetMid && targetMid > zFloor)
                    nextFloor = targetMid;
                else if (lastBeamEff < opt.beamWidth && opt.beamWidth > zFloor)
                    nextFloor = opt.beamWidth;
                if (nextFloor > 0) {
                    if (nextFloor < opt.beamWidth) {
                        raiseScoutZone(lastLiveX - 900.f, lastLiveX + 300.f, nextFloor);
                    } else {
                        raiseScoutZone(lastLiveX - 1200.f, lastLiveX + 450.f, opt.beamWidth);
                        noAdaptZones.emplace_back(lastLiveX - 1200.f, lastLiveX + 600.f);
                        noReduceUntil = tick + scaleTicks(120);
                        calmTicks = 0;
                    }
                    if (debugOptions().check)
                        std::fprintf(stderr,
                                     "[adapt] tick %d (x~%.0f) : dead end under reduced beam %d ; local floor -> %d\n",
                                     tick, lastLiveX, lastBeamEff, nextFloor);
                    while (!soft.empty() && soft.back().tick > tick - scaleTicks(240)) {
                        soft.pop_back();
                        ++res.stats.softRestarts;
                    }
                    widenedAtTick = tick;
                    spotTick = tick;
                    spotX = std::max(spotX, lastLiveX);
                    if (!soft.empty())
                        restartFromSoft(soft.back());
                    else
                        restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                    tick = rootTick;
                    ladderRoot = rootTick;
                    lastPublishCheck = tick;
                    lastSoft = tick;
                    prevMinDebt = -1;
                    prevMinSDebt = -1;
                    return Flow::Continue;
                }
                return Flow::Next;
            }
            bool tried = false;
            for (int spot : nominalSpots)
                if (std::abs(spot - tick) <= scaleTicks(48)) {
                    tried = true;
                    break;
                }
            if (!tried) {
                nominalSpots.push_back(tick);
                noReduceUntil = tick + scaleTicks(480);
                noAdaptZones.emplace_back(lastLiveX - 1200.f, lastLiveX + 600.f);
                calmTicks = 0;
                if (debugOptions().check)
                    std::fprintf(stderr, "[adapt] tick %d (x~%.0f) : dead end under a reduced beam ; back to the normal beam\n", tick, lastLiveX);
                while (!soft.empty() && soft.back().tick > tick - scaleTicks(240)) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                widenedAtTick = tick;
                spotTick = tick;
                spotX = std::max(spotX, lastLiveX);
                if (!soft.empty())
                    restartFromSoft(soft.back());
                else
                    restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                tick = rootTick;
                ladderRoot = rootTick;
                lastPublishCheck = tick;
                lastSoft = tick;
                prevMinDebt = -1;
                prevMinSDebt = -1;
                return Flow::Continue;
            }
        }
        return Flow::Next;
    }

    // after a trap impasse, restarts from before the trap
    auto SearchRun::restartBeforeTrap() -> Flow {
        if (trapImpasse) {
            popStreak = 0;
            fromStart = false;
            lastPopRestartTick = std::numeric_limits<int>::max();
            impasseRecord = popBeforeTick + scaleTicks(240);
        } else {
            if (tick > impasseRecord + scaleTicks(48)) {
                popStreak = 0;
                fromStart = false;
                lastPopRestartTick = std::numeric_limits<int>::max();
            } else if (fromStart && tick < impasseRecord - scaleTicks(48) && earlierFromStart < 3) {
                ++earlierFromStart;
                popStreak = 0;
                fromStart = false;
                lastPopRestartTick = std::numeric_limits<int>::max();
            } else if (fromStart) {
                res.fromStart = true;
                {
                    finalResult =
                            finish(-1, false, "no path found (tick " + std::to_string(tick) + ", even from the start)");
                    return Flow::Return;
                }
            }
            impasseRecord = std::max(impasseRecord, tick);
        }
        return Flow::Next;
    }

    // when the killers are moved by count triggers whose count is not reached, learns those counters as goals
    auto SearchRun::learnCounterGoals() -> Flow {
        if (opt.preferFewInputs && start.trig.on && !live.empty() && live[0]->g && !trapImpasse) {
            Game const& bestGame = *live[0]->g;
            bool touchOn = false;
            for (auto const& touch : bestGame.trig.r().touches)
                if (!touch.stopped) {
                    touchOn = true;
                    break;
                }
            if (touchOn) {
                World const& w = *start.world;
                float const frontX = lastLiveX;
                std::map<int, int> hist;
                int total = 0;
                for (auto const& v : killersOf)
                    for (int u : v) {
                        ++hist[u];
                        ++total;
                    }
                std::vector<short> killerGroups;
                for (auto const& e : hist) {
                    if (e.second * 10 < total) continue;
                    int const killerIdx = w.indexOfUid(e.first);
                    if (killerIdx < 0) continue;
                    for (short group : w.groupsOf(w.objs[static_cast<size_t>(killerIdx)]))
                        if (group > 0) killerGroups.push_back(group);
                }
                float minX = 1e30f;
                for (size_t i = 0; i < w.objs.size() && !killerGroups.empty(); ++i) {
                    Obj const& o = w.objs[i];
                    if (o.cls != 1 || (o.id != ObjId::CountTrigger && o.id != ObjId::InstantCountTrigger) ||
                        !o.tf(Obj::TF_ActivateGroup))
                        continue;
                    if (std::find(killerGroups.begin(), killerGroups.end(), static_cast<short>(w.trigOf(o).targetGroup)) ==
                        killerGroups.end())
                        continue;
                    if (!(o.x > frontX - 1800.f && o.x < frontX + 30.f)) continue;
                    if (std::find(trapLearned.begin(), trapLearned.end(), static_cast<int>(i)) != trapLearned.end())
                        continue;
                    int item = w.trigOf(o).itemID;
                    if (item < 0) item = 0;
                    if (item > 9999) item = 9999;
                    auto const* value = bestGame.trig.r().items.find(item);
                    int const count = value ? *value : 0;
                    bool reached;
                    if (o.id == ObjId::CountTrigger)
                        reached = w.trigOf(o).count >= 0 ? count >= w.trigOf(o).count : count <= w.trigOf(o).count;
                    else
                        reached = w.trigOf(o).compare == 0   ? count == w.trigOf(o).count : w.trigOf(o).compare == 1 ? w.trigOf(o).count < count : count < w.trigOf(o).count;
                    if (!reached) continue;
                    trapLearned.push_back(static_cast<int>(i));
                    trapWin.emplace_back(o.x - 30.f, frontX + 600.f);
                    minX = std::min(minX, o.x);
                    if (debugOptions().check)
                        std::fprintf(stderr, "[trap] tick %d (x~%.0f) : trigger uid %d (item %d = %d) turns the killers' group %d back on ; presses without reward from x %.0f to %.0f\n", tick, frontX, o.uid, item, count, w.trigOf(o).targetGroup, o.x - 30.f, frontX + 600.f);
                }
                if (minX < 1e29f) {
                    while (!soft.empty() && !soft.back().states.empty() &&soft.back().states[0].g.p1.x > minX - 120.f) {
                        soft.pop_back();
                        ++res.stats.softRestarts;
                    }
                    if (soft.empty())
                        while (hard.size() > 1 && hard.back().g.p1.x > minX - 120.f) {
                            hard.pop_back();
                            ++res.stats.hardPops;
                            inputs.resize(hard.back().inputsLen);
                            if (opt.onPrefix) opt.onPrefix(inputs);
                        }
                    widenedAtTick = tick;
                    spotTick = tick;
                    spotX = std::max(spotX, lastLiveX);
                    if (!soft.empty())
                        restartFromSoft(soft.back());
                    else
                        restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                    tick = rootTick;
                    ladderRoot = rootTick;
                    lastPublishCheck = tick;
                    lastSoft = tick;
                    prevMinDebt = -1;
                    prevMinSDebt = -1;
                    return Flow::Continue;
                }
            }
        }
        return Flow::Next;
    }

    // learns the items whose triggers move the killers (up to 4) as targets for the next tries
    auto SearchRun::learnItemTargets() -> Flow {
        if (opt.learnTouch && start.trig.on && !live.empty() && live[0]->g && !trapImpasse) {
            World const& w = *start.world;
            Game const& bestGame = *live[0]->g;
            float const frontX = lastLiveX;
            std::map<int, int> hist;
            int total = 0;
            for (auto const& v : killersOf)
                for (int u : v) {
                    ++hist[u];
                    ++total;
                }
            std::vector<short> killerGroups;
            for (auto const& e : hist) {
                if (e.second * 10 < total) continue;
                int const killerIdx = w.indexOfUid(e.first);
                if (killerIdx < 0) continue;
                for (short group : w.groupsOf(w.objs[static_cast<size_t>(killerIdx)]))
                    if (group > 0 && std::find(killerGroups.begin(), killerGroups.end(), group) == killerGroups.end())
                        killerGroups.push_back(group);
            }
            if (!killerGroups.empty() && itemTargets.size() < kMaxItemTargets) {
                float tMinX = 1e30f;
                for (ItemTarget const& target : itemTargetsFor(w, bestGame, causeIx, killerGroups, frontX)) {
                    if (itemTargets.size() >= kMaxItemTargets) break;
                    if (std::any_of(itemTargets.begin(), itemTargets.end(), [&](ItemTarget const& known) {
                            return known.idx == target.idx ||
                                    (known.item == target.item && known.count == target.count &&
                                    known.group == target.group);
                        }))
                        continue;
                    itemTargets.push_back(target);
                    tMinX = std::min(tMinX, target.x0);
                    if (target.avoid) {
                        if (debugOptions().check)
                            std::fprintf(
                                    stderr,
                                    "[counter] tick %d (x~%.0f) : counter uid %d (x %.0f) turns the killers' group "
                                    "%d on unless item %d is %s %d (best state : %d) ; its item changes from x "
                                    "%.0f ; restart from before it\n",
                                    tick, frontX, w.objs[static_cast<size_t>(target.idx)].uid, target.x, target.group,
                                    target.item, target.mode == 1 ? ">" : "<", target.count,
                                    trigItemValue(bestGame, target.item), target.x0);
                        continue;
                    }
                    if (target.cmp >= 0) {
                        if (debugOptions().check)
                            std::fprintf(stderr,
                                        "[compare] tick %d (x~%.0f) : the killers are turned off by group %d, spawned "
                                        "when compare uid %d (x %.0f) is true (gap now %d) ; its items change from x "
                                        "%.0f ; restart from before it\n",
                                        tick, frontX, target.group, w.objs[static_cast<size_t>(target.cmp)].uid,
                                        target.x, itemTargetGap(bestGame, target), target.x0);
                        continue;
                    }
                    if (std::none_of(groupGoals.begin(), groupGoals.end(), [&](GroupGoal const& goal) { return goal.group == target.group; })) {
                        GroupGoal goal;
                        goal.group = target.group;
                        goal.checkX = -1e30f;
                        std::set<int> items;
                        for (int counterIdx : causeIx.byTarget[static_cast<size_t>(target.group)]) {
                            Obj const& counter = w.objs[static_cast<size_t>(counterIdx)];
                            if ((counter.id == ObjId::InstantCountTrigger || counter.id == ObjId::CountTrigger) &&
                                causeActivates(w, counter) && !counter.spawnTriggered && !counter.touchTriggered &&
                                counter.x < frontX) {
                                goal.acts.push_back(counterIdx);
                                items.insert(std::clamp(w.trigOf(counter).itemID, 0, 9999));
                            }
                        }
                        float firstX = 1e30f;
                        int nPickups = 0;
                        for (size_t i = 0; i < w.objs.size(); ++i) {
                            Obj const& o = w.objs[i];
                            if ((o.type != Collectible && o.type != UserCoin) || !items.count(w.trigOf(o).itemID) ||
                                !o.tf(Obj::TF_PickupItem) || !(o.x < target.x))
                                continue;
                            goal.checkX = std::max(goal.checkX, o.rect.maxX() + 60.f);
                            firstX = std::min(firstX, o.rect.x);
                            ++nPickups;
                        }
                        if (nPickups > 0 && goal.acts.size() <= 512) {
                            tMinX = std::min(tMinX, firstX);
                            if (debugOptions().check)
                                std::fprintf(stderr,
                                            "[counter] group %d : %zu counters, %d pickup(s) between x %.0f and %.0f "
                                            "- a state without a satisfied lit counter is dropped there\n",
                                            target.group, goal.acts.size(), nPickups, firstX, goal.checkX);
                            groupGoals.push_back(std::move(goal));
                        }
                    }
                    if (debugOptions().check)
                        std::fprintf(stderr,
                                    "[counter] tick %d (x~%.0f) : group %d (rescue from the killers) is only turned "
                                    "on by counter uid %d (x %.0f) : item %d %s %d (best state : %d) ; restart from "
                                    "before x %.0f\n",
                                    tick, frontX, target.group, w.objs[static_cast<size_t>(target.idx)].uid, target.x,
                                    target.item,
                                    target.mode == 1   ? ">"
                                    : target.mode == 2 ? "<"
                                    : target.mode == 3 ? "reached"
                                                        : "=",
                                    target.count, trigItemValue(bestGame, target.item), target.x0);
                }
                if (tMinX < 1e29f) {
                    std::sort(cues.passX.begin(), cues.passX.end());
                    while (!soft.empty() && !soft.back().states.empty() &&
                            soft.back().states[0].g.p1.x > tMinX - 120.f) {
                        soft.pop_back();
                        ++res.stats.softRestarts;
                    }
                    if (soft.empty())
                        while (hard.size() > 1 && hard.back().g.p1.x > tMinX - 120.f) {
                            hard.pop_back();
                            ++res.stats.hardPops;
                            inputs.resize(hard.back().inputsLen);
                            if (opt.onPrefix) opt.onPrefix(inputs);
                        }
                    beam = opt.playedTicks ? opt.beamWidth : std::min(opt.maxBeamWidth, opt.beamWidth * 4);
                    widenedAtTick = tick;
                    spotTick = tick;
                    spotX = std::max(spotX, lastLiveX);
                    if (!soft.empty())
                        restartFromSoft(soft.back());
                    else
                        restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                    tick = rootTick;
                    ladderRoot = rootTick;
                    lastPublishCheck = tick;
                    lastSoft = tick;
                    prevMinDebt = -1;
                    prevMinSDebt = -1;
                    return Flow::Continue;
                }
            }

            CauseResult const causes =
                    killerGroups.empty() ? CauseResult{} : impasseCauses(w, bestGame, causeIx, killerGroups, frontX);
            float minX = 1e30f;
            int nTake = 0;
            int nAvoid = 0;
            for (int objIdx : causes.avoid) {
                int const uid = w.objs[static_cast<size_t>(objIdx)].uid;
                if (std::binary_search(avoidUids.begin(), avoidUids.end(), uid)) continue;
                avoidUids.insert(std::upper_bound(avoidUids.begin(), avoidUids.end(), uid), uid);
                ++nAvoid;
                auto const* state = bestGame.osFind(objIdx);
                if (state && state->activated) minX = std::min(minX, w.objs[static_cast<size_t>(objIdx)].rect.x);
            }
            for (auto const& take : causes.take) {
                if (std::find(needOff.begin(), needOff.end(), take.group) != needOff.end()) continue;
                needOff.push_back(take.group);
                float lastX = -1e30f;
                for (int orb : take.orbs) lastX = std::max(lastX, w.objs[static_cast<size_t>(orb)].rect.x);
                minX = std::min(minX, lastX);
                ++nTake;
                if (debugOptions().check)
                    std::fprintf(stderr, "[cause] tick %d (x~%.0f) : group %d to turn off (%zu toggle orb(s), the last at x %.0f) : a toggle of this group blocks the rescue from the killers\n", tick, frontX, take.group, take.orbs.size(), lastX);
            }
            if (nAvoid && debugOptions().check)
                std::fprintf(stderr, "[cause] tick %d (x~%.0f) : %d toggle orb(s) to avoid (they turn on a toggle that blocks the rescue)\n", tick, frontX, nAvoid);
            if (minX < 1e29f) {
                std::sort(cues.passX.begin(), cues.passX.end());
                while (soft.size() > 1 && !soft.back().states.empty() &&
                       soft.back().states[0].g.p1.x > minX - 0.75f * kAttractAhead) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                while (!soft.empty() && !soft.back().states.empty() && soft.back().states[0].g.p1.x > minX - 120.f) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                if (soft.empty())
                    while (hard.size() > 1 && hard.back().g.p1.x > minX - 120.f) {
                        hard.pop_back();
                        ++res.stats.hardPops;
                        inputs.resize(hard.back().inputsLen);
                        if (opt.onPrefix) opt.onPrefix(inputs);
                    }
                beam = opt.playedTicks ? opt.beamWidth : std::min(opt.maxBeamWidth, opt.beamWidth * 4);
                widenedAtTick = tick;
                spotTick = tick;
                spotX = std::max(spotX, lastLiveX);
                if (!soft.empty())
                    restartFromSoft(soft.back());
                else
                    restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                tick = rootTick;
                ladderRoot = rootTick;
                lastPublishCheck = tick;
                lastSoft = tick;
                prevMinDebt = -1;
                prevMinSDebt = -1;
                return Flow::Continue;
            }
        }
        return Flow::Next;
    }

    // learns the toggle orb choice that caused a stalemate and restarts before it
    auto SearchRun::learnDeadChoice() -> Flow {
        static bool const dbg = debugOptions().check != 0;
        size_t nDead = 0;
        size_t nStall = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++nDead;
                if (u == kStallKiller) ++nStall;
            }
        for (auto& choice : deadChoices) {
            if (choice.off || tick < choice.tick - stallKeep || tick > choice.tick + scaleTicks(600)) continue;
            if (++choice.fails < kChoiceTries) continue;
            choice.off = true;
            if (dbg)
                std::fprintf(stderr, "[choice] tick %d : learned toggle orbs of group %d (x %.0f..%.0f) cannot be avoided ; given up\n", tick, choice.group, choice.x0, choice.x1);
        }
        if (nDead == 0 || nStall * 2 < nDead || live.empty() || !start.trig.on) return Flow::Next;
        int const bestIdx = bestOf(false);
        if (bestIdx < 0 || !live[static_cast<size_t>(bestIdx)]->g) return Flow::Next;
        int const cdFrom = live[static_cast<size_t>(bestIdx)]->span.cdFrom;
        if (cdFrom < 0 || deadChoices.size() >= static_cast<size_t>(kMaxDeadChoices)) {
            if (dbg) std::fprintf(stderr, "[choice] tick %d : stalemate, nothing learned (%s)\n", tick, cdFrom < 0 ? "no stretch without controls" : "enough choices learned");
            return Flow::Next;
        }
        size_t hardIdx = 0;
        for (size_t k = 0; k < hard.size(); ++k) {
            if (hard[k].tick >= cdFrom) break;
            hardIdx = k;
            if (hard[k].tick >= cdFrom - stallKeep) break;
        }
        std::vector<uint8_t> acts(inputs.begin() + static_cast<long>(std::min(hard[hardIdx].inputsLen, inputs.size())), inputs.end());
        {
            std::vector<uint8_t> const tl = tailTo(bestIdx);
            acts.insert(acts.end(), tl.begin(), tl.end());
        }
        Game g = hard[hardIdx].g;
        World const& world = *start.world;
        auto isChoiceObj = [&](Obj const& o) { return (o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && world.trigOf(o).targetGroup > 0; };
        auto modeOf = [](Obj const& o) { return o.ringSpawnOnly ? 2 : (o.tf(Obj::TF_ActivateGroup) ? 1 : 0); };
        std::vector<int> cands;
        for (size_t i = 0; i < world.objs.size(); ++i) {
            Obj const& o = world.objs[i];
            if (!isChoiceObj(o)) continue;
            auto const* state = g.osFind(static_cast<int>(i));
            if (state && state->activated) continue;
            cands.push_back(static_cast<int>(i));
        }
        struct Take {
            int idx;
            int tick;
        };
        std::vector<Take> taken;
        std::vector<char> wasTaken(cands.size(), 0);
        for (uint8_t act : acts) {
            if (g.tick >= cdFrom || g.died) break;
            stepTick(g, act);
            for (size_t j = 0; j < cands.size(); ++j) {
                if (wasTaken[j]) continue;
                Obj const& o = world.objs[static_cast<size_t>(cands[j])];
                if (o.rect.maxX() < g.p1.x - 300.f || o.rect.x > g.p1.x + 300.f) continue;
                if (auto const* state = g.osFind(cands[j]); state && state->activated) {
                    wasTaken[j] = 1;
                    taken.push_back(Take{cands[j], g.tick});
                }
            }
        }
        int pick = -1;
        for (size_t j = taken.size(); j-- > 0 && pick < 0;) {
            Obj const& o = world.objs[static_cast<size_t>(taken[j].idx)];
            bool known = false;
            for (auto const& choice : deadChoices)
                if (choice.group == world.trigOf(o).targetGroup && choice.mode == modeOf(o) && o.rect.x >= choice.x0 - 1.f && o.rect.x <= choice.x1 + 1.f) {
                    known = true;
                    break;
                }
            if (!known) pick = static_cast<int>(j);
        }
        if (pick < 0 || taken[static_cast<size_t>(pick)].tick <= hard.front().tick) {
            if (dbg) std::fprintf(stderr, "[choice] tick %d : stalemate (controls off since tick %d), no toggle orb to learn on the best path since tick %d\n", tick, cdFrom, hard[hardIdx].tick);
            return Flow::Next;
        }
        Take const take = taken[static_cast<size_t>(pick)];
        Obj const& picked = world.objs[static_cast<size_t>(take.idx)];
        DeadChoice choice;
        choice.group = world.trigOf(picked).targetGroup;
        choice.mode = modeOf(picked);
        choice.tick = take.tick;
        choice.x0 = picked.rect.x;
        choice.x1 = picked.rect.maxX();
        for (size_t i = 0; i < world.objs.size(); ++i) {
            Obj const& o = world.objs[i];
            if (!isChoiceObj(o) || world.trigOf(o).targetGroup != choice.group || modeOf(o) != choice.mode || std::fabs(o.rect.x - picked.rect.x) > 1200.f) continue;
            choice.orbs.push_back(static_cast<int>(i));
            choice.x0 = std::min(choice.x0, o.rect.x);
            choice.x1 = std::max(choice.x1, o.rect.maxX());
        }
        if (dbg)
            std::fprintf(stderr, "[choice] tick %d : stalemate (controls off since tick %d, %zu of %zu states) ; toggle orb uid %d (x %.0f y %.0f, used at tick %d, group %d) and %zu orb(s) of the same group lead to it - a lineage using one is dropped ; restart from before tick %d\n",
                        tick, cdFrom, nStall, nDead, picked.uid, picked.x, picked.y, take.tick, choice.group, choice.orbs.size() - 1, take.tick - scaleTicks(240));
        deadChoices.push_back(std::move(choice));
        int const before = take.tick - scaleTicks(240);
        while (!soft.empty() && soft.back().tick > before) {
            soft.pop_back();
            ++res.stats.softRestarts;
        }
        if (soft.empty())
            while (hard.size() > 1 && hard.back().tick > before) {
                hard.pop_back();
                ++res.stats.hardPops;
                inputs.resize(hard.back().inputsLen);
                if (opt.onPrefix) opt.onPrefix(inputs);
            }
        bool const held = zoneHold || choiceHeld;
        beam = opt.playedTicks && !held ? opt.beamWidth : std::min(opt.maxBeamWidth, opt.beamWidth * 4);
        widenedAtTick = tick;
        spotTick = tick;
        if (!soft.empty())
            restartFromSoft(soft.back());
        else
            restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
        tick = rootTick;
        ladderRoot = rootTick;
        lastPublishCheck = tick;
        lastSoft = tick;
        prevMinDebt = -1;
        prevMinSDebt = -1;
        return Flow::Continue;
    }

    // learns the touch trigger that armed the killers and restarts before it
    auto SearchRun::learnTouchAvoid() -> Flow {
        static bool const dbg = debugOptions().check != 0;
        if (!start.trig.on || live.empty() || !live[0]->g || start.world->platformer) return Flow::Next;
        World const& w = *start.world;
        float const frontX = lastLiveX;
        std::map<int, int> hist;
        int total = 0;
        int byAvoid = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++hist[u];
                ++total;
                if (u == kAvoidTouchKiller) ++byAvoid;
            }
        if (total == 0) return Flow::Next;
        if (byAvoid * 2 >= total)
            for (auto& avoid : avoidTouches) {
                if (avoid.off || std::fabs(avoid.x - frontX) > 900.f) continue;
                if (++avoid.fails < 3) continue;
                avoid.off = true;
                if (dbg) std::fprintf(stderr, "[touch-avoid] tick %d (x~%.0f) : touch trigger uid %d (x %.0f) cannot be avoided ; given up\n", tick, frontX, w.objs[static_cast<size_t>(avoid.idx)].uid, avoid.x);
            }
        if (avoidTouches.size() >= static_cast<size_t>(kMaxAvoidTouches)) return Flow::Next;
        Game const& bestGame = *live[0]->g;
        causeIx.build(w);
        int const maxG = static_cast<int>(causeIx.byTarget.size());
        std::vector<short> killerGroups;
        for (auto const& e : hist) {
            if (e.first <= 0 || e.second * 10 < total) continue;
            int const killerIdx = w.indexOfUid(e.first);
            if (killerIdx < 0) continue;
            for (short group : w.groupsOf(w.objs[static_cast<size_t>(killerIdx)]))
                if (group > 0 && group < maxG && std::find(killerGroups.begin(), killerGroups.end(), group) == killerGroups.end())
                    killerGroups.push_back(group);
        }
        std::vector<int> found;
        std::vector<int> seen;
        auto walkUp = [&](auto&& self, int i, int depth) -> void {
            if (depth > 5 || std::find(seen.begin(), seen.end(), i) != seen.end()) return;
            seen.push_back(i);
            Obj const& o = w.objs[static_cast<size_t>(i)];
            if (o.cls == 1 && o.touchTriggered) {
                if (o.x < frontX && o.x > frontX - 9000.f && trigActivatedBit(bestGame, i) &&
                    std::find(found.begin(), found.end(), i) == found.end())
                    found.push_back(i);
                return;
            }
            if (!o.spawnTriggered) return;
            for (short group : w.groupsOf(o)) {
                if (group <= 0 || group >= maxG) continue;
                for (int s : causeIx.byTarget[static_cast<size_t>(group)]) {
                    Obj const& spawner = w.objs[static_cast<size_t>(s)];
                    if (spawner.id == ObjId::SpawnTrigger && spawner.cls == 1) self(self, s, depth + 1);
                }
            }
        };
        for (short killer : killerGroups)
            for (int a : causeIx.byTarget[static_cast<size_t>(killer)]) {
                Obj const& o = w.objs[static_cast<size_t>(a)];
                if (o.cls != 1 || o.id != ObjId::ToggleTrigger || !causeActivates(w, o)) continue;
                walkUp(walkUp, a, 0);
            }
        float minX = 1e30f;
        for (int i : found) {
            bool known = false;
            for (auto const& avoid : avoidTouches)
                if (avoid.idx == i) {
                    known = true;
                    break;
                }
            if (known) continue;
            Obj const& o = w.objs[static_cast<size_t>(i)];
            avoidTouches.push_back(AvoidTouch{i, o.rect.midX(), 0, false});
            minX = std::min(minX, o.rect.x);
            if (dbg)
                std::fprintf(stderr, "[touch-avoid] tick %d (x~%.0f) : touch trigger uid %d (x %.0f y %.0f) starts the spawns that turn the killers' group on ; a lineage touching it is dropped, restart from before it\n", tick, frontX, o.uid, o.x, o.y);
            if (avoidTouches.size() >= static_cast<size_t>(kMaxAvoidTouches)) break;
        }
        if (minX > 1e29f) return Flow::Next;
        while (!soft.empty() && !soft.back().states.empty() && soft.back().states[0].g.p1.x > minX - 120.f) {
            soft.pop_back();
            ++res.stats.softRestarts;
        }
        if (soft.empty())
            while (hard.size() > 1 && hard.back().g.p1.x > minX - 120.f) {
                hard.pop_back();
                ++res.stats.hardPops;
                inputs.resize(hard.back().inputsLen);
                if (opt.onPrefix) opt.onPrefix(inputs);
            }
        widenedAtTick = tick;
        spotTick = tick;
        spotX = std::max(spotX, lastLiveX);
        if (!soft.empty())
            restartFromSoft(soft.back());
        else
            restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
        tick = rootTick;
        ladderRoot = rootTick;
        lastPublishCheck = tick;
        lastSoft = tick;
        prevMinDebt = -1;
        prevMinSDebt = -1;
        return Flow::Continue;
    }

    // remembers the toggle orbs and blocks just behind the front that change the killers
    auto SearchRun::learnRingGoals() -> Flow {
        if (opt.learnTouch && start.trig.on) {
            float const frontX = lastLiveX;
            float minX = 1e30f;
            World const& w = *start.world;
            std::vector<int> killerGroups;
            for (auto const& v : killersOf)
                for (int u : v) {
                    if (u <= 0) continue;
                    int const idx = w.indexOfUid(u);
                    if (idx < 0) continue;
                    for (short gr : w.groupsOf(w.objs[static_cast<size_t>(idx)]))
                        if (gr > 0) killerGroups.push_back(gr);
                }
            std::sort(killerGroups.begin(), killerGroups.end());
            killerGroups.erase(std::unique(killerGroups.begin(), killerGroups.end()), killerGroups.end());
            for (size_t i = 0; i < w.objs.size(); ++i) {
                Obj const& o = w.objs[i];
                bool const ring = (o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && ringEffectMatters(w, w.trigOf(o).targetGroup) && !std::binary_search(avoidUids.begin(), avoidUids.end(), o.uid);
                if ((o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) && !ring) continue;
                if (ring && inDeadChoice(static_cast<int>(i))) continue;
                if (!ring &&
                    (o.cls != 1 || !o.touchTriggered || o.spawnTriggered || !hasSimEffect(o.id) || !touchMatters(w, o)))
                    continue;
                if (o.id == ObjId::SpeedSlow || o.id == ObjId::SpeedNormal || o.id == ObjId::SpeedFast ||
                    o.id == ObjId::SpeedFaster || o.id == ObjId::SpeedFastest)
                    continue;
                if (!ring && (o.rect.w > 600.f || o.rect.h > 600.f || o.multiTriggered || isTrapTouch(w, o))) continue;
                float const passX = o.rect.x + o.rect.w + 15.f;
                bool const offKiller = ring && causeDeactivates(w, o) && std::binary_search(killerGroups.begin(), killerGroups.end(), w.trigOf(o).targetGroup);
                if (!(passX > frontX - (offKiller ? 9000.f : 1800.f) && o.rect.x < frontX)) continue;
                if (!offKiller && !live.empty() && live[0]->g &&
                    std::fabs((o.rect.y + o.rect.h * 0.5f) - live[0]->g->p1.y) > 900.f)
                    continue;
                bool known = false;
                for (auto const& extra : cues.extra)
                    if (extra.learned && !extra.members.empty() && extra.members[0] == static_cast<int>(i)) {
                        known = true;
                        break;
                    }
                if (known) continue;
                bool touched = false;
                if (!live.empty() && live[0]->g) {
                    if (ring) {
                        auto const* state = live[0]->g->osFind(static_cast<int>(i));
                        touched = state && state->activated;
                    } else
                        touched = trigActivatedBit(*live[0]->g, static_cast<int>(i));
                }
                if (touched) {
                    if (debugOptions().check)
                        std::fprintf(stderr, "[touch] tick %d : trigger uid %d already touched\n", tick, o.uid);
                    continue;
                }
                World::PortalCluster cluster;
                cluster.passX = passX;
                cluster.yLo = o.rect.y;
                cluster.yHi = o.rect.y + o.rect.h;
                cluster.learned = true;
                cluster.members.push_back(static_cast<int>(i));
                cues.attract.push_back(Attract{o.rect.x, o.rect.y, o.rect.y + o.rect.h});
                cues.extra.push_back(std::move(cluster));
                cues.passX.emplace_back(passX, -static_cast<int>(cues.extra.size()));
                minX = std::min(minX, o.rect.x);
                if (debugOptions().check)
                    std::fprintf(stderr, "[touch] tick %d (x~%.0f) : %s uid %d (x %.0f) learned as a required passage\n", tick, frontX, ring ? "toggle orb" : "trigger", o.uid, o.x);
            }
            if (minX < 1e29f) {
                std::sort(cues.passX.begin(), cues.passX.end());
                if (!opt.playedTicks)
                    while (soft.size() > 1 && !soft.back().states.empty() &&
                           soft.back().states[0].g.p1.x > minX - 0.75f * kAttractAhead) {
                        soft.pop_back();
                        ++res.stats.softRestarts;
                    }
                while (!soft.empty() && !soft.back().states.empty() && soft.back().states[0].g.p1.x > minX - 120.f) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                if (soft.empty())
                    while (hard.size() > 1 && hard.back().g.p1.x > minX - 120.f) {
                        hard.pop_back();
                        ++res.stats.hardPops;
                        inputs.resize(hard.back().inputsLen);
                        if (opt.onPrefix) opt.onPrefix(inputs);
                    }
                beam = opt.playedTicks ? opt.beamWidth : std::min(opt.maxBeamWidth, opt.beamWidth * 4);
                widenedAtTick = tick;
                spotTick = tick;
                spotX = std::max(spotX, lastLiveX);
                if (!soft.empty())
                    restartFromSoft(soft.back());
                else
                    restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
                tick = rootTick;
                ladderRoot = rootTick;
                lastPublishCheck = tick;
                lastSoft = tick;
                prevMinDebt = -1;
                prevMinSDebt = -1;
                return Flow::Continue;
            }
        }
        return Flow::Next;
    }

    // goes back before x and restarts the search
    auto SearchRun::restartBeforeX(float minX) -> Flow {
        if (!opt.playedTicks)
            while (soft.size() > 1 && !soft.back().states.empty() &&
                   soft.back().states[0].g.p1.x > minX - 0.75f * kAttractAhead) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
        while (!soft.empty() && !soft.back().states.empty() && soft.back().states[0].g.p1.x > minX - 120.f) {
            soft.pop_back();
            ++res.stats.softRestarts;
        }
        if (soft.empty())
            while (hard.size() > 1 && hard.back().g.p1.x > minX - 120.f) {
                hard.pop_back();
                ++res.stats.hardPops;
                inputs.resize(hard.back().inputsLen);
                if (opt.onPrefix) opt.onPrefix(inputs);
            }
        beam = opt.playedTicks ? opt.beamWidth : std::min(opt.maxBeamWidth, opt.beamWidth * 4);
        widenedAtTick = tick;
        spotTick = tick;
        spotX = std::max(spotX, lastLiveX);
        if (!soft.empty())
            restartFromSoft(soft.back());
        else
            restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
        tick = rootTick;
        ladderRoot = rootTick;
        lastPublishCheck = tick;
        lastSoft = tick;
        prevMinDebt = -1;
        prevMinSDebt = -1;
        return Flow::Continue;
    }

    // makes the orbs taken before a flying dead end optional and goes back
    auto SearchRun::learnOrbsOptional() -> Flow {
        if (opt.missedOrbCost <= 0 || live.empty() || !live[0]->g || optionalOrbs.size() >= 32) return Flow::Next;
        Game const& best = *live[0]->g;
        if (!(best.p1.isShip || best.p1.isSwing || best.p1.isBird)) return Flow::Next;
        World const& w = *start.world;
        float const frontX = lastLiveX;
        float minX = 1e30f;
        for (auto const& e : best.objState.items) {
            if (!(e.second.activatedByPlayer1 || e.second.activatedByPlayer2)) continue;
            Obj const& o = w.objs[static_cast<size_t>(e.first)];
            if (!o.isRing() || o.id == ObjId::GravityOrb || o.id == ObjId::ToggleOrb || o.id == ObjId::ToggleBlock) continue;
            if (!(o.rect.x > frontX - 1500.f && o.rect.x < frontX)) continue;
            if (std::binary_search(optionalOrbs.begin(), optionalOrbs.end(), o.uid)) continue;
            optionalOrbs.insert(std::lower_bound(optionalOrbs.begin(), optionalOrbs.end(), o.uid), o.uid);
            minX = std::min(minX, o.rect.x);
            if (debugOptions().check)
                std::fprintf(stderr, "[orb] tick %d (x~%.0f) : orb uid %d (x %.0f) taken by the best state, leaving it is no longer a cost\n",
                            tick, frontX, o.uid, o.x);
            if (optionalOrbs.size() >= 32) break;
        }
        if (minX > 1e29f) return Flow::Next;
        return restartBeforeX(minX);
    }

    // learns a teleport portal to try after repeated dead ends
    auto SearchRun::learnTeleports() -> Flow {
        if (!opt.learnTouch || deadEndsHere < 2 || live.empty() || !live[0]->g) return Flow::Next;
        Game const& best = *live[0]->g;
        World const& w = *start.world;
        float const frontX = lastLiveX;
        float minX = 1e30f;
        for (auto const& cluster : w.portalClusters) {
            if (cluster.speed || cluster.members.empty()) continue;
            if (w.objs[static_cast<size_t>(cluster.members[0])].type != TeleportPortal) continue;
            if (!(cluster.passX > frontX - 1800.f && cluster.passX - 15.f < frontX)) continue;
            float const midY = 0.5f * (cluster.yLo + cluster.yHi);
            if (std::fabs(midY - best.p1.y) > 900.f) continue;
            bool taken = false;
            bool anyActive = false;
            for (int member : cluster.members) {
                auto const* state = best.osFind(member);
                if (state && (state->activatedByPlayer1 || state->activatedByPlayer2 || state->activated)) {
                    taken = true;
                    break;
                }
                if (!const_cast<Game&>(best).obj(member).disabled()) anyActive = true;
            }
            if (taken || !anyActive) continue;
            bool known = false;
            for (auto const& extra : cues.extra)
                if (extra.learned && !extra.members.empty() && extra.members[0] == cluster.members[0]) {
                    known = true;
                    break;
                }
            if (known) continue;
            World::PortalCluster learnedCluster = cluster;
            learnedCluster.learned = true;
            float leftX = 1e30f;
            for (int member : cluster.members) leftX = std::min(leftX, w.objs[static_cast<size_t>(member)].rect.x);
            cues.attract.push_back(Attract{leftX, cluster.yLo, cluster.yHi});
            cues.extra.push_back(std::move(learnedCluster));
            cues.passX.emplace_back(cluster.passX, -static_cast<int>(cues.extra.size()));
            minX = std::min(minX, leftX);
            if (debugOptions().check)
                std::fprintf(stderr, "[portal] tick %d (x~%.0f) : teleport portal uid %d (x %.0f y %.0f) near the dead end, learned as a place to try\n",
                            tick, frontX, w.objs[static_cast<size_t>(cluster.members[0])].uid, leftX, midY);
        }
        if (minX > 1e29f) return Flow::Next;
        std::sort(cues.passX.begin(), cues.passX.end());
        return restartBeforeX(minX);
    }

    // records a failed upstream causal choice signature when a dead end is dominated by one non-zero choice
    auto SearchRun::noteFailedCausalSig() -> void {
        if (live.empty() || !start.trig.on) return;
        std::map<int, int> kHist;
        int kTotal = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++kHist[u];
                ++kTotal;
            }
        int domKiller = 0;
        int domCount = 0;
        for (auto const& e : kHist)
            if (e.second > domCount) {
                domKiller = e.first;
                domCount = e.second;
            }
        int const deadXBucket = static_cast<int>(std::floor(lastLiveX / 120.f));
        // If all states died after we deprioritized a causal signature, relax it (it might be required).
        for (auto& fs : failedCausalSigs) {
            if (fs.off) continue;
            if (std::abs(fs.deadXBucket - deadXBucket) <= 2 && ++fs.fails >= 3) fs.off = true;
        }
        if (beam < std::min(opt.maxBeamWidth, opt.beamWidth * 4) && live.size() * 4 >= static_cast<size_t>(beam)) return;
        uint64_t commonSig = 0;
        bool first = true;
        for (Node const* node : live) {
            if (!node->g) continue;
            uint64_t const s = node->span.choiceSig;
            if (s == 0) {
                commonSig = 0;
                break;
            }
            if (first) {
                commonSig = s;
                first = false;
            } else if (s != commonSig) {
                commonSig = 0;
                break;
            }
        }
        if (commonSig == 0 || kTotal == 0) return;
        for (auto const& fs : failedCausalSigs)
            if (fs.deadXBucket == deadXBucket && fs.killerUid == domKiller && fs.choiceSig == commonSig) return;
        if (failedCausalSigs.size() < 64) {
            failedCausalSigs.push_back(FailedCausalSig{deadXBucket, domKiller, commonSig, lastLiveX, 0, false});
            if (debugOptions().check)
                std::fprintf(stderr, "[causal] tick %d (x~%.0f) : choice signature %016llx exhaustively failed at killer %d\n",
                             tick, lastLiveX, static_cast<unsigned long long>(commonSig), domKiller);
        }
    }

    // jumps directly to the checkpoint before an upstream causal decision affecting the killers
    auto SearchRun::jumpToUpstreamCause() -> Flow {
        if (!opt.learnTouch || !start.trig.on || live.empty() || !live[0]->g || trapImpasse || loopImpasse)
            return Flow::Next;
        // Only perform direct jump-back once a local retry has failed (or beam already widened).
        if (beam <= opt.beamWidth && deadEndsHere < 2) return Flow::Next;
        World const& w = *start.world;
        std::map<int, int> hist;
        int total = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++hist[u];
                ++total;
            }
        std::vector<short> killerGroups;
        for (auto const& e : hist) {
            if (e.first <= 0 || e.second * 10 < total) continue;
            int const killerIdx = w.indexOfUid(e.first);
            if (killerIdx < 0) continue;
            for (short gr : w.groupsOf(w.objs[static_cast<size_t>(killerIdx)]))
                if (gr > 0 && std::find(killerGroups.begin(), killerGroups.end(), gr) == killerGroups.end())
                    killerGroups.push_back(gr);
        }
        if (killerGroups.empty()) return Flow::Next;
        float causeX = 1e30f;
        int causeUid = 0;
        if (!findUpstreamCauseX(w, *live[0]->g, causeIx, killerGroups, lastLiveX, causeX, causeUid)) return Flow::Next;
        int const deadXBucket = static_cast<int>(std::floor(lastLiveX / 120.f));
        for (auto const& jc : jumpedCauses)
            if (jc.causeUid == causeUid && std::abs(jc.deadXBucket - deadXBucket) <= 2) return Flow::Next;
        // Only jump if the causal decision is genuinely upstream of the immediate soft window.
        if (!(causeX < lastLiveX - 360.f)) return Flow::Next;
        jumpedCauses.push_back(JumpedCause{causeUid, deadXBucket});
        if (debugOptions().check)
            std::fprintf(stderr,
                         "[causal] tick %d (x~%.0f) : direct jump-back to upstream decision uid %d (x %.0f)\n",
                         tick, lastLiveX, causeUid, causeX);
        return restartBeforeX(causeX);
    }

    // stops retrying a dead end once full-capability attempts (wide beam, fine quant, gap=1) repeat with zero progress
    auto SearchRun::checkExhaustedDeadEnd() -> Flow {
        runWideProbeNow = false;
        if (trapImpasse || loopImpasse) return Flow::Next;
        if (opt.playedTicks) return Flow::Next;
        std::map<int, int> hist;
        int total = 0;
        for (auto const& v : killersOf)
            for (int u : v) {
                ++hist[u];
                ++total;
            }
        int domKiller = 0;
        int domCount = 0;
        for (auto const& e : hist)
            if (e.second > domCount) {
                domKiller = e.first;
                domCount = e.second;
            }
        if (total == 0 || domCount * 2 < total) domKiller = 0;
        int const deadXBucket = static_cast<int>(std::floor(lastLiveX / 60.f));
        bool const saturatedSinceRestart = peakLayerSinceRestart >= std::max(1, beam);
        bool const lowWidth = !saturatedSinceRestart && peakLayerSinceRestart * 4 <= std::max(1, beam) &&
                              live.size() * 20 <= static_cast<size_t>(std::max(1, beam));
        int const wideTarget = std::min(opt.maxBeamWidth, 3200);
        int const beam800 = std::min(opt.maxBeamWidth, std::max(800, opt.beamWidth * 4));
        bool const isWide = beam >= wideTarget;
        bool const isAtLeast800 = beam >= beam800;
        bool const isFine = qY <= opt.quantY * 0.5f * tpsFineScale + 1e-6f ||
                            layerQY <= opt.quantY * 0.5f * tpsFineScale + 1e-6f || fineNow;
        bool const isGap1 = gapNow <= 1;
        bool const isWideProbeGap = isWide && gapNow <= std::max(1, basePressGap / 2);
        size_t const learnState = itemTargets.size() + needOff.size() + avoidUids.size() + avoidTouches.size() +
                                  deadChoices.size() + optionalOrbs.size() + cues.extra.size();
        ExhaustedSpot* spot = nullptr;
        for (auto& e : exhaustedSpots)
            if (std::abs(e.deadXBucket - deadXBucket) <= 1 && e.killerUid == domKiller) {
                spot = &e;
                break;
            }
        if (!spot) {
            exhaustedSpots.push_back(ExhaustedSpot{deadXBucket, domKiller, 0, -1, deadLearns, learnState});
            spot = &exhaustedSpots.back();
        }
        if (learnState != spot->lastLearnState || deadLearns != spot->lastDeadLearns) {
            // Something new was learned since the last death here — reset exhaustion tracking cleanly.
            spot->fullCapAttempts = 0;
            spot->wideProbeQueued = false;
            spot->wideProbeDone = false;
            spot->lastLearnState = learnState;
            spot->lastDeadLearns = deadLearns;
            spot->maxTickSeen = tick;
            return Flow::Next;
        }
        if (!lowWidth) spot->lowLayerWidth = false;
        int const progTol = scaleTicks(6);
        // If our single wide funnel probe just died at the exact same (deadXBucket, domKiller) with zero tick progress
        // and nothing new learned, terminate exhausted cleanly instead of running full-level beam=3200 rewinds.
        if (spot->wideProbeQueued) {
            int probeMinDebt = -1;
            for (Node const* n : live)
                if (n && (probeMinDebt < 0 || n->debt < probeMinDebt)) probeMinDebt = n->debt;
            bool const anchorDebtRose = wideProbeStartDebt >= 0 && probeMinDebt > wideProbeStartDebt &&
                                        popStreak == 0 && !soft.empty();
            bool const anchorIncomplete =
                    (anchored || lastRestartRoots <= 4) && popStreak == 0 && (!soft.empty() || hard.size() > 1) &&
                    (anchorDebtRose || live.size() >= 32 || live.size() == 1 || peakLayerSinceRestart <= 16);
            wideProbeStartDebt = -1;
            if (tick > spot->maxTickSeen + progTol || anchorIncomplete) {
                spot->wideProbeQueued = false;
                if (anchorIncomplete) {
                    spot->wideProbeDone = false;
                    return Flow::Next;
                }
                if (tick > spot->maxTickSeen + progTol) spot->maxTickSeen = tick;
            } else {
                if (debugOptions().check)
                    std::fprintf(stderr,
                                 "[exhausted] tick %d (x~%.0f) : killer %d exhausted after single wide funnel probe (max tick %d, layer %zu, peak %d) ; stopping\n",
                                 tick, lastLiveX, domKiller, spot->maxTickSeen, live.size(), peakLayerSinceRestart);
                finalResult = finish(-1, false, "no path found (tick " + std::to_string(tick) + ", exhausted)");
                return Flow::Return;
            }
        }
        // Smart single-wide-probe funnel exhaustion: once a spot already tried isFine && isGap1 at beam >= 800
        // (either first time or with zero tick progress), run ONE tight wide funnel probe (beam <= 3200, back <= scaleTicks(180)).
        if (isAtLeast800 && isFine && (isGap1 || isWideProbeGap)) {
            bool const firstSeen = spot->maxTickSeen < 0;
            bool const progressed = !firstSeen && tick > spot->maxTickSeen + progTol;
            spot->triedFine = true;
            spot->triedGap1 = true;
            if (isWide) spot->triedWide = true;
            if (progressed) {
                spot->maxTickSeen = tick;
                spot->fullCapAttempts = 1;
                spot->wideProbeDone = false;
            } else {
                spot->maxTickSeen = std::max(spot->maxTickSeen, tick);
                ++spot->fullCapAttempts;
                if (!spot->wideProbeDone && !isWide && wideTarget > beam) {
                    spot->wideProbeQueued = true;
                    spot->wideProbeDone = true;
                    runWideProbeNow = true;
                    if (debugOptions().check)
                        std::fprintf(stderr,
                                     "[funnel] tick %d (x~%.0f) : killer %d failed beam=%d fine gap=1 ; running single wide probe (beam %d, back <= %d)\n",
                                     tick, lastLiveX, domKiller, beam, wideTarget, scaleTicks(180));
                    return Flow::Next;
                }
            }
        }
        // Also stop immediately if a wide probe already failed at this spot (even with a non-gap1 fallback).
        if (isWide && isFine && spot->wideProbeDone && tick <= spot->maxTickSeen + progTol) {
            if (debugOptions().check)
                std::fprintf(stderr,
                             "[exhausted] tick %d (x~%.0f) : killer %d exhausted (wide probe already failed, max tick %d, layer %zu, peak %d) ; stopping\n",
                             tick, lastLiveX, domKiller, spot->maxTickSeen, live.size(), peakLayerSinceRestart);
            finalResult = finish(-1, false, "no path found (tick " + std::to_string(tick) + ", exhausted)");
            return Flow::Return;
        }
        // If popStreak >= 1 already popped further back after a full-capability failure (wide+fine+gap=1)
        // and still hits the exact same dead end with no progress, stop instead of replaying streaks 1..4.
        if (spot->triedWide && spot->triedFine && spot->triedGap1 && popStreak >= 1 && isWide &&
            tick <= spot->maxTickSeen + progTol) {
            ++spot->fullCapAttempts;
            if (spot->fullCapAttempts >= 2) {
                if (debugOptions().check)
                    std::fprintf(stderr,
                                 "[exhausted] tick %d (x~%.0f) : killer %d exhausted on popStreak=%d (%d attempts, max tick %d) ; stopping\n",
                                 tick, lastLiveX, domKiller, popStreak, spot->fullCapAttempts, spot->maxTickSeen);
                finalResult = finish(-1, false, "no path found (tick " + std::to_string(tick) + ", exhausted)");
                return Flow::Return;
            }
        }
        if (isWide && isFine && (isGap1 || isWideProbeGap)) {
            bool const tinyAnchor = lastRestartRoots <= 4 && peakLayerSinceRestart <= 16 &&
                                    (!soft.empty() || hard.size() > 1);
            if ((spot->fullCapAttempts >= 2 || rootTick == res.startTick) && spot->triedWide && spot->triedFine &&
                spot->triedGap1 &&
                ((spot->lowLayerWidth && !tinyAnchor) || popStreak >= 1 || (soft.empty() && hard.size() <= 1))) {
                if (debugOptions().check)
                    std::fprintf(stderr,
                                 "[exhausted] tick %d (x~%.0f) : killer %d exhausted (%d full-cap attempts, max tick %d, layer %zu, peak %d, lowWidth=%d, popStreak=%d) ; stopping\n",
                                 tick, lastLiveX, domKiller, spot->fullCapAttempts, spot->maxTickSeen, live.size(),
                                 peakLayerSinceRestart, spot->lowLayerWidth ? 1 : 0, popStreak);
                finalResult = finish(-1, false, "no path found (tick " + std::to_string(tick) + ", exhausted)");
                return Flow::Return;
            }
        }
        return Flow::Next;
    }

    // finds the widening rung of this spot (each new dead end at a spot climbs one rung)
    auto SearchRun::pickRung() -> void {
        kRungs = ladder;
        rungOf = nullptr;
        for (auto& e : spotRungs)
            if (std::abs(e.first - tick) <= scaleTicks(48)) {
                rungOf = &e.second;
                break;
            }
        if (!rungOf) {
            spotRungs.emplace_back(tick, 0);
            rungOf = &spotRungs.back().second;
        }
        if (loopImpasse) *rungOf = std::max(*rungOf, kNRungs);
        // At a narrow funnel dead end (live*20 <= beam) after rung 0 (beam x4, back=240) fails, test the cheap
        // local rung 3 (back=240, q/2, gap=1) BEFORE expensive long back=720 rewinds (rungs 1..2).
        int const beam800 = std::min(opt.maxBeamWidth, std::max(800, opt.beamWidth * 4));
        if ((*rungOf == 1 || *rungOf == 2) && beam >= beam800 &&
            live.size() * 20 <= static_cast<size_t>(std::max(1, beam))) {
            *rungOf = 3;
        }
        // Skip rung 4 (q/4, gap=1) at beam x4 after rung 3 (q/2, gap=1) already ran.
        if (*rungOf == 4 && beam >= beam800 && live.size() * 20 <= static_cast<size_t>(std::max(1, beam))) {
            *rungOf = 5;
        }
        // After rung 5 (beam x16, q/1, gap/2) fails at a narrow funnel dead end (live*20 <= beam),
        // skip the weaker/redundant intermediate wide rungs (6: gap/1, 7: gap/4) and go straight to rung 8 (q/2, gap=1).
        if ((*rungOf == 6 || *rungOf == 7) && beam >= std::min(opt.maxBeamWidth, opt.beamWidth * 16) &&
            live.size() * 20 <= static_cast<size_t>(std::max(1, beam))) {
            *rungOf = 8;
        }
    }

    // on the 4th rung, learns the portals just behind the front as places to try
    auto SearchRun::learnPortalGoals() -> void {
        if (*rungOf == 3 && opt.learnTouch && !live.empty() && live[0]->g) {
            float const frontX = lastLiveX;
            float minX = 1e30f;
            Game const& bestGame = *live[0]->g;
            World const& w = *start.world;
            for (auto const& cluster : w.portalClusters) {
                if (cluster.speed) continue;
                bool const behindStart = bestGame.p1.isGoingLeft ? (cluster.passX >= start.p1.x)
                                                                 : (cluster.passX <= start.p1.x);
                if (behindStart) continue;
                if (!(cluster.passX > frontX - 1800.f && cluster.passX - 15.f < frontX)) continue;
                float const midY = 0.5f * (cluster.yLo + cluster.yHi);
                if (std::fabs(midY - bestGame.p1.y) > 900.f) continue;
                bool taken = false;
                bool anyActive = false;
                for (int member : cluster.members) {
                    auto const* state = bestGame.osFind(member);
                    if (state && (state->activatedByPlayer1 || state->activatedByPlayer2 || state->activated)) {
                        taken = true;
                        break;
                    }
                    if (!const_cast<Game&>(bestGame).obj(member).disabled()) anyActive = true;
                }
                if (taken || !anyActive) continue;
                bool known = false;
                for (auto const& extra : cues.extra)
                    if (extra.learned && !extra.members.empty() && extra.members[0] == cluster.members[0]) {
                        known = true;
                        break;
                    }
                if (known) continue;
                World::PortalCluster learnedCluster = cluster;
                learnedCluster.learned = true;
                float leftX = 1e30f;
                for (int member : cluster.members) leftX = std::min(leftX, w.objs[static_cast<size_t>(member)].rect.x);
                cues.attract.push_back(Attract{leftX, cluster.yLo, cluster.yHi});
                cues.extra.push_back(std::move(learnedCluster));
                cues.passX.emplace_back(cluster.passX, -static_cast<int>(cues.extra.size()));
                minX = std::min(minX, leftX);
                if (debugOptions().check)
                    std::fprintf(
                            stderr,
                            "[portal] tick %d (x~%.0f) : portal uid %d (x %.0f y %.0f) learned as a required passage\n",
                            tick, frontX, w.objs[static_cast<size_t>(cluster.members[0])].uid, leftX, midY);
            }
            if (minX < 1e29f) {
                std::sort(cues.passX.begin(), cues.passX.end());
                while (soft.size() > 1 && !soft.back().states.empty() &&
                       soft.back().states[0].g.p1.x > minX - 0.75f * kAttractAhead) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
                while (!soft.empty() && !soft.back().states.empty() && soft.back().states[0].g.p1.x > minX - 120.f) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                }
            }
        }
    }

    // live mode: finds a restart point that is still ahead of the player
    auto SearchRun::findLiveAnchor() -> void {
        anchored = false;
        anchorGame = Game{};
        anchorTail = std::vector<uint8_t>{};
        anchorTick = 0;
        anchorDebt = 0;
        anchorPDebt = 0;
        anchorAway = -1;
        anchorSpan = Span{};
        if (opt.playedTicks) {
            while (*rungOf < kNRungs) {
                Rung const rung = kRungs[*rungOf];
                int const hardTick = hard.back().tick;
                int restartAt = hardTick;
                if (rung.anchor)
                    restartAt = std::max(hardTick, tick - rung.back);
                else
                    for (auto it = soft.rbegin(); it != soft.rend(); ++it)
                        if (it->tick <= tick - rung.back) {
                            restartAt = it->tick;
                            break;
                        }
                if (tick - restartAt >= std::min(rung.back, scaleTicks(240)) / 2) break;
                if (hardTick <= res.startTick) break;
                if (debugOptions().check)
                    std::fprintf(stderr, "[live] tick %d : rung %d skipped (restart at tick %d, %d ticks before the dead end : published prefix)\n", tick, *rungOf, restartAt, tick - restartAt);
                ++*rungOf;
            }
        }
    }

    // live mode: all rungs used; retries once from the point the player has reached
    auto SearchRun::retryFromLive() -> void {
        if (*rungOf >= kNRungs && opt.playedTicks && !loopImpasse) {
            bool tried = false;
            for (int spot : liveRetrySpots)
                if (std::abs(spot - tick) <= scaleTicks(48)) tried = true;
            if (!tried) {
                liveRetrySpots.push_back(tick);
                int const played = opt.playedTicks->load(std::memory_order_relaxed);
                int const popped = retractUnplayed(std::max(played + fixedAhead, tick - scaleTicks(720)), played);
                if (popped > 0) {
                    *rungOf = 0;
                    if (debugOptions().check)
                        std::fprintf(
                                stderr,
                                "[live] tick %d : ladder used up, %d unplayed hard points removed, ladder restarted\n",
                                tick, popped);
                }
            }
        }
    }

    // applies the rung (wider beam, finer grid, smaller press gap) and restarts from its restart point
    auto SearchRun::widenAndRestart() -> Flow {
        if (runWideProbeNow) {
            runWideProbeNow = false;
            int const probeBack = scaleTicks(180);
            while (!soft.empty() && soft.back().tick > tick - probeBack) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
            // Enforce tight local rewind window (<= probeBack) via ancestor anchor when nearest soft point is far back.
            int const softTick = soft.empty() ? hard.back().tick : soft.back().tick;
            wideProbeStartDebt = -1;
            if (!live.empty() && !loopImpasse && softTick < tick - scaleTicks(200) && tick - probeBack > hard.back().tick) {
                int const best = bestOf(false);
                if (best >= 0) {
                    std::vector<uint8_t> tail = tailTo(best);
                    int const want = std::max(hard.back().tick, tick - probeBack);
                    size_t const nSteps = static_cast<size_t>(want - hard.back().tick);
                    if (nSteps <= tail.size()) {
                        anchorGame = hard.back().g;
                        anchorSpan = hard.back().span;
                        for (size_t k = 0; k < nSteps && !anchorGame.died; ++k) {
                            stepTick(anchorGame, tail[k]);
                            spanReplay(anchorSpan, anchorGame);
                        }
                        if (!anchorGame.died && anchorGame.tick == want) {
                            anchorTail.assign(tail.begin(), tail.begin() + static_cast<long>(nSteps));
                            anchorTick = want;
                            Node const& ref = *live[static_cast<size_t>(best)];
                            anchorDebt = ref.debt;
                            anchorPDebt = ref.pdebt;
                            anchorAway = ref.away;
                            wideProbeStartDebt = ref.debt;
                            anchored = true;
                        }
                    }
                }
            }
            beam = std::min(opt.maxBeamWidth, 3200);
            qY = opt.quantY * 0.5f * tpsFineScale;
            qV = opt.quantV * 0.5f * tpsFineScale;
            gapNow = std::max(1, basePressGap / 2);
            currentRung = std::max(currentRung, 5);
            applyZone(lastLiveX);
            return Flow::Next;
        }
        if (*rungOf < kNRungs) {
            size_t const retryStateSig = itemTargets.size() + needOff.size() + avoidUids.size() +
                                         avoidTouches.size() + deadChoices.size() + optionalOrbs.size() +
                                         cues.extra.size() + static_cast<size_t>(deadLearns) * 131u +
                                         mustTakes.size() * 17u + trapCorr.size() * 31u + loopZones.size() * 47u;
            if (retryStateSig != triedRetriesSig) {
                triedRetries.clear();
                triedRetriesSig = retryStateSig;
            }
            // Skip duplicate rungs that would restart from the exact same rootTick with identical (beam, effQY, gap).
            while (*rungOf < kNRungs) {
                Rung const cand = kRungs[*rungOf];
                int const candBeam = std::min(opt.maxBeamWidth, opt.beamWidth * cand.mul);
                float const candQY = (cand.q > 0) ? (opt.quantY * tpsFineScale / static_cast<float>(1 << cand.q)) : opt.quantY;
                bool const willBeFine = fineNow || (*rungOf >= 1);
                float const effQY = willBeFine ? std::min(candQY, opt.quantY * 0.25f * tpsFineScale) : candQY;
                int const candGap = gapForRung(*rungOf);
                int candRoot = hard.back().tick;
                if (cand.anchor && !live.empty() && !loopImpasse)
                    candRoot = std::max(hard.back().tick, tick - cand.back);
                else {
                    for (auto it = soft.rbegin(); it != soft.rend(); ++it)
                        if (it->tick <= tick - cand.back) {
                            candRoot = it->tick;
                            break;
                        }
                }
                uint32_t qBits = 0;
                std::memcpy(&qBits, &effQY, sizeof qBits);
                uint64_t rsig = KeyHash::splitmix(static_cast<uint64_t>(static_cast<uint32_t>(candRoot)) ^
                                                  (static_cast<uint64_t>(static_cast<uint32_t>(candBeam)) << 32));
                rsig = KeyHash::splitmix(rsig ^ (static_cast<uint64_t>(qBits) << 16) ^
                                         static_cast<uint64_t>(static_cast<uint32_t>(candGap)));
                if (std::find(triedRetries.begin(), triedRetries.end(), rsig) != triedRetries.end() &&
                    *rungOf + 1 < kNRungs) {
                    ++*rungOf;
                    continue;
                }
                triedRetries.push_back(rsig);
                break;
            }
            Rung const rung = kRungs[*rungOf];
            currentRung = *rungOf;
            gapNow = gapForRung(*rungOf);

            if (*rungOf >= 1) {
                float const fineX0 = lastLiveX - 2000.f;
                float const fineX1 = lastLiveX + 120.f;
                bool known = false;
                for (auto& z : fineZones)
                    if (fineX1 >= z.first && fineX0 <= z.second) {
                        z.first = std::min(z.first, fineX0);
                        z.second = std::max(z.second, fineX1);
                        known = true;
                        break;
                    }
                if (!known) {
                    fineZones.emplace_back(fineX0, fineX1);
                    if (debugOptions().check)
                        std::fprintf(stderr, "[precision] tick %d : x %.0f .. %.0f now searched with q/4\n", tick, fineX0, fineX1);
                }
            }
            ++*rungOf;

            if (rung.anchor && !live.empty() && !loopImpasse) {
                int const best = bestOf(false);
                if (best >= 0) {
                    std::vector<uint8_t> tail = tailTo(best);
                    int const want = std::max(hard.back().tick, tick - rung.back);
                    size_t const nSteps = static_cast<size_t>(want - hard.back().tick);
                    if (nSteps <= tail.size()) {
                        anchorGame = hard.back().g;
                        anchorSpan = hard.back().span;
                        for (size_t k = 0; k < nSteps && !anchorGame.died; ++k) {
                            stepTick(anchorGame, tail[k]);
                            spanReplay(anchorSpan, anchorGame);
                        }
                        if (!anchorGame.died && anchorGame.tick == want) {
                            anchorTail.assign(tail.begin(), tail.begin() + static_cast<long>(nSteps));
                            anchorTick = want;
                            Node const& ref = *live[static_cast<size_t>(best)];
                            anchorDebt = ref.debt;
                            anchorPDebt = ref.pdebt;
                            anchorAway = ref.away;
                            anchored = true;
                        }
                    }
                }
            }
            while (!soft.empty() && soft.back().tick > tick - rung.back) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
            beam = std::min(opt.maxBeamWidth, opt.beamWidth * rung.mul);
            qY = (rung.q > 0) ? (opt.quantY * tpsFineScale / static_cast<float>(1 << rung.q)) : opt.quantY;
            qV = (rung.q > 0) ? (opt.quantV * tpsFineScale / static_cast<float>(1 << rung.q)) : opt.quantV;
            applyZone(lastLiveX);
            if (anchored && debugOptions().check)
                std::fprintf(stderr,
                            "[anchor] tick %d : restart from the ancestor of the best state at tick %d (x %.0f y "
                            "%.0f), beam %d\n",
                            tick, anchorTick, anchorGame.p1.x, anchorGame.p1.y, beam);
        } else {
            bool learnedDead = false;
            {
                static bool const dbgDead = debugOptions().check != 0;
                int const bestIdx = live.empty() ? -1 : bestOf(false);
                uint8_t firstMode = 0;
                bool sameMode = true;
                bool dualAny = false;
                for (Node* p : live)
                    if (p->g) {
                        uint8_t const mode = modeBitOf(p->g->p1);
                        if (!firstMode)
                            firstMode = mode;
                        else if (mode != firstMode) {
                            sameMode = false;
                            break;
                        }
                        if (p->g->isDualMode) dualAny = true;
                    }
                int nActive = 0;
                for (auto const& portal : deadPortals)
                    if (!portal.off) ++nActive;
                bool const canLearn = !loopImpasse && sameMode && !dualAny && bestIdx >= 0 &&
                                    live[static_cast<size_t>(bestIdx)]->g && nActive < 16 &&
                                    deadLearns < kMaxDeadLearns && !start.world->platformer;
                if (!canLearn && dbgDead)
                    std::fprintf(stderr, "[maze] tick %d (x~%.0f) : nothing learned (%s)\n", tick, lastLiveX,
                                loopImpasse                    ? "loop"
                                : !sameMode                    ? "mixed modes"
                                : dualAny                      ? "dual"
                                : nActive >= 16                ? "16 portals already learned"
                                : deadLearns >= kMaxDeadLearns ? "enough tries"
                                                                : "no state");
                bool undone = false;
                if (canLearn)
                    for (auto& portal : deadPortals) {
                        bool const earlier = lastLiveX < portal.learnX - 300.f && lastLiveX >= portal.x - 900.f;
                        bool const same = std::fabs(lastLiveX - portal.learnX) < 300.f;
                        if (portal.off || !(earlier || same)) continue;
                        portal.off = true;
                        portal.refuted = true;
                        portal.offAt = deadLearns;
                        noteDeadRefuted(portal.learnX);
                        undone = true;
                        learnedDead = true;
                        popStreak = 0;
                        fromStart = false;
                        lastPopRestartTick = std::numeric_limits<int>::max();
                        if (dbgDead)
                            std::fprintf(stderr,
                                        "[maze] tick %d (x~%.0f) : avoiding portal uid %d (x %.0f) %s x %.0f where it "
                                        "was learned ; given up\n",
                                        tick, lastLiveX, portal.uid, portal.x, same ? "still dies at" : "dies before",
                                        portal.learnX);
                    }
                bool const ruledOut = deadRefutedNear(lastLiveX) >= 2;
                if (canLearn && !undone && ruledOut && dbgDead)
                    std::fprintf(stderr,
                                "[maze] tick %d (x~%.0f) : nothing learned (the portals learned for this dead end "
                                "were all needed)\n",
                                tick, lastLiveX);
                if (canLearn && !undone && !ruledOut) {
                    size_t hardIdx = hard.size() - 1;
                    while (hardIdx > 0 && tick - hard[hardIdx - 1].tick <= scaleTicks(14400)) --hardIdx;
                    std::vector<uint8_t> acts(
                            inputs.begin() + static_cast<long>(std::min(hard[hardIdx].inputsLen, inputs.size())),
                            inputs.end());
                    {
                        std::vector<uint8_t> const tl = tailTo(bestIdx);
                        acts.insert(acts.end(), tl.begin(), tl.end());
                    }
                    Game g = hard[hardIdx].g;
                    World const& world = *start.world;
                    float const fromX = g.p1.x - 200.f;
                    float const toX = lastLiveX + 400.f;
                    bool gravityCase = false;
                    {
                        size_t nDead = 0;
                        size_t nNoObj = 0;
                        for (auto const& v : killersOf)
                            for (int u : v) {
                                ++nDead;
                                if (u == 0) ++nNoObj;
                            }
                        gravityCase = nNoObj > 0 && nNoObj * 2 >= nDead && live[static_cast<size_t>(bestIdx)]->g->p1.isUpsideDown;
                    }
                    std::vector<int> modePortals;
                    for (size_t i = 0; i < world.objs.size(); ++i) {
                        Obj const& o = world.objs[i];
                        bool const candidate =
                                isGameModePortal(o.type) ||
                                (gravityCase && (o.type == InverseGravityPortal || o.type == NormalGravityPortal));
                        if (!candidate || o.rect.maxX() < fromX || o.rect.x > toX) continue;
                        if (!portalTakenBy(g, static_cast<int>(i))) modePortals.push_back(static_cast<int>(i));
                    }

                    struct Take {
                        int idx;
                        int tick;
                        float x;
                    };
                    std::vector<Take> taken;
                    std::vector<char> wasTaken(modePortals.size(), 0);
                    for (uint8_t act : acts) {
                        stepTick(g, act);
                        if (g.died) break;
                        for (size_t j = 0; j < modePortals.size(); ++j) {
                            if (wasTaken[j]) continue;
                            Obj const& o = world.objs[static_cast<size_t>(modePortals[j])];
                            if (o.rect.maxX() < g.p1.x - 150.f || o.rect.x > g.p1.x + 150.f) continue;
                            if (portalTakenBy(g, modePortals[j])) {
                                wasTaken[j] = 1;
                                taken.push_back(Take{modePortals[j], g.tick, g.p1.x});
                            }
                        }
                    }
                    int pick = -1;
                    int pickDead = -1;
                    for (size_t j = taken.size(); j-- > 0 && pick < 0;) {
                        int const uid = world.objs[static_cast<size_t>(taken[j].idx)].uid;
                        int deadIdx = -1;
                        for (size_t q = 0; q < deadPortals.size(); ++q)
                            if (deadPortals[q].uid == uid) {
                                deadIdx = static_cast<int>(q);
                                break;
                            }
                        if (deadIdx < 0)
                            pick = static_cast<int>(j);
                        else if (deadPortals[static_cast<size_t>(deadIdx)].off &&
                                !deadPortals[static_cast<size_t>(deadIdx)].refuted &&
                                deadLearns > deadPortals[static_cast<size_t>(deadIdx)].offAt) {
                            pick = static_cast<int>(j);
                            pickDead = deadIdx;
                        }
                    }
                    if (dbgDead) {
                        std::fprintf(stderr,
                                    "[maze] tick %d (x~%.0f) : layer in mode %c ; mode portals of the best path since "
                                    "tick %d :",
                                    tick, lastLiveX, modeCharOf(live[static_cast<size_t>(bestIdx)]->g->p1),
                                    hard[hardIdx].tick);
                        for (auto const& take : taken)
                            std::fprintf(stderr, " %d(x %.0f, t %d)", world.objs[static_cast<size_t>(take.idx)].uid,
                                        take.x, take.tick);
                        std::fprintf(stderr, "\n");
                    }
                    if (pick >= 0 && taken[static_cast<size_t>(pick)].tick > hard.front().tick) {
                        Take const& take = taken[static_cast<size_t>(pick)];
                        Obj const& o = world.objs[static_cast<size_t>(take.idx)];
                        if (pickDead >= 0) {
                            deadPortals[static_cast<size_t>(pickDead)].off = false;
                            deadPortals[static_cast<size_t>(pickDead)].tick = take.tick;
                            deadPortals[static_cast<size_t>(pickDead)].learnX = lastLiveX;
                        } else
                            deadPortals.push_back(DeadPortal{o.uid, take.idx, o.rect.midX(), take.tick, false, 0, lastLiveX, false});
                        ++deadLearns;
                        learnedDead = true;
                        popBeforeTick = take.tick - scaleTicks(240);
                        popStreak = 0;
                        fromStart = false;
                        lastPopRestartTick = std::numeric_limits<int>::max();
                        if (dbgDead)
                            std::fprintf(
                                    stderr,
                                    "[maze] tick %d (x~%.0f) : portal uid %d (x %.0f y %.0f, taken at tick %d) leads "
                                    "to a dead end - a lineage taking it dies ; restart from before tick %d\n",
                                    tick, lastLiveX, o.uid, o.x, o.y, take.tick, take.tick - scaleTicks(240));
                    }
                }
                if (!learnedDead && !deadPortals.empty()) {
                    size_t nDead = 0;
                    size_t nDeadP = 0;
                    for (auto const& v : killersOf)
                        for (int u : v) {
                            ++nDead;
                            if (u == kDeadPortalKiller) ++nDeadP;
                        }
                    if (nDeadP > 0 && nDeadP * 2 >= nDead)
                        for (auto& portal : deadPortals) {
                            if (portal.off || !(portal.x >= lastLiveX - 600.f && portal.x <= lastLiveX + 120.f))
                                continue;
                            portal.off = true;
                            portal.offAt = deadLearns;
                            if (dbgDead)
                                std::fprintf(stderr, "[maze] tick %d (x~%.0f) : learned portal uid %d cannot be avoided ; given up\n", tick, lastLiveX, portal.uid);
                        }
                }
            }

            int nPops = 1 << std::min(popStreak, 4);
            int const wantPops = nPops;
            int hardPopped = 0;
            noSoftBefore = std::max(noSoftBefore, trapSoftFrom >= 0 ? std::min(tick + 1, trapSoftFrom) : tick + 1);
            trapSoftFrom = -1;

            auto restartTick = [&] { return soft.empty() ? hard.back().tick : soft.back().tick; };

            auto popOne = [&] {
                if (!soft.empty()) {
                    soft.pop_back();
                    ++res.stats.softRestarts;
                    return true;
                }
                if (hard.size() > 1) {
                    hard.pop_back();
                    ++res.stats.hardPops;
                    ++hardPopped;
                    return true;
                }
                return false;
            };
            while (nPops > 0 && popOne()) --nPops;
            if (popBeforeTick != std::numeric_limits<int>::max()) {
                while (restartTick() > popBeforeTick && popOne()) {}
                popBeforeTick = std::numeric_limits<int>::max();
            }
            while (restartTick() >= lastPopRestartTick && popOne()) {}
            lastPopRestartTick = restartTick();
            bool const poppedHard = hardPopped > 0;
            if (poppedHard) {
                inputs.resize(hard.back().inputsLen);
                if (opt.onPrefix) opt.onPrefix(inputs);
                if (chkLevel() >= 2) {
                    Game replay = start;
                    for (uint8_t act : inputs) stepTick(replay, act);
                    std::fprintf(stderr, "[check] back off : %d hard points removed, inputs %zu -> (%.3f,%.3f) tick %d, hard point (%.3f,%.3f) tick %d\n", hardPopped, inputs.size(), replay.p1.x, replay.p1.y, replay.tick, hard.back().g.p1.x, hard.back().g.p1.y, hard.back().tick);
                }
            }
            if (nPops == wantPops && !learnedDead) {
                finalResult = finish(-1, false, "no path found (tick " + std::to_string(tick) + ")");
                return Flow::Return;
            }
            fromStart = !learnedDead && soft.empty() && hard.size() <= 1;
            ++popStreak;
            tieSalt = KeyHash::splitmix(tieSalt + 0x9e3779b97f4a7c15ull);
            beam = std::min(opt.maxBeamWidth, opt.beamWidth * 16);
            if (loopImpasse) beam = opt.beamWidth;
            qY = opt.quantY;
            qV = opt.quantV;
            gapNow = basePressGap;
            currentRung = 0;
        }
        return Flow::Next;
    }

    // moves the search back to the restart tick
    auto SearchRun::restartTick() -> Flow {
        widenedAtTick = tick;
        spotTick = tick;
        spotX = std::max(spotX, lastLiveX);
        capFar(anchored ? anchorTick : (soft.empty() ? hard.back().tick : soft.back().tick));
        if (anchored)
            restartFromMany({Root{&anchorGame, &anchorTail, anchorDebt, anchorPDebt, anchorAway, anchorSpan}}, anchorTick);
        else if (!soft.empty())
            restartFromSoft(soft.back());
        else
            restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
        tick = rootTick;
        ladderRoot = rootTick;
        lastPublishCheck = tick;
        lastSoft = tick;
        return Flow::Continue;
    }

    // true if the toggle orb is part of a learned dead choice
    auto SearchRun::inDeadChoice(int idx) const -> bool {
        for (auto const& choice : deadChoices)
            if (!choice.off && std::find(choice.orbs.begin(), choice.orbs.end(), idx) != choice.orbs.end()) return true;
        return false;
    }
}
