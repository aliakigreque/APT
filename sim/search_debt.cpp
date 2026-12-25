// Portal debt: when the lowest debt of the layer rises, a portal was just missed and the search tries again
// from before it, climbing a ladder of wider tries.

#include "search_internal.hpp"

namespace ap::sim {
    // when the lowest portal debt of the layer rises, a portal was just missed: restarts from before it, trying a forced flying exit or a must-take orb first
    auto SearchRun::checkDebtRise() -> Flow {
        if (!liveNext.empty() && opt.missedSpeedCost > 0) {
            measureDebt();
            onDebtRise();
            if (Flow const flow = keepDebtLevel(); flow != Flow::Next) return flow;
        }
        return Flow::Next;
    }

    // lowest portal debt of the next layer, with and without the part owed to plain portals
    auto SearchRun::measureDebt() -> void {
        minDebt = std::numeric_limits<int>::max();
        minSDebt = std::numeric_limits<int>::max();
        for (Node* p : liveNext) {
            minDebt = std::min(minDebt, p->debt);
            minSDebt = std::min(minSDebt, p->debt - p->pdebt);
        }
        portalOnly = prevMinSDebt >= 0 && minSDebt <= prevMinSDebt;
        restarted = false;
        flyExitTry = false;
        mtTry = false;
    }

    // the lowest debt rose since the last tick: a portal was missed, so tries again from before it
    auto SearchRun::onDebtRise() -> void {
        if (prevMinDebt >= 0 && minDebt > prevMinDebt) {
            lastDebtRiseTick = tick;
            calmTicks = 0;
            markNoRolloutNear(tick, lastLiveX);
            findMissedPortal();
            tryFlyExit();
            checkNominalBeam();
            restartBeforeMiss();
        }
    }

    // checks that a state of the old lowest debt is the parent of a state whose debt rose
    auto SearchRun::findMissedPortal() -> void {
        missed = false;
        for (Node* p : liveNext) {
            if (p->debt <= prevMinDebt || p->parent < 0 || static_cast<size_t>(p->parent) >= live.size()) continue;
            if (p->outJust) continue;
            if (live[static_cast<size_t>(p->parent)]->debt == prevMinDebt) {
                missed = true;
                break;
            }
        }
    }

    // the miss is a flying exit: retries it as a forced exit, once per spot (flyExitTries)
    auto SearchRun::tryFlyExit() -> void {
        if (missed && opt.flyExitTries && !liveNext.empty()) {
            bool fly = false;
            int flyCluster = 0;
            float flyPassX = 0.f;
            for (Node* p : liveNext) {
                if (fly) break;
                if (p->debt <= prevMinDebt || p->parent < 0 || static_cast<size_t>(p->parent) >= live.size() || !p->g)
                    continue;
                if (live[static_cast<size_t>(p->parent)]->debt != prevMinDebt || p->outJust) continue;
                Player const& player = p->g->p1;
                if (!(player.isShip || player.isBird || player.isDart || player.isSwing) || !(p->debtX0 < 0.f))
                    continue;
                float const missX = -p->debtX0;
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(),
                                        std::make_pair(missX - 0.5f, -(1 << 30)));
                for (; it != cues.passX.end() && it->first <= missX + 0.5f && !fly; ++it)
                    for (int m : clusterOf(cues, it->second).members)
                        if (flyExitType(player, p->g->world->objs[static_cast<size_t>(m)].type)) {
                            fly = true;
                            flyCluster = it->second;
                            flyPassX = it->first;
                            break;
                        }
            }
            if (fly) {
                bool tried = false;
                for (auto const& e : pdebtSpots)
                    if (std::abs(e.first - tick) <= scaleTicks(60)) {
                        tried = true;
                        break;
                    }
                if (!tried && flyTriesExhausted(lastLiveX)) tried = true;
                if (!tried) {
                    {
                        bool known = false;
                        for (auto const& mt : mustTakes)
                            if (mt.cluster == flyCluster) {
                                known = true;
                                break;
                            }
                        if (!known) {
                            mustTakes.push_back(MustTake{flyCluster, flyPassX, flyPassX + 900.f});
                            mtTry = true;
                        }
                    }
                    missed = false;
                    flyExitTry = true;
                    if (debugOptions().check)
                        std::fprintf(stderr, "[flying] tick %d (x~%.0f) : flying mode exit missed by the whole beam (x %.0f) ; one try\n", tick, lastLiveX, liveNext[0]->debtX0 < 0.f ? -liveNext[0]->debtX0 : liveNext[0]->debtX0);
                }
            }
        }
    }

    // a miss right after a beam reduction climbs smoothly via scoutZones (live mode keeps nominal fallback)
    auto SearchRun::checkNominalBeam() -> void {
        nominal = false;
        if (!missed && lastReducedTick >= tick - scaleTicks(240) && tick >= noReduceUntil &&
            (!opt.playedTicks || liveTryAllowed(effFrom(scaleTicks(240))))) {
            if (!opt.playedTicks) {
                int const zFloor = scoutZoneFloor(lastLiveX);
                int const targetMid = std::min(opt.beamWidth, 64);
                nominal = (lastBeamEff < targetMid && targetMid > zFloor) ||
                          (lastBeamEff < opt.beamWidth && opt.beamWidth > zFloor);
                return;
            }
            nominal = true;
            for (int spot : nominalSpots)
                if (std::abs(spot - tick) <= scaleTicks(48)) {
                    nominal = false;
                    break;
                }
        }
    }

    // restarts from before the missed portal, wider each time the same spot fails
    auto SearchRun::restartBeforeMiss() -> void {
        if (nominal) {
            int nextFloor = opt.beamWidth;
            if (!opt.playedTicks) {
                int const zFloor = scoutZoneFloor(lastLiveX);
                int const targetMid = std::min(opt.beamWidth, 64);
                nextFloor = (lastBeamEff < targetMid && targetMid > zFloor) ? targetMid : opt.beamWidth;
                if (nextFloor < opt.beamWidth) {
                    raiseScoutZone(lastLiveX - 900.f, lastLiveX + 300.f, nextFloor);
                } else {
                    raiseScoutZone(lastLiveX - 1200.f, lastLiveX + 450.f, opt.beamWidth);
                    noAdaptZones.emplace_back(lastLiveX - 1200.f, lastLiveX + 600.f);
                    noReduceUntil = tick + scaleTicks(120);
                    calmTicks = 0;
                }
            } else {
                nominalSpots.push_back(tick);
                noReduceUntil = tick + scaleTicks(480);
                noAdaptZones.emplace_back(lastLiveX - 1200.f, lastLiveX + 600.f);
                calmTicks = 0;
            }
            if (debugOptions().check)
                std::fprintf(stderr, "[debt] tick %d (x~%.0f) : wanted path lost under a reduced beam %d (debt %d -> %d) ; local floor -> %d\n",
                             tick, lastLiveX, lastBeamEff, prevMinDebt, minDebt, nextFloor);
            while (!soft.empty() && soft.back().tick > tick - scaleTicks(240)) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
            widenedAtTick = tick;
            spotTick = tick;
            spotX = std::max(spotX, lastLiveX);
            for (auto& b : nextBuckets)
                for (auto& node : b) node.kept = false;
            releaseUnkept(nextBuckets);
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
            restarted = true;
        } else if (!missed) {
            findDebtRung();
            skipDebtRungs();
            limitLiveDebtTries();
            forceFlyExit();
            restartAtDebtRung();
        } else if (debugOptions().check)
            std::fprintf(stderr, "[debt] tick %d (x~%.0f) : cluster out of reach, debt %d accepted\n", tick, lastLiveX, minDebt);
    }

    auto SearchRun::effFrom(int back) -> int {
        for (auto it = soft.rbegin(); it != soft.rend(); ++it)
            if (it->tick <= tick - back) return it->tick;
        return hard.back().tick;
    }

    auto SearchRun::effBeam(Rung const& rung, int from) -> int {
        int width = std::min(opt.maxBeamWidth, opt.beamWidth * rung.mul);
        if (opt.playedTicks) {
            int const window = std::max(scaleTicks(240), tick - from);
            width = std::min(width, opt.beamWidth * std::max(4, (fourSeconds * 4) / window));
        }
        return width;
    }

    // in live mode, a miss right after a beam reduction is retried at the nominal beam
    auto SearchRun::liveTryAllowed(int from) -> bool {
        if (!opt.playedTicks) return true;
        int const lead = from - opt.playedTicks->load(std::memory_order_relaxed);
        return lead >= liveRungLead && 2 * (tick - from) <= lead;
    }

    // skips the rungs that would not change anything, and accepts the debt without a try when only touch
    auto SearchRun::skipRung(int k) -> bool {
        if (ladder[k].anchor) return true;
        if (!liveTryAllowed(effFrom(ladder[k].back))) return true;
        float const missX = missedClustersX();
        int const missBucket = missX < 1e29f ? static_cast<int>(std::floor(missX / 120.f)) : -1;
        if (!portalOnly) {
            if (opt.playedTicks) {
                for (int j = 0; j < k; ++j)
                    if (!ladder[j].anchor && ladder[j].back > ladder[k].back) return true;
            }
            int const from = effFrom(ladder[k].back);
            int const width = (opt.playedTicks ? effBeam(ladder[k], from)
                                               : std::min(opt.maxBeamWidth, opt.beamWidth * std::min(ladder[k].mul, 4)));
            for (auto const& tried : debtTried) {
                bool const sameCluster = (missBucket >= 0 && tried.missBucket == missBucket) ||
                                         std::abs(tried.spot - tick) <= scaleTicks(480);
                if (sameCluster && tried.from <= from && tried.beam >= width && tried.q >= ladder[k].q)
                    return true;
            }
        }
        return false;
    }

    // the rung reached at this spot, counted apart for misses of plain portals
    auto SearchRun::findDebtRung() -> void {
        debtRungOf = nullptr;
        if (portalOnly) {
            for (auto& e : pdebtSpots)
                if (std::abs(e.first - tick) <= scaleTicks(60)) {
                    debtRungOf = &e.second;
                    break;
                }
            if (!debtRungOf) {
                pdebtSpots.emplace_back(tick, 0);
                debtRungOf = &pdebtSpots.back().second;
            }
        } else
            for (auto& e : debtSpots)
                if (std::abs(e.first - tick) <= scaleTicks(480)) {
                    debtRungOf = &e.second;
                    break;
                }
        if (!debtRungOf) {
            int startRung = 0;
            for (auto const& e : spotRungs)
                if (std::abs(e.first - tick) <= scaleTicks(480)) startRung = std::max(startRung, e.second);
            if (startRung >= 6) startRung = kNLadder;
            debtSpots.emplace_back(tick, startRung);
            debtRungOf = &debtSpots.back().second;
            debtTickMark = -1;
        }
    }

    // skips the rungs that would not change anything, and accepts the debt without a try when only touch
    // triggers were missed or the flying exit tries already failed here
    auto SearchRun::skipDebtRungs() -> void {
        while (*debtRungOf < kNLadder && skipRung(*debtRungOf)) ++*debtRungOf;
        touchOnlyDebt = false;
        {
            auto isExtraAt = [&](float x) {
                float const absX = std::fabs(x);
                auto it =
                        std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(absX - 0.5f, -(1 << 30)));
                bool any = false;
                bool extra = true;
                for (; it != cues.passX.end() && it->first <= absX + 0.5f; ++it) {
                    any = true;
                    if (it->second >= 0) extra = false;
                }
                return any && extra;
            };
            int nSurv = 0;
            bool allExtra = true;
            for (Node* p : liveNext) {
                if (p->debt != minDebt || p->debtX0 == 0.f) continue;
                ++nSurv;
                if (!isExtraAt(p->debtX0) || (p->debtX1 != 0.f && !isExtraAt(p->debtX1))) {
                    allExtra = false;
                    break;
                }
            }
            touchOnlyDebt = portalOnly && nSurv > 0 && allExtra;
        }
        flyDebt = (flyExitTry || (opt.flyExitTries && !liveNext.empty() && liveNext[0]->g &&
                                (liveNext[0]->g->p1.isDart || liveNext[0]->g->p1.isShip ||
                                liveNext[0]->g->p1.isBird || liveNext[0]->g->p1.isSwing)));
        if (portalOnly && *debtRungOf > (flyDebt ? 2 : 0)) *debtRungOf = kNLadder;
        // For non-forced speed/mixed debt misses, cap retries at beam x4 (rung <= 2) once learned height was attempted,
        // avoiding runaway beam x16 (3200+) explosions on unavoidable portal debt cascades.
        if (!portalOnly && !mtTry && *debtRungOf >= 3) *debtRungOf = kNLadder;
        if (!portalOnly && *debtRungOf >= 6) *debtRungOf = kNLadder;
        // Memoized unavoidable debt cluster: if the missed cluster was already accepted, accept immediately.
        if (*debtRungOf < kNLadder && !acceptedDebtClusters.empty()) {
            float const missX = missedClustersX();
            int const missBucket = missX < 1e29f ? static_cast<int>(std::floor(missX / 120.f)) : -1;
            if (missBucket >= 0 && std::find(acceptedDebtClusters.begin(), acceptedDebtClusters.end(), missBucket) !=
                                          acceptedDebtClusters.end()) {
                if (debugOptions().check)
                    std::fprintf(stderr, "[debt] tick %d (x~%.0f) : cluster bucket %d already accepted ; skipping retry\n",
                                 tick, lastLiveX, missBucket);
                *debtRungOf = kNLadder;
            }
        }
        if (touchOnlyDebt && opt.playedTicks) {
            if (*debtRungOf < kNLadder && debugOptions().check)
                std::fprintf(
                        stderr,
                        "[debt] tick %d (x~%.0f) : only touch triggers to touch ; debt accepted without a try (live)\n",
                        tick, lastLiveX);
            *debtRungOf = kNLadder;
        }
        if (portalOnly && flyDebt && *debtRungOf < kNLadder && flyTriesExhausted(lastLiveX)) {
            if (debugOptions().check)
                std::fprintf(stderr, "[flying] tick %d (x~%.0f) : exit tries already failed in this zone ; debt accepted without a try\n", tick, lastLiveX);
            *debtRungOf = kNLadder;
        }
    }

    // live mode: no try for a plain portal miss when the search is short on time or close to the player
    auto SearchRun::limitLiveDebtTries() -> void {
        if (portalOnly && *debtRungOf < kNLadder) {
            double const elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
            bool waveExit = flyDebt;
            if (!waveExit && !liveNext.empty() && liveNext[0]->g && liveNext[0]->g->p1.isDart) {
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(lastLiveX - 900.f, -(1 << 30)));
                for (; it != cues.passX.end() && it->first <= lastLiveX + 1.f; ++it)
                    if (clusterOf(cues, it->second).modeOut) {
                        waveExit = true;
                        break;
                    }
            }
            if (!waveExit && opt.playedTicks && elapsed > 2.0 &&
                static_cast<double>(tick - res.startTick) < 480.0 * tpsScale * elapsed)
                *debtRungOf = kNLadder;
            if (opt.playedTicks && tick - opt.playedTicks->load(std::memory_order_relaxed) < scaleTicks(480))
                *debtRungOf = kNLadder;
        }
    }

    // on the first rung, a missed flying exit becomes a forced exit (must take) for the try
    auto SearchRun::forceFlyExit() -> void {
        if (portalOnly && *debtRungOf == 0 && !start.world->platformer) {
            float forcedX = 0.f;
            for (Node* p : liveNext) {
                if (p->debt != minDebt || !p->g || !(p->debtX0 < 0.f)) continue;
                Player const& player = p->g->p1;
                if (!(player.isShip || player.isBird || player.isDart || player.isSwing)) continue;
                float const missX = -p->debtX0;
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(missX - 0.5f, -(1 << 30)));
                for (; it != cues.passX.end() && it->first <= missX + 0.5f; ++it) {
                    bool isExit = false;
                    for (int m : clusterOf(cues, it->second).members)
                        if (flyExitType(player, p->g->world->objs[static_cast<size_t>(m)].type)) {
                            isExit = true;
                            break;
                        }
                    if (!isExit) continue;
                    bool known = false;
                    for (auto const& mustTake : mustTakes)
                        if (mustTake.cluster == it->second) {
                            known = true;
                            break;
                        }
                    if (!known) {
                        mustTakes.push_back(MustTake{it->second, it->first, it->first + 900.f});
                        forcedX = it->first;
                        mtTry = true;
                    }
                    break;
                }
                if (forcedX != 0.f) break;
            }
            if (forcedX != 0.f && debugOptions().check)
                std::fprintf(stderr, "[flying] tick %d (x~%.0f) : flying mode exit (x %.0f) forced during the try\n", tick, lastLiveX, forcedX);
        }
    }

    constexpr float kLearnSpan = 1500.f;

    // climbs one rung and restarts from its restart point with its beam
    auto SearchRun::restartAtDebtRung() -> void {
        if (!restarted && *debtRungOf < kNLadder && learnSpeedAttract()) {
            if (debugOptions().check)
                std::fprintf(stderr, "[debt] tick %d (x~%.0f) : debt %d -> %d ; back %d ticks with the learned height, normal beam\n", tick, lastLiveX, prevMinDebt, minDebt, learnedBack);
            if (debtTickMark < 0) debtTickMark = simulated.load();
            ++res.stats.widenings;
            float const beforeX = missedClustersX() - 400.f;
            while (!soft.empty() && (soft.back().tick > tick - learnedBack || soft.back().states[0].g.p1.x > beforeX)) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
            beam = opt.beamWidth;
            qY = opt.quantY;
            qV = opt.quantV;
            gapNow = basePressGap;
            currentRung = 0;
            for (auto& b : nextBuckets)
                for (auto& node : b) node.kept = false;
            releaseUnkept(nextBuckets);
            if (!soft.empty())
                restartFromSoft(soft.back());
            else
                restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
            tick = rootTick;
            lastPublishCheck = tick;
            lastSoft = tick;
            prevMinDebt = -1;
            prevMinSDebt = -1;
            restarted = true;
            return;
        }
        if (!restarted && *debtRungOf < kNLadder) {
            Rung const rung = ladder[*debtRungOf];
            currentRung = *debtRungOf;
            gapNow = gapForRung(*debtRungOf);
            ++*debtRungOf;
            ++res.stats.widenings;
            ++res.stats.debtRungs;
            if (debtTickMark < 0) debtTickMark = simulated.load();
            if (debugOptions().check)
                std::fprintf(stderr, "[debt] tick %d (x~%.0f) : no state left on the wanted path (debt %d -> %d) ; back %d ticks, beam x%d, q/%d\n", tick, lastLiveX, prevMinDebt, minDebt, rung.back, rung.mul, 1 << rung.q);
            if (debugOptions().check) {
                std::fprintf(stderr, "    survivors (debt %d) : missed clusters", minDebt);
                int shownN = 0;
                std::vector<std::pair<float, float>> seenX;
                for (Node* p : liveNext) {
                    if (p->debt != minDebt || shownN >= 6) continue;
                    std::pair<float, float> const debtXs{p->debtX0, p->debtX1};
                    if (std::find(seenX.begin(), seenX.end(), debtXs) != seenX.end()) continue;
                    seenX.push_back(debtXs);
                    ++shownN;
                    std::fprintf(stderr, " [%.0f %.0f]", p->debtX1, p->debtX0);
                }
                std::fprintf(stderr, " (negative: mode portal) ; speed %.3f\n", liveNext.empty() || !liveNext[0]->g ? 0.0 : static_cast<double>(liveNext[0]->g->p1.playerSpeed));
                for (auto const& xs : seenX) {
                    float const absX = std::fabs(xs.first);
                    auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(absX - 0.5f, -(1 << 30)));
                    for (; it != cues.passX.end() && it->first <= absX + 0.5f; ++it) {
                        std::fprintf(stderr, "      cluster at x %.0f :", it->first);
                        int shownM = 0;
                        for (int m : clusterOf(cues, it->second).members) {
                            if (shownM++ >= 8) break;
                            Obj const& o = start.world->objs[static_cast<size_t>(m)];
                            std::fprintf(stderr, " uid %d id %d (%.0f, %.0f)", o.uid, o.id, o.x, o.y);
                        }
                        std::fprintf(stderr, "\n");
                    }
                }
            }
            float const missX = missedClustersX();
            int const missBucket = missX < 1e29f ? static_cast<int>(std::floor(missX / 120.f)) : -1;
            if (missBucket >= 0 && std::find(learnedDebtClusters.begin(), learnedDebtClusters.end(), missBucket) ==
                                         learnedDebtClusters.end())
                learnedDebtClusters.push_back(missBucket);
            float const beforeX = missX - 400.f;
            while (!soft.empty() && (soft.back().tick > tick - rung.back || soft.back().states[0].g.p1.x > beforeX)) {
                soft.pop_back();
                ++res.stats.softRestarts;
            }
            int const from = soft.empty() ? hard.back().tick : soft.back().tick;
            beam = (opt.playedTicks && !portalOnly) ? effBeam(rung, from)
                                                    : std::min(opt.maxBeamWidth,
                                                               opt.beamWidth * ((!portalOnly && !mtTry)
                                                                                        ? std::min(rung.mul, 4)
                                                                                        : rung.mul));
            if (mtTry && portalOnly) beam = std::min(beam, opt.beamWidth * 2);
            if (!portalOnly) debtTried.push_back(DebtTry{tick, from, beam, rung.q, missBucket});
            qY = (rung.q > 0) ? (opt.quantY * tpsFineScale / static_cast<float>(1 << rung.q)) : opt.quantY;
            qV = (rung.q > 0) ? (opt.quantV * tpsFineScale / static_cast<float>(1 << rung.q)) : opt.quantV;
            applyZone(lastLiveX);
            widenedAtTick = tick;
            spotTick = tick;
            spotX = std::max(spotX, lastLiveX);
            for (auto& b : nextBuckets)
                for (auto& node : b) node.kept = false;
            releaseUnkept(nextBuckets);
            capFar(from);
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
            restarted = true;
        } else if (!restarted) {
            ++res.stats.debtAccepted;
            float const missX = missedClustersX();
            int const missBucket = missX < 1e29f ? static_cast<int>(std::floor(missX / 120.f)) : -1;
            if (missBucket >= 0 && std::find(acceptedDebtClusters.begin(), acceptedDebtClusters.end(), missBucket) ==
                                         acceptedDebtClusters.end())
                acceptedDebtClusters.push_back(missBucket);
            bool const debtWasTried = debtTickMark >= 0;
            if (debtTickMark >= 0) {
                res.stats.debtTicks += simulated.load() - debtTickMark;
                debtTickMark = -1;
            }
            if (flyDebt && portalOnly && debtWasTried) flyTryFails.push_back(lastLiveX);
            usedUpTick = tick;
            if (debugOptions().check)
                std::fprintf(stderr, "[debt] tick %d (x~%.0f) : debt %d accepted (ladder used up)\n", tick, lastLiveX, minDebt);
        }
    }

    // returns the left x of the clusters missed by the survivors
    auto SearchRun::missedClustersX() -> float { return missedClustersXOf(liveNext, minDebt); }

    // returns the left x of the clusters missed by the survivors of a layer with a given debt
    auto SearchRun::missedClustersXOf(std::vector<Node*> const& layer, int debt) -> float {
        float minX = 1e30f;
        for (Node* p : layer) {
            if (p->debt != debt) continue;
            for (float const debtX : {p->debtX0, p->debtX1}) {
                float const absX = std::fabs(debtX);
                if (!(absX > 0.f) || absX < lastLiveX - kLearnSpan) continue;
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(absX - 0.5f, -(1 << 30)));
                for (; it != cues.passX.end() && it->first <= absX + 0.5f; ++it) {
                    World::PortalCluster const& cluster = clusterOf(cues, it->second);
                    for (int m : cluster.members) minX = std::min(minX, start.world->objs[static_cast<size_t>(m)].rect.x);
                }
            }
        }
        return minX;
    }

    // learns the recently missed speed portals as heights to reach
    auto SearchRun::learnSpeedAttract() -> bool { return learnSpeedAttractFrom(liveNext, minDebt, lastLiveX - kLearnSpan); }

    // learns the clusters missed by a layer as heights to reach
    auto SearchRun::learnSpeedAttractFrom(std::vector<Node*> const& layer, int debt, float fromX) -> bool {
        bool learned = false;
        for (Node* p : layer) {
            if (p->debt != debt) continue;
            for (float const debtX : {p->debtX0, p->debtX1}) {
                float const absX = std::fabs(debtX);
                if (!(absX > 0.f)) continue;
                if (absX < fromX) continue;
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(absX - 0.5f, -(1 << 30)));
                for (; it != cues.passX.end() && it->first <= absX + 0.5f; ++it) {
                    if (std::find(speedAttracts.begin(), speedAttracts.end(), it->second) != speedAttracts.end()) continue;
                    World::PortalCluster const& cluster = clusterOf(cues, it->second);
                    Attract target{};
                    if (cluster.dyn) {
                        MissRect rect{};
                        bool found = false;
                        {
                            for (auto const& e : missRects)
                                if (e.cluster == it->second) {
                                    rect = e;
                                    found = true;
                                    break;
                                }
                        }
                        if (!found || rect.n <= 0) continue;
                        int best = 0;
                        auto dist = [&](int j) { return std::fabs((rect.yLo[j] + rect.yHi[j]) * 0.5f - rect.playerY); };
                        for (int k = 1; k < rect.n; ++k)
                            if (dist(k) < dist(best)) best = k;
                        target = Attract{rect.x[best], rect.yLo[best], rect.yHi[best], true};
                    } else {
                        float left = 1e30f;
                        for (int m : cluster.members) left = std::min(left, start.world->objs[static_cast<size_t>(m)].rect.x);
                        if (!(left < 1e29f)) continue;
                        target = Attract{left, cluster.yLo, cluster.yHi, true};
                    }
                    speedAttracts.push_back(it->second);
                    bool replaced = false;
                    for (auto const& e : predictedAttracts) {
                        if (e.first != it->second || e.second >= cues.attract.size()) continue;
                        if (!replaced)
                            cues.attract[e.second] = target;
                        else
                            cues.attract[e.second] = Attract{-1e30f, 0.f, 0.f, false};
                        replaced = true;
                    }
                    if (!replaced) cues.attract.push_back(target);
                    learned = true;
                    if (debugOptions().check)
                        std::fprintf(stderr, "[speed] tick %d (x~%.0f) : %s cluster at x %.0f missed by the beam ; (x %.0f, y %.0f..%.0f) is learned as a height to reach\n",
                                    tick, lastLiveX, cluster.dyn ? "moving" : "fixed", it->first, target.x, target.yLo, target.yHi);
                }
            }
        }
        return learned;
    }

    // learns the speed portals missed before a dead end and restarts
    auto SearchRun::learnSpeedAtDeadEnd() -> Flow {
        if (live.empty() || !opt.missedPortalCost || tick - usedUpTick > scaleTicks(300)) return Flow::Next;
        int debt = std::numeric_limits<int>::max();
        for (Node* node : live) debt = std::min(debt, node->debt);
        if (debt <= 0 || debt == std::numeric_limits<int>::max()) return Flow::Next;
        std::vector<Node*> layer;
        for (Node* node : live)
            if (node->debt == debt) layer.push_back(node);
        float const beforeX = missedClustersXOf(layer, debt) - 400.f;
        if (!learnSpeedAttractFrom(layer, debt, lastLiveX - kLearnSpan)) return Flow::Next;
        if (debugOptions().check)
            std::fprintf(stderr, "[speed] tick %d (x~%.0f) : dead end after a missed speed portal ; back %d ticks with the learned height, normal beam\n", tick, lastLiveX, learnedBack);
        ++res.stats.widenings;
        while (!soft.empty() && (soft.back().tick > tick - learnedBack || soft.back().states[0].g.p1.x > beforeX)) {
            soft.pop_back();
            ++res.stats.softRestarts;
        }
        beam = opt.beamWidth;
        qY = opt.quantY;
        qV = opt.quantV;
        gapNow = basePressGap;
        currentRung = 0;
        if (!soft.empty())
            restartFromSoft(soft.back());
        else
            restartFrom(hard.back().g, hard.back().tick, {}, hard.back().span);
        tick = rootTick;
        lastPublishCheck = tick;
        lastSoft = tick;
        prevMinDebt = -1;
        prevMinSDebt = -1;
        return Flow::Continue;
    }

    auto SearchRun::predictMovingPortals() -> void {
        constexpr float kPredictAt = 900.f;
        int const kMaxAhead = scaleTicks(600);
        if (opt.missedPortalCost <= 0 || live.empty() || !start.trig.on) return;
        int const bestIdx = bestOf(false);
        if (bestIdx < 0 || !live[static_cast<size_t>(bestIdx)]->g) return;
        Game& g = *live[static_cast<size_t>(bestIdx)]->g;
        float const px = g.p1.x;
        float const vx = g.tick == predictPrevTick + 1 ? px - predictPrevX : 0.f;
        predictPrevTick = g.tick;
        predictPrevX = px;
        if (!(vx > 0.5f)) return;
        auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(), std::make_pair(px, -(1 << 30)));
        for (; it != cues.passX.end() && it->first <= px + kPredictAt; ++it) {
            if (it->second < 0) continue;
            World::PortalCluster const& cluster = clusterOf(cues, it->second);
            if (!cluster.dyn || !cluster.speed) continue;
            if (std::find(speedAttracts.begin(), speedAttracts.end(), it->second) != speedAttracts.end()) continue;
            if (std::find_if(predictedAttracts.begin(), predictedAttracts.end(), [&](auto const& e) { return e.first == it->second; }) != predictedAttracts.end()) continue;
            float frontX = 1e30f;
            for (int m : cluster.members)
                if (!g.obj(m).disabled()) frontX = std::min(frontX, g.obj(m).getObjectRect().x);
            if (!(frontX < 1e29f)) continue;
            Game ahead = g;
            ahead.noclip = true;
            int steps = 0;
            for (; steps < kMaxAhead && px + vx * static_cast<float>(steps) < frontX && !ahead.completed; ++steps) {
                stepTick(ahead, 0);
                frontX = 1e30f;
                for (int m : cluster.members)
                    if (!ahead.obj(m).disabled()) frontX = std::min(frontX, ahead.obj(m).getObjectRect().x);
            }
            size_t const first = cues.attract.size();
            if (steps < kMaxAhead)
                for (int m : cluster.members) {
                    GObj const o = ahead.obj(m);
                    if (o.disabled()) continue;
                    Rect const rect = o.getObjectRect();
                    cues.attract.push_back(Attract{rect.x, rect.y, rect.y + rect.h, true});
                    if (debugOptions().check)
                        std::fprintf(stderr, "[speed] tick %d (x~%.0f) : moving speed portal (uid %d) expected at x %.0f y %.0f..%.0f in %d ticks ; set as a height to reach\n",
                                    g.tick, px, o.o->uid, rect.x, rect.y, rect.y + rect.h, steps);
                }
            for (size_t k = first; k < cues.attract.size(); ++k) predictedAttracts.emplace_back(it->second, k);
            if (first == cues.attract.size()) predictedAttracts.emplace_back(it->second, std::numeric_limits<size_t>::max());
        }
    }

    // remembers the debt levels for the next tick (unless the search restarted)
    auto SearchRun::keepDebtLevel() -> Flow {
        if (restarted) return Flow::Continue;
        prevMinDebt = minDebt;
        prevMinSDebt = minSDebt;
        return Flow::Next;
    }

    // a dead end inside the zone of a forced exit lifts that exit
    auto SearchRun::liftMustTakes() -> void {
        if (liveNext.empty() && !mustTakes.empty()) {
            size_t const nBefore = mustTakes.size();
            mustTakes.erase(std::remove_if(mustTakes.begin(), mustTakes.end(), [&](MustTake const& mustTake) {
                return lastLiveX >= mustTake.passX - 600.f && lastLiveX <= mustTake.x1;
            }),
                            mustTakes.end());
            if (mustTakes.size() != nBefore) flyTryFails.push_back(lastLiveX);
            if (mustTakes.size() != nBefore && debugOptions().check)
                std::fprintf(stderr, "[flying] tick %d (x~%.0f) : dead end in the zone of a forced exit ; exit lifted\n", tick, lastLiveX);
        }
    }

}
