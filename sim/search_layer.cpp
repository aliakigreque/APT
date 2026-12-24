// The stages of one tick around the expansion: stop checks, layer setup, merging and sorting the children, beam width and pruning, tracking and moving to the next tick.

#include "search_internal.hpp"

#include <cstring>

namespace ap::sim {
    // stops when the caller cancels; in live mode, also takes back the unplayed path when the player loses an attempt
    auto SearchRun::checkCancelled() -> Flow {
        if (cancel && cancel->load()) {
            finalResult = finish(bestOf(false), false, "cancelled");
            return Flow::Return;
        }
        if (opt.waitFor) {
            int const lostTick = opt.waitFor->load(std::memory_order_relaxed);
            if (lostTick >= 0 && lostTick != lastLostSeen) {
                lastLostSeen = lostTick;
                int const kLostBack = scaleTicks(1200);
                int const keep = std::max(hard.front().tick + fixedAhead, lostTick - kLostBack);
                int const popped = retractUnplayed(keep, hard.front().tick);
                for (auto& e : spotRungs)
                    if (e.first > hard.back().tick) e.second = 0;
                if (debugOptions().check)
                    std::fprintf(
                            stderr,
                            "[live] attempt lost at tick %d : %d hard points removed, restart possible from tick %d\n",
                            lostTick, popped, hard.back().tick);
            }
        }
        return Flow::Next;
    }

    // stops when no tick record was beaten for stallSeconds, or when the tick or time budget is used up
    auto SearchRun::checkBudget() -> Flow {
        if (opt.stallSeconds > 0 && (tick & 63) == 0) {
            auto const now = std::chrono::steady_clock::now();
            if (tick > recordTick) {
                recordTick = tick;
                recordTime = now;
            } else if (std::chrono::duration<double>(now - recordTime).count() > opt.stallSeconds) {
                if (static_cast<size_t>(tick - res.startTick) + 1 > furthest.size()) furthest = pathTo(bestOf(false));
                {
                    finalResult = finish(-1, false, "no progress for " + std::to_string(static_cast<int>(opt.stallSeconds)) + " s (record tick " + std::to_string(recordTick) + ")");
                    return Flow::Return;
                }
            }
        }
        if ((opt.maxTicks > 0 && simulated.load() > opt.maxTicks) ||
            (opt.timeLimit > 0 && (tick & 63) == 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count() > opt.timeLimit)) {
            if (static_cast<size_t>(tick - res.startTick) + 1 > furthest.size()) furthest = pathTo(bestOf(false));
            {
                finalResult = finish(-1, false, "time budget used up (tick " + std::to_string(tick) + ")");
                return Flow::Return;
            }
        }
        return Flow::Next;
    }

    // stops when a live state finished the level (the lowest portal debt first, when debts count) or at the horizon
    auto SearchRun::checkCompleted() -> Flow {
        anyCompleted = false;
        for (Node* node : live)
            if (node->g->completed) {
                anyCompleted = true;
                break;
            }
        if (anyCompleted && g_debtFirst) {
            int minDebtAll = 1 << 30;
            int minDebtDone = 1 << 30;
            for (Node* node : live) {
                minDebtAll = std::min(minDebtAll, node->debt);
                if (node->g->completed) minDebtDone = std::min(minDebtDone, node->debt);
            }
            if (minDebtAll < minDebtDone && tick < endTick) {
                if (completedSettleStart < 0 || minDebtAll < completedBestDebt) {
                    completedSettleStart = tick;
                    completedBestDebt = minDebtAll;
                }
                if (tick - completedSettleStart < scaleTicks(120)) anyCompleted = false;
            } else {
                completedSettleStart = -1;
                completedBestDebt = (1 << 30);
            }
        } else {
            completedSettleStart = -1;
            completedBestDebt = (1 << 30);
        }
        if (tick >= endTick || anyCompleted) {
            finalResult = finish(bestOf(anyCompleted), true, anyCompleted ? "level complete" : "horizon reached");
            return Flow::Return;
        }
        return Flow::Next;
    }

    // setup of the tick: front x, forced exits already passed, finer grid near moved speed portals and in the fine zones, and the split of the live states among the workers
    auto SearchRun::prepareLayer() -> void {
        nLive = live.size();
        lastLiveX = (nLive && live[0]->g) ? live[0]->g->p1.x : 0.f;
        if (!mustTakes.empty() && nLive && !(live[0]->g && live[0]->g->p1.isGoingLeft)) {
            float minLiveX = 1e30f;
            for (size_t i = 0; i < nLive; ++i)
                if (live[i]->g) minLiveX = std::min(minLiveX, live[i]->g->p1.x);
            mustTakes.erase(std::remove_if(mustTakes.begin(), mustTakes.end(), [&](MustTake const& mustTake) { return minLiveX > mustTake.x1; }),
                            mustTakes.end());
        }
        layerQY = qY;
        layerQV = qV;
        {
            if (!dynSpeedX.empty() && nLive) {
                auto it = std::lower_bound(dynSpeedX.begin(), dynSpeedX.end(), lastLiveX - 60.f);
                if (it != dynSpeedX.end() && *it <= lastLiveX + 900.f && qY >= opt.quantY) {
                    layerQY = qY * 0.5f;
                    layerQV = qV * 0.5f;
                }
            }
        }
        fineNow = false;
        if (!fineZones.empty() && nLive)
            for (auto const& z : fineZones)
                if (lastLiveX >= z.first && lastLiveX <= z.second) {
                    layerQY = std::min(layerQY, opt.quantY * 0.25f);
                    layerQV = std::min(layerQV, opt.quantV * 0.25f);
                    fineNow = true;
                    break;
                }
        lineageBoundary = (tick % lineagePeriod) == 0;
        for (auto& pt : part) pt.clear();
        for (auto& v : killersOf) v.clear();
        for (auto& v : awayKillsOf) v.clear();
        for (auto& v : stuckKillsOf) v.clear();
        for (auto& v : escapeKillsOf) v.clear();
        for (auto& v : revisitKillsOf) v.clear();
        for (auto& v : loopStartsOf) v.clear();
        for (auto& v : loopZonesOf) v.clear();
        tuneWorkers();
        if (nThreads > 1) {
            for (size_t i = 0; i < nLive; ++i) {
                Game const* game = live[i]->g;
                uint64_t hash = static_cast<uint64_t>(i);
                if (game && game->trig.on && game->trig.h) {
                    TrigHeavy const& H = *game->trig.h;
                    hash = H.hashValid.load(std::memory_order_acquire) ? H.hashValue : trigHeavyHash(H);
                }
                part[static_cast<size_t>((hash * 0x9e3779b97f4a7c15ull) >> 40) % static_cast<size_t>(useThreads)].push_back(i);
            }
        } else
            for (size_t i = 0; i < nLive; ++i)
                part[live[i]->owner < static_cast<uint8_t>(nThreads) ? live[i]->owner : 0].push_back(i);
        for (int w = 0; w < nThreads; ++w) partCursor[static_cast<size_t>(w)].v.store(0, std::memory_order_relaxed);
        chunk = std::clamp<size_t>(nLive / (static_cast<size_t>(useThreads) * 24), 1, 16);
    }

    // adds the kills the workers counted to the stats and remembers where the last kill of each kind happened
    auto SearchRun::countKills() -> void {
        {
            int totalDeaths = 0;
            for (auto const& v : killersOf) totalDeaths += static_cast<int>(v.size());
            lastTotalDeaths = totalDeaths;
            lastTotalExpanded = static_cast<int>(nLive);
            if (totalDeaths > 0) lastDeathTick = tick;
            {
                size_t nStuckK = 0;
                for (auto const& v : stuckKillsOf) nStuckK += v.size();
                res.stats.stuckKills += static_cast<long>(nStuckK);
            }
            {
                size_t nEscK = 0;
                for (auto const& v : escapeKillsOf) {
                    nEscK += v.size();
                    for (float x : v) lastEscKillX = std::max(lastEscKillX, x);
                }
                if (nEscK) {
                    lastEscKillTick = tick;
                    res.stats.escapeKills += static_cast<long>(nEscK);
                }
            }
            size_t nAwayK = 0;
            float awayMaxX = -1e30f;
            for (auto const& v : awayKillsOf) {
                nAwayK += v.size();
                for (float x : v) awayMaxX = std::max(awayMaxX, x);
            }
            if (nAwayK) {
                lastAwayKillTick = tick;
                lastAwayKillX = awayMaxX;
                res.stats.awayKills += static_cast<long>(nAwayK);
            }
            if (opt.flyMissKill > 0) {
                bool flyKilled = false;
                for (auto const& v : killersOf) {
                    for (int u : v)
                        if (u == kFlyKiller) {
                            flyKilled = true;
                            break;
                        }
                    if (flyKilled) break;
                }
                if (flyKilled) {
                    lastFlyKillTick = tick;
                    lastFlyKillX = lastLiveX;
                }
            }
            size_t nRevK = 0;
            for (auto const& v : revisitKillsOf) {
                nRevK += v.size();
                if (!v.empty()) lastRevisitX = v.back();
            }
            if (nRevK) {
                if (debugOptions().check && tick - lastRevisitKillTick > scaleTicks(240))
                    std::fprintf(stderr, "[back] tick %d : %zu lineage(s) brought back to x %.0f in the part already played, dropped\n", tick, nRevK, lastRevisitX);
                lastRevisitKillTick = tick;
                res.stats.revisitKills += static_cast<long>(nRevK);
            }
        }
    }

    // puts the children of all workers in the next layer; children with the same key and trigger state are merged into the cheapest one.
    // On multi-worker layers with enough children, merges and sorts disjoint hash shards in parallel.
    auto SearchRun::mergeChildren() -> void {
        size_t total = 0;
        for (int w = 0; w < nWorkers; ++w) total += nextBuckets[static_cast<size_t>(w)].size();
        mergeSorted = false;
        if (nWorkers > 1 && total >= 1200) {
            mergeShards = nWorkers;
            mergeSorted = true;
            std::atomic<int> shardCursor{0};
            pool->run(
                    [&](int) {
                        for (;;) {
                            int const s = shardCursor.fetch_add(1, std::memory_order_relaxed);
                            if (s >= mergeShards) break;
                            auto& seenS = shardSeen[static_cast<size_t>(s)];
                            auto& sortS = shardSort[static_cast<size_t>(s)];
                            seenS.clear();
                            sortS.clear();
                            for (int b = 0; b < nWorkers; ++b) {
                                auto& bucketShard = shardLists[static_cast<size_t>(b)][static_cast<size_t>(s)];
                                for (Node* node : bucketShard) {
                                    node->sameNextP = nullptr;
                                    auto const found = seenS.findOrInsert(node->key, node->trigH, node->mergeHash, node);
                                    if (!found.second) {
                                        sortS.emplace_back(0, node);
                                        continue;
                                    }
                                    Node** link = found.first;
                                    bool merged = false;
                                    for (Node* same = *link; same; link = &same->sameNextP, same = same->sameNextP) {
                                        if (!sameTrig(*same, *node)) continue;
                                        if (nodeLess(*node, *same)) {
                                            same->dead = true;
                                            node->sameNextP = same->sameNextP;
                                            *link = node;
                                            sortS.emplace_back(0, node);
                                        } else {
                                            node->dead = true;
                                        }
                                        merged = true;
                                        break;
                                    }
                                    if (!merged) {
                                        *link = node;
                                        sortS.emplace_back(0, node);
                                    }
                                }
                                bucketShard.clear();
                            }
                            size_t wp = 0;
                            for (size_t i = 0; i < sortS.size(); ++i) {
                                Node* p = sortS[i].second;
                                if (p->dead) continue;
                                uint64_t const costBits = static_cast<uint64_t>(std::min(p->cost, 0xffff)) & 0xffffu;
                                uint64_t const fragBits = static_cast<uint64_t>(std::min(p->frag, 0xff)) & 0xffu;
                                uint64_t const pressBits =
                                        static_cast<uint64_t>(std::clamp(p->lastPress + 0xffff - tick, 0, 0xffff));
                                uint64_t const hashBits =
                                        (tieSalt ? KeyHash::splitmix(p->keyHash ^ tieSalt) : p->keyHash) & 0xfffffu;
                                uint64_t const debtBits =
                                        g_debtFirst ? static_cast<uint64_t>(std::clamp(p->debt, 0, 15)) : 0u;
                                sortS[wp++] = {
                                        (debtBits << 60) | (costBits << 44) | (fragBits << 36) | (pressBits << 20) |
                                                hashBits,
                                        p};
                            }
                            sortS.resize(wp);
                            std::sort(sortS.begin(), sortS.end(), [](auto const& a, auto const& b) {
                                return a.first != b.first ? a.first < b.first : nodeLess(*a.second, *b.second);
                            });
                        }
                    },
                    mergeShards);
            return;
        }
        seen.clear();
        liveNext.clear();
        for (auto& bucket : nextBuckets) {
            for (auto& node : bucket) {
                node.sameNextP = nullptr;
                auto const found = seen.findOrInsert(node.key, node.trigH, node.mergeHash, &node);
                if (!found.second) {
                    liveNext.push_back(&node);
                    continue;
                }
                Node** link = found.first;
                bool merged = false;
                for (Node* same = *link; same; link = &same->sameNextP, same = same->sameNextP) {
                    if (!sameTrig(*same, node)) continue;
                    if (nodeLess(node, *same)) {
                        same->dead = true;
                        node.sameNextP = same->sameNextP;
                        *link = &node;
                        liveNext.push_back(&node);
                    } else
                        node.dead = true;
                    merged = true;
                    break;
                }
                if (!merged) {
                    *link = &node;
                    liveNext.push_back(&node);
                }
            }
        }
    }

    // sorts the next layer by portal debt, cost, fragility, last press and a salted hash
    auto SearchRun::sortChildren() -> void {
        if (mergeSorted) {
            liveNext.clear();
            size_t total = 0;
            for (int s = 0; s < mergeShards; ++s) total += shardSort[static_cast<size_t>(s)].size();
            liveNext.reserve(total);
            if (mergeShards <= 4) {
                std::array<size_t, 4> cur{};
                for (size_t out = 0; out < total; ++out) {
                    int bestS = -1;
                    std::pair<uint64_t, Node*> bestVal{};
                    for (int s = 0; s < mergeShards; ++s) {
                        auto const& v = shardSort[static_cast<size_t>(s)];
                        size_t const idx = cur[static_cast<size_t>(s)];
                        if (idx >= v.size()) continue;
                        auto const& cand = v[idx];
                        if (bestS < 0 ||
                            (cand.first != bestVal.first ? cand.first < bestVal.first
                                                         : nodeLess(*cand.second, *bestVal.second))) {
                            bestS = s;
                            bestVal = cand;
                        }
                    }
                    ++cur[static_cast<size_t>(bestS)];
                    liveNext.push_back(bestVal.second);
                }
            } else {
                struct HeapItem {
                    uint64_t key;
                    Node* node;
                    int shard;
                    size_t idx;
                };
                auto cmp = [](HeapItem const& a, HeapItem const& b) {
                    return a.key != b.key ? a.key > b.key : nodeLess(*b.node, *a.node);
                };
                std::vector<HeapItem> heap;
                heap.reserve(static_cast<size_t>(mergeShards));
                for (int s = 0; s < mergeShards; ++s) {
                    auto const& v = shardSort[static_cast<size_t>(s)];
                    if (!v.empty()) heap.push_back(HeapItem{v[0].first, v[0].second, s, 0});
                }
                std::make_heap(heap.begin(), heap.end(), cmp);
                while (!heap.empty()) {
                    std::pop_heap(heap.begin(), heap.end(), cmp);
                    HeapItem top = heap.back();
                    heap.pop_back();
                    liveNext.push_back(top.node);
                    auto const& v = shardSort[static_cast<size_t>(top.shard)];
                    size_t const nextIdx = top.idx + 1;
                    if (nextIdx < v.size()) {
                        heap.push_back(HeapItem{v[nextIdx].first, v[nextIdx].second, top.shard, nextIdx});
                        std::push_heap(heap.begin(), heap.end(), cmp);
                    }
                }
            }
            mergeSorted = false;
        } else if (!liveNext.empty()) {
            sortBuf.clear();
            sortBuf.reserve(liveNext.size());
            for (Node* p : liveNext) {
                if (p->dead) continue;
                uint64_t const costBits = static_cast<uint64_t>(std::min(p->cost, 0xffff)) & 0xffffu;
                uint64_t const fragBits = static_cast<uint64_t>(std::min(p->frag, 0xff)) & 0xffu;
                uint64_t const pressBits = static_cast<uint64_t>(std::clamp(p->lastPress + 0xffff - tick, 0, 0xffff));
                uint64_t const hashBits =
                        (tieSalt ? KeyHash::splitmix(p->keyHash ^ tieSalt) : p->keyHash) & 0xfffffu;
                uint64_t const debtBits = g_debtFirst ? static_cast<uint64_t>(std::clamp(p->debt, 0, 15)) : 0u;
                sortBuf.emplace_back(
                        (debtBits << 60) | (costBits << 44) | (fragBits << 36) | (pressBits << 20) | hashBits, p);
            }
            std::sort(sortBuf.begin(), sortBuf.end(), [](auto const& a, auto const& b) {
                return a.first != b.first ? a.first < b.first : nodeLess(*a.second, *b.second);
            });
            liveNext.resize(sortBuf.size());
            for (size_t i = 0; i < sortBuf.size(); ++i) liveNext[i] = sortBuf[i].second;
        }
        if (!liveNext.empty() && track.on) {
            track.rankPre = -1;
            track.nPre = static_cast<int>(liveNext.size());
            if (Game const* trackedGame = track.at(tick + 1)) {
                Key const trackKey = makeKey(*trackedGame, layerQY, layerQV);
                for (size_t i = 0; i < liveNext.size(); ++i)
                    if (liveNext[i]->key == trackKey) {
                        track.rankPre = static_cast<int>(i);
                        track.costPre = liveNext[i]->cost;
                        break;
                    }
            }
        }
    }

    // back to the normal beam, grid and press gap once the front passed the spot that needed them
    auto SearchRun::narrowBack() -> void {
        if (spotTick >= 0 && !liveNext.empty() && liveNext[0]->g && liveNext[0]->g->p1.x > spotX + 60.f) {
            if (beam > opt.beamWidth || qY < opt.quantY || gapNow < basePressGap) {
                bool merged = false;
                for (auto& pass : passed)
                    if (std::fabs(pass.x - spotX) <= 90.f) {
                        pass.beam = std::max(pass.beam, beam);
                        pass.qY = std::min(pass.qY, qY);
                        pass.qV = std::min(pass.qV, qV);
                        pass.gap = std::min(pass.gap, gapNow);
                        merged = true;
                        break;
                    }
                if (!merged) passed.push_back(Passed{spotX, beam, qY, qV, gapNow});
                if (debugOptions().check)
                    std::fprintf(stderr, "[passed] tick %d : dead end x %.0f passed (beam %d, q %.2f, gap %d)\n", tick, spotX, beam, qY, gapNow);
                if (!opt.playedTicks) {
                    bool nearPrev = false;
                    for (auto const& pass : passed)
                        if (pass.x < spotX - 90.f && spotX - pass.x <= kZoneGap) {
                            nearPrev = true;
                            break;
                        }
                    if (nearPrev || spotX <= zoneX1) {
                        if (spotX > zoneX1) {
                            zoneX0 = spotX - kZoneGap;
                            zoneSet = Passed{spotX, beam, qY, qV, gapNow};
                        } else {
                            zoneSet.beam = std::max(zoneSet.beam, beam);
                            zoneSet.qY = std::min(zoneSet.qY, qY);
                            zoneSet.qV = std::min(zoneSet.qV, qV);
                            zoneSet.gap = std::min(zoneSet.gap, gapNow);
                        }
                        zoneX1 = std::max(zoneX1, spotX + kZoneLen);
                        holdX = std::max(holdX, zoneX1);
                        if (debugOptions().check)
                            std::fprintf(stderr, "[zone] x %.0f .. %.0f : beam %d, q %.2f, gap %d kept\n", zoneX0, zoneX1, zoneSet.beam, zoneSet.qY, zoneSet.gap);
                    }
                }
            }
            spotTick = -1;
            spotX = -1e30f;
        }
        frontX = (!liveNext.empty() && liveNext[0]->g) ? liveNext[0]->g->p1.x : 0.f;
        narrowAfter = opt.playedTicks ? scaleTicks(120) : scaleTicks(480);
        if ((beam > opt.beamWidth || qY != opt.quantY || gapNow != basePressGap) && widenedAtTick >= 0 &&
            tick - widenedAtTick > narrowAfter && frontX > holdX + 60.f && spotTick < 0) {
            beam = opt.beamWidth;
            qY = opt.quantY;
            qV = opt.quantV;
            gapNow = basePressGap;
            currentRung = 0;
        }
    }

    // beam width of this tick: smaller when far ahead of the player in live mode, adapted to recent widenings
    auto SearchRun::chooseWidth() -> void {
        beamEff = beam;
        if (opt.playedTicks && beam == opt.beamWidth && tick >= noReduceUntil && !zoneHold && !choiceHeld) {
            int const played = opt.playedTicks->load();
            int const lead = tick - played;
            if (played > res.startTick) {
                if (lead < scaleTicks(240))
                    beamEff = std::max(40, beam / 3);
                else if (lead < scaleTicks(480))
                    beamEff = std::max(50, beam / 2);
                else if (lead < scaleTicks(1200))
                    beamEff = std::max(60, beam * 2 / 3);
                else if (lead < scaleTicks(2400))
                    beamEff = std::max(75, beam * 5 / 6);
            }
            if (beamEff < beam) lastReducedTick = tick;
        }
        {
            int const adaptK = opt.adaptBeamK;
            int const adaptMin = opt.adaptBeamMin;
            constexpr float adaptBack = 3000.f;
            if (res.stats.widenings != adaptWidenSeen) {
                adaptWidenSeen = res.stats.widenings;
                noAdaptZones.emplace_back(lastLiveX - adaptBack, lastLiveX + 1500.f);
                calmTicks = 0;
            }
            bool inNoAdapt = false;
            float const layerX = (!liveNext.empty() && liveNext[0]->g) ? liveNext[0]->g->p1.x : lastLiveX;
            if (adaptK > 0) {
                for (auto const& z : noAdaptZones)
                    if (layerX >= z.first && layerX <= z.second) {
                        inNoAdapt = true;
                        break;
                    }
            }
            bool flying = false;
            bool corridorCalm = false;
            bool flyingObjNear = false;
            float minHaz = 1e9f;
            float minObb = 1e9f;
            if (adaptK > 0 && !liveNext.empty() && liveNext[0]->g) {
                Game const& fg = *liveNext[0]->g;
                Player const& front = fg.p1;
                flying = front.isShip || front.isBird || front.isDart || front.isSwing;
                for (auto const& a : cues.attract)
                    if (a.cone && a.x > front.x && a.x - front.x < 1200.f) {
                        inNoAdapt = true;
                        break;
                    }
                minHaz = fg.hazGap;
                minObb = fg.obbGap;
                size_t const probeN = std::min<size_t>(liveNext.size(), 8);
                for (size_t k = 1; k < probeN; ++k) {
                    if (!liveNext[k]->g) continue;
                    minHaz = std::min(minHaz, liveNext[k]->g->hazGap);
                    minObb = std::min(minObb, liveNext[k]->g->obbGap);
                }
                bool const noRecentDeath = (lastTotalDeaths == 0) && (tick - lastDeathTick > scaleTicks(12));
                bool const debtStable = (liveNext[0]->debt == 0) || (tick - lastDebtRiseTick > scaleTicks(48));
                float const lookAhead = (flying ? 260.f : 320.f) * std::max(0.7f, front.playerSpeed);
                auto pIt = std::lower_bound(cues.passX.begin(), cues.passX.end(),
                                            std::make_pair(front.x - 30.f, -(1 << 30)));
                bool const objAhead = (pIt != cues.passX.end() && pIt->first <= front.x + lookAhead);
                bool choiceAhead = false;
                if (!objAhead && !choiceObjs.empty()) {
                    auto cIt = std::lower_bound(choiceObjs.begin(), choiceObjs.end(),
                                                std::make_pair(front.x - 30.f, -1));
                    choiceAhead = (cIt != choiceObjs.end() && cIt->first <= front.x + lookAhead);
                }
                flyingObjNear = objAhead || choiceAhead || !debtStable;
                bool const quietMode = !fineNow && !zoneHold && !choiceHeld && !inNoAdapt && beam == opt.beamWidth &&
                                       tick >= noReduceUntil && noRecentDeath && debtStable &&
                                       (tick - widenedAtTick > scaleTicks(60));
                if (quietMode && minHaz >= 14.f && minObb >= 14.f && front.touchingRings.n == 0 &&
                    (!fg.isDualMode || fg.p2.touchingRings.n == 0)) {
                    bool orbAhead = false;
                    if (!objAhead && !choiceAhead && !ringX.empty()) {
                        auto rIt = std::lower_bound(ringX.begin(), ringX.end(), front.x - 20.f);
                        orbAhead = (rIt != ringX.end() && *rIt <= front.x + (flying ? 260.f : 220.f));
                    }
                    corridorCalm = !objAhead && !choiceAhead && !orbAhead;
                }
            }
            if (corridorCalm)
                ++calmTicks;
            else
                calmTicks = 0;

            bool const exactClickGoal = !clickZones.empty() || hasClickCountGoal;
            bool const canNarrowFlying = flying && !exactClickGoal && !flyingObjNear && !fineNow && !zoneHold &&
                                         !choiceHeld && !inNoAdapt && beam == opt.beamWidth && tick >= noReduceUntil &&
                                         (tick - widenedAtTick > scaleTicks(48)) &&
                                         (!liveNext.empty() && liveNext[0]->g &&
                                          liveNext[0]->g->p1.isDart &&
                                          liveNext[0]->g->p1.touchingRings.n == 0);
            bool const activeAdapt = adaptK > 0 && !inNoAdapt && (!flying || canNarrowFlying) && !fineNow &&
                                     !zoneHold && !choiceHeld && beam == opt.beamWidth && tick >= noReduceUntil;
            int effK = adaptK;
            int effMin = adaptMin;
            float cellYStep = 12.f;
            if (!flying) {
                if (corridorCalm && !exactClickGoal) {
                    if (calmTicks >= scaleTicks(48) && minHaz >= 24.f && tick - lastDeathTick > scaleTicks(36)) {
                        effK = 2;
                        effMin = std::min(adaptMin, 16);
                    } else if (calmTicks >= scaleTicks(16)) {
                        effK = 2;
                        effMin = std::min(adaptMin, 24);
                    }
                }
            } else if (canNarrowFlying) {
                cellYStep = 28.f;
                if (corridorCalm && calmTicks >= scaleTicks(36)) {
                    effK = 1;
                    effMin = std::min(adaptMin, 16);
                } else {
                    effK = 2;
                    effMin = std::min(adaptMin, 24);
                }
            }
            if (activeAdapt && static_cast<int>(liveNext.size()) > effMin) {
                cellsBuf.clear();
                for (Node* node : liveNext) {
                    Player const& p = node->g->p1;
                    float const pos = p.isSideways ? p.x : p.y;
                    uint64_t cell = static_cast<uint64_t>(node->cls & 0x3ffu);
                    cell |= (static_cast<uint64_t>(
                                    static_cast<uint32_t>(static_cast<int>(std::floor(pos / cellYStep)) + 0x80000) &
                                    0xfffffu))
                            << 10;
                    cell |= (static_cast<uint64_t>(
                                    static_cast<uint32_t>(
                                            static_cast<int>(std::floor(static_cast<float>(p.yVelocity) / 1.5f)) +
                                            0x800) &
                                    0xfffu))
                            << 30;
                    if (node->g->isDualMode)
                        cell ^= KeyHash::splitmix(static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int>(std::floor(node->g->p2.y / 12.f)))) + 0x1234567ull);
                    cellsBuf.push_back(cell);
                }
                std::sort(cellsBuf.begin(), cellsBuf.end());
                int const nCells = static_cast<int>(std::unique(cellsBuf.begin(), cellsBuf.end()) - cellsBuf.begin());
                int const width = std::max(effMin, effK * nCells);
                if (width < beamEff) {
                    beamEff = width;
                    ++res.stats.adaptNarrow;
                    lastReducedTick = tick;
                }
                ++res.stats.adaptTicks;
            }
        }
    }

    // keeps the best beam-width states, with O(N) quantized diversity, state class and lineage quotas, zero redundant sorts
    auto SearchRun::pruneLayer() -> void {
        if (liveNext.size() > 1) {
            bool allOff = true;
            for (Node* node : liveNext)
                if (!node->g || node->span.cdFrom < 0 || node->g->tick - node->span.cdFrom < cutsceneTicks ||
                    (node->g->isDualMode && !node->g->p2.controlsDisabled)) {
                    allOff = false;
                    break;
                }
            if (allOff) {
                std::sort(liveNext.begin(), liveNext.end(), [](Node* a, Node* b) { return nodeLess(*a, *b); });
                coarseCount.clear();
                auto mix64 = [](uint64_t h, uint64_t v) {
                    h ^= v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
                    h *= 0xff51afd7ed558ccdull;
                    return h ^ (h >> 33);
                };
                auto bits64 = [](float f) {
                    uint32_t u;
                    std::memcpy(&u, &f, sizeof u);
                    return static_cast<uint64_t>(u);
                };
                size_t writePos = 0;
                for (Node* node : liveNext) {
                    bool const hasTrig = node->g->trig.on && node->g->trig.h;
                    if (hasTrig && (!node->g->trig.r().offHashValid.load(std::memory_order_acquire) ||
                                    !node->g->trig.r().actHashValid.load(std::memory_order_acquire)))
                        (void)trigHeavyHash(node->g->trig.r());
                    Key bare = node->key;
                    bare.extra = 0;
                    bool const still = node->span.held >= cutsceneTicks;
                    uint64_t const offCount = hasTrig ? static_cast<uint64_t>(node->g->trig.r().offCount) : 0ull;
                    uint64_t sig = still ? 0x2545f4914f6cdd1dull : mix64(static_cast<uint64_t>(KeyHash{}(bare)), offCount);
                    sig = mix64(sig, node->span.choiceSig);
                    if (!still && hasTrig) {
                        TrigHeavy const& H = node->g->trig.r();
                        sig = mix64(sig, H.offHash);
                        sig = mix64(sig, H.actHash);
                    }
                    sig = mix64(sig, bits64(node->g->p1.x));
                    sig = mix64(sig, bits64(node->g->p1.y));
                    if (coarseCount.contains(sig)) {
                        node->kept = false;
                        continue;
                    }
                    coarseCount[sig] = 1;
                    liveNext[writePos++] = node;
                }
                liveNext.resize(writePos);
            }
        }
        if (static_cast<int>(liveNext.size()) > beamEff) {
            int const maxKeep = beamEff;

            keyCount.clear();
            variantsBuf.clear();
            {
                size_t writePos = 0;
                for (size_t i = 0; i < liveNext.size(); ++i) {
                    int& keyUses = keyCount[liveNext[i]->keyHash];
                    if (keyUses++ < kVariants)
                        liveNext[writePos++] = liveNext[i];
                    else
                        variantsBuf.push_back(liveNext[i]);
                }
                liveNext.resize(writePos);
            }

            size_t const nNodes = liveNext.size();
            if (static_cast<int>(nNodes) > maxKeep) {
                pickMark.assign(nNodes, 0);
                pickedList.clear();
                pickedList.reserve(static_cast<size_t>(maxKeep));
                auto pick = [&](size_t i) {
                    pickMark[i] = 1;
                    pickedList.push_back(liveNext[i]);
                };

                // O(N) deterministic quantized (mode, yBucket, vyBucket) diversity selection (multi-resolution)
                if (maxKeep >= 8) {
                    size_t const reserve = static_cast<size_t>(std::min(96, maxKeep / 4));
                    divF.resize(nNodes);
                    for (size_t i = 0; i < nNodes; ++i) {
                        Player const& p = liveNext[i]->g->p1;
                        int32_t const yq = static_cast<int32_t>(std::floor((p.isSideways ? p.x : p.y) * 0.125f));
                        int32_t const vyq = static_cast<int32_t>(std::floor(static_cast<float>(p.yVelocity) * 0.5f));
                        divF[i] = DivF{yq, vyq, static_cast<uint32_t>(liveNext[i]->cls & 0x3ffu)};
                    }
                    auto bucketKey = [](DivF const& d, int shift) -> uint64_t {
                        uint64_t const yb = static_cast<uint32_t>((d.yq >> shift) + 0x200000) & 0x3fffffull;
                        uint64_t const vb = static_cast<uint32_t>((d.vyq >> shift) + 0x2000) & 0x3fffu;
                        return static_cast<uint64_t>(d.mode) | (yb << 10) | (vb << 32);
                    };
                    pick(0);
                    coarseCount.clear();
                    coarseCount[static_cast<uint64_t>(divF[0].mode)] = 1;
                    for (size_t i = 1; i < nNodes && pickedList.size() < reserve; ++i) {
                        uint64_t const mk = static_cast<uint64_t>(divF[i].mode);
                        if (coarseCount.contains(mk)) continue;
                        coarseCount[mk] = 1;
                        pick(i);
                    }
                    for (int const shift : {4, 2, 0}) {
                        if (pickedList.size() >= reserve) break;
                        coarseCount.clear();
                        for (size_t i = 0; i < nNodes; ++i)
                            if (pickMark[i]) coarseCount[bucketKey(divF[i], shift)] = 1;
                        for (size_t i = 1; i < nNodes && pickedList.size() < reserve; ++i) {
                            if (pickMark[i]) continue;
                            uint64_t const bk = bucketKey(divF[i], shift);
                            if (coarseCount.contains(bk)) continue;
                            coarseCount[bk] = 1;
                            pick(i);
                        }
                    }
                }

                if (opt.floorReserve && maxKeep >= 32 && static_cast<int>(pickedList.size()) < maxKeep) {
                    auto coarseOf = [](Node const* node) -> uint64_t {
                        Player const& p = node->g->p1;
                        float const pos = p.isSideways ? p.x : p.y;
                        uint64_t const yBand = static_cast<uint64_t>(
                                std::clamp(static_cast<int>(std::floor(pos / 300.f)) + 1024, 0, 0x3fffff));
                        return (node->cls & 0x3ffull) | (yBand << 10);
                    };
                    coarseCount.clear();
                    for (size_t i = 0; i < nNodes; ++i) {
                        int& bandUses = coarseCount[coarseOf(liveNext[i])];
                        if (pickMark[i]) ++bandUses;
                    }
                    if (coarseCount.size() >= 2) {
                        int const perBand = std::max(2, maxKeep / 16);
                        size_t const reserveMax =
                                std::min(static_cast<size_t>(maxKeep), pickedList.size() + static_cast<size_t>(maxKeep / 4));
                        for (size_t i = 0; i < nNodes && pickedList.size() < reserveMax; ++i) {
                            if (pickMark[i]) continue;
                            int& bandUses = coarseCount[coarseOf(liveNext[i])];
                            if (bandUses >= perBand) continue;
                            ++bandUses;
                            pick(i);
                        }
                    }
                }

                classCount.clear();
                lineageCount.clear();
                for (size_t i = 0; i < nNodes; ++i) {
                    int& cu = classCount[liveNext[i]->cls];
                    int& lu = lineageCount[liveNext[i]->lin1];
                    if (pickMark[i]) {
                        ++cu;
                        ++lu;
                    }
                }
                int const quota = std::max(2, maxKeep / (2 * std::max<int>(1, static_cast<int>(classCount.size()))));
                int const nLin = static_cast<int>(lineageCount.size());
                int const lineageQuota = (nLin > 1 && nLin * 4 <= maxKeep) ? std::max(1, maxKeep / (4 * nLin)) : 0;
                for (size_t i = 0; i < nNodes && static_cast<int>(pickedList.size()) < maxKeep; ++i) {
                    if (pickMark[i]) continue;
                    int& classUses = classCount[liveNext[i]->cls];
                    int& lineageUses = lineageCount[liveNext[i]->lin1];
                    if (classUses < quota || (lineageQuota > 0 && lineageUses < lineageQuota)) {
                        ++classUses;
                        ++lineageUses;
                        pick(i);
                    }
                }

                // Single O(N) stable compaction: pickedList first, then unpicked in original sorted order (zero divsort!).
                size_t const nPicked = pickedList.size();
                if (maxKeep >= 16) {
                    restBuf.clear();
                    restBuf.reserve(nNodes - nPicked);
                    for (size_t i = 0; i < nNodes; ++i)
                        if (!pickMark[i]) restBuf.push_back(liveNext[i]);
                    std::copy_n(pickedList.data(), nPicked, liveNext.data());
                    std::copy_n(restBuf.data(), restBuf.size(), liveNext.data() + nPicked);
                } else {
                    restBuf.clear();
                    size_t const need = static_cast<size_t>(maxKeep) - nPicked;
                    for (size_t i = 0; i < nNodes && restBuf.size() < need; ++i)
                        if (!pickMark[i]) restBuf.push_back(liveNext[i]);
                    std::copy_n(pickedList.data(), nPicked, liveNext.data());
                    if (!restBuf.empty()) std::copy_n(restBuf.data(), restBuf.size(), liveNext.data() + nPicked);
                }
            }
            if (static_cast<int>(liveNext.size()) < maxKeep)
                liveNext.insert(liveNext.end(), variantsBuf.begin(), variantsBuf.end());
            if (static_cast<int>(liveNext.size()) > maxKeep && maxKeep >= 16) {
                size_t replace = static_cast<size_t>(maxKeep);
                size_t const tailBudget = std::min<size_t>(96, static_cast<size_t>(std::max(4, maxKeep / 8)));
                size_t const replaceMin = static_cast<size_t>(maxKeep) - tailBudget;
                size_t const sigCap = std::max<size_t>(8, tailBudget / 2);
                auto reserveSig = [&](auto&& sigOf) {
                    coarseCount.clear();
                    for (size_t i = 0; i < static_cast<size_t>(maxKeep); ++i)
                        coarseCount[sigOf(liveNext[i])] = 1;
                    size_t keptCount = coarseCount.size();
                    for (size_t i = static_cast<size_t>(maxKeep); i < liveNext.size() && keptCount < sigCap &&
                        replace > replaceMin; ++i) {
                        uint64_t const sig = sigOf(liveNext[i]);
                        if (coarseCount.contains(sig)) continue;
                        coarseCount[sig] = 1;
                        ++keptCount;
                        --replace;
                        std::swap(liveNext[replace], liveNext[i]);
                    }
                };
                reserveSig([&](Node const* node) {
                    if (node->span.choiceSig == 0 || node->span.choiceTick < 0) return uint64_t{0};
                    int const age = node->g->tick - node->span.choiceTick;
                    if (node->span.cdFrom >= 0 && age <= choiceFresh) return node->span.choiceSig;
                    return uint64_t{0};
                });
                reserveSig([](Node const* node) { return node->trigSigOk ? node->trigSig : computeTrigSig(*node->g); });
            }
            liveNext.resize(std::min(liveNext.size(), static_cast<size_t>(maxKeep)));
        }
    }

    // debug (APSIM_TRACK): reports where the tracked macro stands in the layer and why it was dropped
    auto SearchRun::traceTracked() -> void {
        if (track.on)
            if (Game const* trackedGame = track.at(tick + 1)) {
                Key const trackKey = makeKey(*trackedGame, layerQY, layerQV);
                int rank = -1;
                for (size_t i = 0; i < liveNext.size(); ++i)
                    if (liveNext[i]->key == trackKey) {
                        rank = static_cast<int>(i);
                        break;
                    }
                int const maxCost = liveNext.empty() ? 0 : liveNext.back()->cost;
                int const minCost = liveNext.empty() ? 0 : liveNext.front()->cost;
                if (rank < 0 && track.alive) {
                    if (track.rankPre >= 0)
                        std::fprintf(stderr, "[track] tick %d (x %.0f y %.1f) : pruned (rank %d / %d before pruning, cost %d ; kept : %zu, costs %d..%d, beam %d)\n", tick + 1, trackedGame->p1.x, trackedGame->p1.y, track.rankPre, track.nPre, track.costPre, liveNext.size(), minCost, maxCost, beam);
                    else
                        std::fprintf(stderr, "[track] tick %d (x %.0f y %.1f) : missing before pruning (merged, or parent lost/press not allowed) ; layer %d\n", tick + 1, trackedGame->p1.x, trackedGame->p1.y, track.nPre);
                    for (Node* node : liveNext) {
                        Game const& twin = *node->g;
                        if (std::fabs(twin.p1.x - trackedGame->p1.x) > 0.01f ||
                            std::fabs(twin.p1.y - trackedGame->p1.y) > 0.05f ||
                            std::fabs(twin.p1.yVelocity - trackedGame->p1.yVelocity) > 0.05f ||
                            twin.p1.isUpsideDown != trackedGame->p1.isUpsideDown)
                            continue;
                        {
                            Key const twinKey = makeKey(twin, layerQY, layerQV);
                            Key const trackedKey = makeKey(*trackedGame, layerQY, layerQV);
                            std::fprintf(stderr, "[twin] keys x %d/%d y %d/%d v %d/%d flags %08x/%08x extra %016llx/%016llx\n", twinKey.x, trackedKey.x, twinKey.y, trackedKey.y, twinKey.v, trackedKey.v, twinKey.flags, trackedKey.flags, static_cast<unsigned long long>(twinKey.extra), static_cast<unsigned long long>(trackedKey.extra));
                        }
                        std::fprintf(stderr, "    [twin] cost %d held %d/%d objects %zu/%zu touched %zu/%zu orbs %zu/%zu :", node->cost, twin.p1.holdingJump, trackedGame->p1.holdingJump,
                                    static_cast<size_t>(twin.objState.size()),
                                    static_cast<size_t>(trackedGame->objState.size()),
                                    static_cast<size_t>(twin.triggeredIDs.size()),
                                    static_cast<size_t>(trackedGame->triggeredIDs.size()),
                                    static_cast<size_t>(twin.p1.touchingRings.size()),
                                    static_cast<size_t>(trackedGame->p1.touchingRings.size()));
                        int shown = 0;
                        for (auto const& e : trackedGame->objState.items)
                            if (!twin.objState.find(e.first) && shown < 8) {
                                std::fprintf(stderr, " +%d(id %d x %.0f)",
                                            twin.world->objs[static_cast<size_t>(e.first)].uid,
                                            twin.world->objs[static_cast<size_t>(e.first)].id,
                                            twin.world->objs[static_cast<size_t>(e.first)].x);
                                ++shown;
                            }
                        for (auto const& e : twin.objState.items)
                            if (!trackedGame->objState.find(e.first) && shown < 12) {
                                std::fprintf(stderr, " -%d(id %d x %.0f)",
                                            twin.world->objs[static_cast<size_t>(e.first)].uid,
                                            twin.world->objs[static_cast<size_t>(e.first)].id,
                                            twin.world->objs[static_cast<size_t>(e.first)].x);
                                ++shown;
                            }
                        for (auto const& e : trackedGame->triggeredIDs.items)
                            if (!twin.triggeredIDs.count(e) && shown < 16) {
                                std::fprintf(stderr, " +T%d", e.first);
                                ++shown;
                            }
                        for (auto const& e : twin.triggeredIDs.items)
                            if (!trackedGame->triggeredIDs.count(e) && shown < 20) {
                                std::fprintf(stderr, " -T%d", e.first);
                                ++shown;
                            }
                        std::fprintf(stderr, "\n");
                    }
                } else if (rank >= 0 && !track.alive)
                    std::fprintf(stderr, "[track] tick %d : found again (rank %d, cost %d)\n", tick + 1, rank, liveNext[static_cast<size_t>(rank)]->cost);
                else if (rank >= 0 && (tick + 1) % 100 == 0)
                    std::fprintf(stderr, "[track] tick %d : rank %d / %zu, cost %d (min %d)\n", tick + 1, rank, liveNext.size(), liveNext[static_cast<size_t>(rank)]->cost, minCost);
                if (rank < 0 && !track.alive) {
                    int nTwins = 0;
                    for (Node* node : liveNext) {
                        Game const& twin = *node->g;
                        if (std::fabs(twin.p1.x - trackedGame->p1.x) > 0.01f ||
                            std::fabs(twin.p1.y - trackedGame->p1.y) > 0.5f ||
                            std::fabs(twin.p1.yVelocity - trackedGame->p1.yVelocity) > 0.5f)
                            continue;
                        Key const twinKey = makeKey(twin, layerQY, layerQV);
                        Key const trackedKey = makeKey(*trackedGame, layerQY, layerQV);
                        std::fprintf(stderr, "[twin t%d] y %.3f/%.3f yv %.3f/%.3f held %d/%d flags %08x/%08x extra %016llx/%016llx cost %d last press %d\n",
                                    tick + 1, twin.p1.y, trackedGame->p1.y, twin.p1.yVelocity,
                                    trackedGame->p1.yVelocity, twin.p1.holdingJump, trackedGame->p1.holdingJump,
                                    twinKey.flags, trackedKey.flags, static_cast<unsigned long long>(twinKey.extra),
                                    static_cast<unsigned long long>(trackedKey.extra), node->cost,
                                    node->lastPress);
                        for (uint8_t button = 0; button < 2; ++button) {
                            Game twinNext = twin;
                            Game trackedNext = *trackedGame;
                            stepTick(twinNext, button);
                            stepTick(trackedNext, button);
                            std::fprintf(stderr, "button %d : twin y %.3f yv %.3f dash %d dead %d orbs %d | tracked y %.3f yv %.3f dash %d dead %d orbs %d\n",
                                        button, twinNext.p1.y, twinNext.p1.yVelocity, twinNext.p1.isDashing,
                                        twinNext.died, twinNext.p1.touchingRings.size(), trackedNext.p1.y,
                                        trackedNext.p1.yVelocity, trackedNext.p1.isDashing, trackedNext.died,
                                        trackedNext.p1.touchingRings.size());
                        }
                        ++nTwins;
                    }
                    if (!nTwins)
                        std::fprintf(stderr, "    [twin t%d] none (y %.3f yv %.3f held %d)\n", tick + 1, trackedGame->p1.y, trackedGame->p1.yVelocity, trackedGame->p1.holdingJump);
                }
                track.alive = rank >= 0;
            }
        if (dbgHoldTrack) {
            bool anyKept = false;
            for (Node* p : liveNext)
                if (p->dbgHold) {
                    anyKept = true;
                    break;
                }
            if (!anyKept)
                for (auto& b : nextBuckets)
                    for (auto& node : b)
                        if (node.dbgHold) {
                            bool inNext = false;
                            for (Node* p : liveNext)
                                if (p == &node) {
                                    inNext = true;
                                    break;
                                }
                            if (!inNext)
                                std::fprintf(
                                        stderr, "[hold] tick %d : held lineage %s (cost %d, x=%.1f y=%.1f yv=%.3f)\n",
                                        tick,
                                        node.dead ? "merged (same key, another cheaper node)" : "pruned (full beam)",
                                        node.cost, node.g ? node.g->p1.x : 0.f, node.g ? node.g->p1.y : 0.f,
                                        node.g ? node.g->p1.yVelocity : 0.0);
                        }
        }
    }

    // frees the dropped states, records the layer in the history and moves to the next tick
    auto SearchRun::advanceTick() -> void {
        res.stats.maxLayer = std::max(res.stats.maxLayer, static_cast<int>(liveNext.size()));
        peakLayerSinceRestart = std::max(peakLayerSinceRestart, static_cast<int>(liveNext.size()));
        res.stats.mergeSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - expandEnd).count();
        for (Node* p : liveNext) p->kept = true;
        releaseUnkept(nextBuckets);
        for (Node* p : liveNext) p->kept = false;
        for (auto& a : arenas) a.flushDeferred();
        {
            std::vector<std::pair<int32_t, uint8_t>> layer;
            layer.reserve(liveNext.size());
            for (Node* p : liveNext) layer.emplace_back(p->parent, p->action);
            history.push_back(std::move(layer));
        }
        curBuckets.swap(nextBuckets);
        live.swap(liveNext);
        ++tick;
        if (progress && (tick & 31) == 0) progress(tick, static_cast<int>(live.size()));
    }

    // debug (APSIM_CHECK >= 2): replays the best path from the start and compares it with its state
    auto SearchRun::checkReplay() -> void {
        {
            static int const checkLevel = debugOptions().check;
            if (checkLevel >= 2 && (tick % 60) == 0 && !live.empty()) {
                int const best = bestOf(false);
                std::vector<uint8_t> path = pathTo(best);
                Game replay = start;
                for (uint8_t act : path) stepTick(replay, act);
                Game const& ref = *live[static_cast<size_t>(best)]->g;
                if (replay.p1.x != ref.p1.x || replay.p1.y != ref.p1.y || replay.died) {
                    std::fprintf(stderr, "[check2] tick %d : path replay (%zu) -> (%.3f,%.3f dead=%d tick %d) != node %d (%.3f,%.3f) ; inputs %zu rootLen %zu hist %zu roots %zu\n",
                                tick, path.size(), replay.p1.x, replay.p1.y, replay.died, replay.tick, best, ref.p1.x,
                                ref.p1.y, inputs.size(), rootTails.empty() ? size_t{0} : rootTails[0].size(),
                                history.size(), rootTails.size());
                    int const root = history.empty() ? best : ancestorAt(best, 0);
                    if (root >= 0 && static_cast<size_t>(root) < rootGamesDbg.size()) {
                        Game rootReplay = start;
                        for (uint8_t act : inputs) stepTick(rootReplay, act);
                        for (uint8_t act : rootTails[static_cast<size_t>(root)]) stepTick(rootReplay, act);
                        Game const& rootGame = rootGamesDbg[static_cast<size_t>(root)];
                        std::fprintf(stderr, "root %d : replay inputs+tail -> (%.3f,%.3f tick %d) ; root state (%.3f,%.3f tick %d)\n",
                                    root, rootReplay.p1.x, rootReplay.p1.y, rootReplay.tick, rootGame.p1.x, rootGame.p1.y, rootGame.tick);
                        Game fromRoot = rootGame;
                        std::vector<uint8_t> tail = tailTo(best);
                        for (size_t q = rootTails[static_cast<size_t>(root)].size(); q < tail.size(); ++q)
                            stepTick(fromRoot, tail[q]);
                        std::fprintf(stderr, "from the root + history (%zu) -> (%.3f,%.3f tick %d)\n",
                                    tail.size() - rootTails[static_cast<size_t>(root)].size(), fromRoot.p1.x, fromRoot.p1.y, fromRoot.tick);
                    }
                }
            }
        }
    }

    // saves a soft restart point when the layer narrowed to one state
    auto SearchRun::keepSoftPoint() -> void {
        if (tick % scaleTicks(48) == 0 && !live.empty() && live.size() <= 4) {
            for (size_t i = 0; i < live.size(); ++i) {
                Node const* node = live[i];
                if (!node->g) continue;
                bool const off = node->span.cdFrom >= 0 && node->g->tick - node->span.cdFrom >= cutsceneTicks;
                if (!off && !(live.size() == 1 && !revisitOn)) continue;
                pubSnaps.push_back(PubSnap{*node->g, pathTo(static_cast<int>(i)), node->span});
            }
            while (pubSnaps.size() > 160) pubSnaps.pop_front();
        }
        if (opt.playedTicks && !live.empty() && live[0]->g && live[0]->span.cdFrom >= 0 &&
            tick - live[0]->span.cdFrom >= stallKeep)
            return;
        int const minSoftHist = scaleTicks(64);
        if (live.size() == 1 && static_cast<int>(history.size()) >= minSoftHist && tick - lastSoft >= minSoftHist &&
            tick >= noSoftBefore) {
            makeSoft();
            beam = opt.beamWidth;
            qY = opt.quantY;
            qV = opt.quantV;
        } else if (softInterval > 0 && tick - lastSoft >= softInterval && live.size() > 1 && tick >= noSoftBefore) {
            makeSoft();
        }
    }

    // publishes the part of the path all states agree on, and in live mode the path to play
    auto SearchRun::publishPrefix() -> void {
        if (!decisionZones.empty()) updateDecisionZones();
        if (commitInterval > 0 && tick - lastPublishCheck >= commitInterval) {
            lastPublishCheck = tick;
            int const depthAvail = tick - hard.back().tick;
            int lag = commitLag;
            int cut = depthAvail - lag;
            if (cut > 0) cut = std::min(cut, convergenceDepth());
            cut = std::min(cut, depthAvail - scaleTicks(32));
            if (opt.playedTicks) cut = std::min(cut, choiceHoldTick() - hard.back().tick);
            if (cut > 0) publish(static_cast<size_t>(cut));
        }
        if (opt.playedTicks && (tick & 7) == 0) livePublish();
    }

    // live mode: pauses while the search is too far ahead of the player
    auto SearchRun::waitForPlayer() -> void {
        if (opt.playedTicks && opt.maxLead > 0 && (tick & 15) == 0 && tick - leadBase() > opt.maxLead) {
            auto const pauseStart = std::chrono::steady_clock::now();
            while (!(cancel && cancel->load()) && tick - leadBase() > opt.maxLead - leadResume && !(opt.starving && opt.starving->load(std::memory_order_relaxed))) {
                livePublish();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            res.stats.pausedSeconds +=
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - pauseStart).count();
            recordTime = std::chrono::steady_clock::now();
        }
    }

}
