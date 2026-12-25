// Expansion of a layer: every live state is stepped with each of its inputs and every child is checked and scored (the hot part of the search).

#include "search_internal.hpp"

namespace ap::sim {
    auto SearchRun::expand(int worker) -> void {
        auto& out = nextBuckets[static_cast<size_t>(worker)];
        auto& seenLocal = localSeen[static_cast<size_t>(worker)];
        out.clear();
        seenLocal.clear();
        auto& missOut = missRectsOf[static_cast<size_t>(worker)];
        missOut.clear();
        struct MissGuard {
            std::vector<MissRect>* prev;
            ~MissGuard() { g_missRectOut = prev; }
        } missGuard{g_missRectOut};
        g_missRectOut = &missOut;
        out.reserve(nLive / static_cast<size_t>(nThreads) * 2 + 8);
        long nSteps = 0;
        long nDone = 0;
        Arena& arena = arenas[static_cast<size_t>(worker)];
        auto const workStart = std::chrono::steady_clock::now();

        ExpandWorker wk{worker, out, seenLocal, nSteps, arena};
        for (int src = 0; src < nThreads; ++src) {
            int const srcWorker = (worker + src) % nThreads;
            auto const& srcList = part[static_cast<size_t>(srcWorker)];
            auto& cursor = partCursor[static_cast<size_t>(srcWorker)].v;
            size_t const srcN = srcList.size();
            for (;;) {
                size_t const peek = cursor.load(std::memory_order_relaxed);
                if (peek >= srcN) break;
                size_t const rem = srcN - peek;
                size_t const step = (nWorkers <= 1) ? chunk
                                  : (rem > static_cast<size_t>(nWorkers) * 64) ? std::min<size_t>(chunk, 16)
                                  : (rem > static_cast<size_t>(nWorkers) * 16) ? std::min<size_t>(chunk, 4)
                                                                               : size_t{1};
                size_t const chunkBegin = cursor.fetch_add(step, std::memory_order_relaxed);
                if (chunkBegin >= srcN) break;
                size_t const chunkEnd = std::min(srcN, chunkBegin + step);
                nDone += static_cast<long>(chunkEnd - chunkBegin);
                for (size_t k = chunkBegin; k < chunkEnd; ++k) {
                    expandNode(wk, srcList[k]);
                }
            }
        }
        // Scatter final surviving Node* pointers by mergeHash shard while still hot in this worker's cache.
        if (nWorkers > 1) {
            auto& myShards = shardLists[static_cast<size_t>(worker)];
            for (int s = 0; s < nWorkers; ++s) myShards[static_cast<size_t>(s)].clear();
            uint64_t const ns = static_cast<uint64_t>(nWorkers);
            bool const pow2 = (ns & (ns - 1)) == 0;
            uint64_t const mask = ns - 1;
            for (Node& node : out) {
                size_t const s = static_cast<size_t>(pow2 ? ((node.mergeHash >> 48) & mask)
                                                          : (((node.mergeHash >> 32) ^ node.mergeHash) % ns));
                myShards[s].push_back(&node);
            }
        }
        simulated.fetch_add(nSteps, std::memory_order_relaxed);
        busy[static_cast<size_t>(worker)] +=
                std::chrono::duration<double>(std::chrono::steady_clock::now() - workStart).count();
        nodesDone[static_cast<size_t>(worker)] += nDone;
    }

    // expands one live state: takes what its children need from it, then steps one child per input
    auto SearchRun::expandNode(ExpandWorker& wk, size_t i) -> void {
        Node& parent = *live[i];
        Game* const parentGame = parent.g;
        if (nThreads > 1) trigLocalize(*parentGame, localCtx[static_cast<size_t>(wk.worker)]);
        bool const holdingBefore = parentGame->p1.holdingJump;
        bool const holding2Before = parentGame->p2Btn;
        bool const twoButtons = parentGame->twoPlayerMode && parentGame->isDualMode;

        int const nCost = parent.cost;
        int const nFrag = parent.frag;
        int const nLastPress = parent.lastPress;
        int const nLastRelease = parent.lastRelease;
        int const nLastPress2 = parent.lastPress2;
        int const nLastRelease2 = parent.lastRelease2;
        int const nDebt = parent.debt;
        int const nPdebt = parent.pdebt;
        int const nOut = parent.outTicks;
        int const nBound = parent.boundTicks;
        int const nAway = parent.away;
        uint8_t const nFlyMiss = parent.flyMiss;
        char const parentMode = modeCharOf(parentGame->p1);
        float const nDebtX0 = parent.debtX0;
        float const nDebtX1 = parent.debtX1;
        float const nBackX = parent.backX;
        uint64_t const nBackSig = parent.backSig;
        uint64_t const nBackSigP = parent.backSigP;
        uint8_t const nBackN = parent.backN;
        int const nBackTick0 = parent.backTick0;
        Span const nSpan = parent.span;
        uint8_t const parentOwner = parent.owner;
        float const prevX = parentGame->p1.x;
        uint16_t const prevTp1 = parentGame->p1.tpCount;
        uint16_t const prevTp2 = parentGame->p2.tpCount;
        unsigned const prevItemChanges = parentGame->itemChanges;
        bool const persistWatch = opt.playedTicks && !parentGame->world->persistItemIds.empty();
        int const prevPersist = persistWatch ? trigPersistChanged(*parentGame) : 0;
        int const prevTraps = cues.traps.empty() ? 0 : trapsTouchedNear(*parentGame, cues, prevX);

        int itemV0[kMaxItemTargets] = {};
        for (size_t q = 0; q < itemTargets.size() && q < kMaxItemTargets; ++q)
            itemV0[q] = itemTargetGap(*parentGame, itemTargets[q]);
        int paceV0[8];
        for (size_t q = 0; q < paceItems.size() && q < 8; ++q)
            paceV0[q] = trigItemValue(*parentGame, paceItems[q].item);
        int monoV0[8] = {};
        for (size_t q = 0; q < monoGoals.size() && q < 8; ++q)
            monoV0[q] = trigItemValue(*parentGame, monoGoals[q].item);
        static thread_local std::vector<int> countV0;
        countV0.resize(countTargets.size());
        for (size_t q = 0; q < countTargets.size(); ++q) countV0[q] = trigItemValue(*parentGame, countTargets[q].item);
        uint32_t needMask = 0;
        for (size_t q = 0; q < needOff.size() && q < 32; ++q)
            if (trigGroupOn(*parentGame, needOff[q])) needMask |= 1u << q;
        bool const prevObbFragile = parentGame->obbGap < opt.fragileObbGap;
        float const prevHaz = parentGame->hazGap;
        float const prevSpeed = parentGame->p1.playerSpeed;
        SmallVec<std::pair<int, bool>, 8> openPortals;
        openClusters(*parentGame, prevX, cues, openPortals);
        bool const prevRotAmb = parentGame->rotAmb;
        RingList const prevRings1 = parentGame->p1.touchingRings;
        RingList prevRings2;
        if (parentGame->isDualMode) prevRings2 = parentGame->p2.touchingRings;
        bool const nRing = parent.ringSincePress;
        bool const nRing2 = parent.ringSincePress2;
        int const gapHere = gapNow;
        int const ringGapHere = (gapNow <= 1 || currentRung >= 3) ? 1 : ringGap;
        bool const canPress = holdingBefore || tick - nLastPress >= gapHere || (nRing && tick - nLastPress >= std::min(gapHere, ringGapHere));

        uint8_t acts[4];
        int nActs = 0;
        bool const canPress2 = holding2Before || tick - nLastPress2 >= gapHere || (nRing2 && tick - nLastPress2 >= std::min(gapHere, ringGapHere));
        bool const segMode = parentGame->p1.isDart && !twoButtons;
        int const minSeg = std::max(1, basePressGap / 3);
        for (int buttons = 0; buttons < (twoButtons ? 4 : 2); ++buttons) {
            if ((buttons & 1) && !canPress) continue;
            if ((buttons & 2) && !canPress2) continue;
            acts[nActs++] = static_cast<uint8_t>(buttons);
        }
        // High-TPS rung-0 action-stride: when tps > 240 on rung 0 and state has safe clearance,
        // coalesce branching decisions to stride ticks (instantly dropping to 1 near hazards/orbs/portals/pads/triggers).
        if (highTpsStride > 1 && currentRung == 0 && !twoButtons && !opt.playedTicks && nActs == 2 &&
            (tick % highTpsStride) != 0 && !fineNow && !zoneHold && !choiceHeld &&
            !hasClickCountGoal && clickZones.empty() && monoGoals.empty() && !parentGame->p1.controlsDisabled &&
            !parentGame->p1.isDashing && !parentGame->p1.isOnSlope && !parentGame->p1.wasOnSlope &&
            parentGame->p1.touchingRings.n == 0 && (!parentGame->isDualMode || parentGame->p2.touchingRings.n == 0) &&
            parentGame->hazGap > 18.f && parentGame->obbGap > 18.f) {
            bool nearEvent = false;
            float const look = 40.f;
            if (!cues.passX.empty()) {
                auto it = std::lower_bound(cues.passX.begin(), cues.passX.end(),
                                           std::make_pair(prevX - 30.f, -(1 << 30)));
                if (it != cues.passX.end() && it->first <= prevX + look) nearEvent = true;
            }
            if (!nearEvent && !ringX.empty()) {
                auto it = std::lower_bound(ringX.begin(), ringX.end(), prevX - 20.f);
                if (it != ringX.end() && *it <= prevX + look) nearEvent = true;
            }
            if (!nearEvent && !padX.empty()) {
                auto it = std::lower_bound(padX.begin(), padX.end(), prevX - 20.f);
                if (it != padX.end() && *it <= prevX + look) nearEvent = true;
            }
            if (!nearEvent && !choiceObjs.empty()) {
                auto it = std::lower_bound(choiceObjs.begin(), choiceObjs.end(), std::make_pair(prevX - 20.f, -1));
                if (it != choiceObjs.end() && it->first <= prevX + look) nearEvent = true;
            }
            if (!nearEvent && parentGame->trig.on) {
                for (TouchAction const& a : parentGame->trig.r().touches)
                    if (!a.stopped && !a.paused) {
                        nearEvent = true;
                        break;
                    }
            }
            if (!nearEvent) {
                acts[0] = holdingBefore ? 1 : 0;
                nActs = 1;
            }
        }
        // Safe rung-0 redundant-input pruning: in cube mode, when airborne, rising cleanly far from floor/ceiling,
        // not holding, not touching any ring, no ring ahead for buffering, no active touch/event triggers,
        // starting a brand-new midair press is deferred (completely relaxed on currentRung >= 1).
        if (currentRung == 0 && !twoButtons && nActs == 2 && acts[0] == 0 && acts[1] == 1 && !holdingBefore &&
            !parentGame->p1.isShip && !parentGame->p1.isBall && !parentGame->p1.isBird && !parentGame->p1.isDart &&
            !parentGame->p1.isRobot && !parentGame->p1.isSpider && !parentGame->p1.isSwing &&
            !parentGame->p1.isOnGround && !parentGame->p1.isOnGround2 && !parentGame->p1.isOnGround3 &&
            !parentGame->p1.isOnSlope && !parentGame->p1.isDashing && !parentGame->p1.isSideways &&
            !parentGame->p1.isGoingLeft && parentGame->p1.touchingRings.n == 0 &&
            parentGame->hazGap > 20.f && parentGame->obbGap > 20.f && !hasEventTrigger) {
            Player const& p = parentGame->p1;
            bool const rising = p.isUpsideDown ? (p.yVelocity < -2.5) : (p.yVelocity > 2.5);
            if (rising) {
                bool touchActive = false;
                if (parentGame->trig.on) {
                    for (TouchAction const& a : parentGame->trig.r().touches)
                        if (!a.stopped && !a.paused) {
                            touchActive = true;
                            break;
                        }
                }
                if (!touchActive) {
                    auto const freeY = cues.structure.empty() ? std::pair<float, float>{-1e30f, 1e30f}
                                                              : cues.structure.freeAt(p.x, p.y);
                    bool const clearVert = (p.y - freeY.first >= 36.f) && (freeY.second - p.y >= 36.f);
                    if (clearVert) {
                        auto it = std::lower_bound(ringX.begin(), ringX.end(), p.x - 20.f);
                        bool const orbNear = (it != ringX.end() && *it <= p.x + 120.f);
                        if (!orbNear) nActs = 1;
                    }
                }
            }
        }
        if (nActs > 1 && acts[0] == 0 && parentGame->p1.controlsDisabled &&
            (!parentGame->isDualMode || parentGame->p2.controlsDisabled) && nSpan.cdFrom >= 0 &&
            parentGame->tick - nSpan.cdFrom >= cutsceneTicks) {
            bool listening = false;
            if (parentGame->trig.on)
                for (TouchAction const& a : parentGame->trig.r().touches)
                    if (!a.stopped && !a.paused) {
                        listening = true;
                        break;
                    }
            if (!listening) nActs = 1;
        }
        unsigned relItemDelta = ~0u;
        uint32_t deadTakenP = 0;
        if (!deadPortals.empty())
            for (size_t q = 0; q < deadPortals.size(); ++q)
                if (!deadPortals[q].off && std::fabs(deadPortals[q].x - parentGame->p1.x) < 160.f &&
                    portalTakenBy(*parentGame, deadPortals[q].idx))
                    deadTakenP |= 1u << q;
        uint32_t deadChoiceP = 0;
        for (size_t q = 0; q < deadChoices.size(); ++q) {
            DeadChoice const& choice = deadChoices[q];
            if (choice.off || parentGame->p1.x < choice.x0 - 150.f || parentGame->p1.x > choice.x1 + 150.f) continue;
            for (int orb : choice.orbs)
                if (auto const* state = parentGame->osFind(orb); state && state->activated) {
                    deadChoiceP |= 1u << q;
                    break;
                }
        }

        uint32_t touchAvoidP = 0;
        for (size_t q = 0; q < avoidTouches.size() && q < 32; ++q) {
            AvoidTouch const& avoid = avoidTouches[q];
            if (!avoid.off && std::fabs(avoid.x - parentGame->p1.x) < 600.f && trigActivatedBit(*parentGame, avoid.idx))
                touchAvoidP |= 1u << q;
        }

        ParentInfo pn{i,           parent,         parentGame,    holdingBefore,   holding2Before,
                    nCost,         nFrag,          nLastPress,    nLastRelease,    nLastPress2,
                    nLastRelease2, nDebt,          nPdebt,        nOut,            nBound,
                    nAway,         nFlyMiss,       parentMode,    nDebtX0,         nDebtX1,
                    nBackX,        nBackSig,       nBackSigP,     nBackN,          nBackTick0,
                    nSpan,         parentOwner,    prevX,         prevTp1,         prevTp2,
                    prevItemChanges, persistWatch, prevPersist,   prevTraps,       itemV0,
                    paceV0,        monoV0,         countV0,        needMask,      prevObbFragile,  prevHaz,
                    prevSpeed,     openPortals,    prevRotAmb,    prevRings1,      prevRings2,
                    nRing,         nRing2,         acts,          nActs,           segMode,
                    minSeg,        relItemDelta,   deadTakenP,    deadChoiceP,     touchAvoidP};
        if (!choiceObjs.empty()) {
            float const px = parentGame->p1.x;
            auto lo = std::lower_bound(choiceObjs.begin(), choiceObjs.end(), std::make_pair(px - 200.f, -1));
            auto hi = std::lower_bound(lo, choiceObjs.end(), std::make_pair(px + 200.f, -1));
            pn.choiceLo = static_cast<size_t>(lo - choiceObjs.begin());
            pn.choiceHi = std::min(static_cast<size_t>(hi - choiceObjs.begin()), pn.choiceLo + 256);
            for (size_t k = pn.choiceLo; k < pn.choiceHi; ++k)
                if (auto const* state = parentGame->osFind(choiceObjs[k].second); state && state->activated)
                    pn.choiceAct[(k - pn.choiceLo) >> 6] |= 1ull << ((k - pn.choiceLo) & 63);
        }
        for (int ai = 0; ai < nActs; ++ai) {
            expandAction(wk, pn, ai);
        }
    }

    // steps the child of input acts[ai] and scores it; a child that dies or is dropped is not kept
    auto SearchRun::expandAction(ExpandWorker& wk, ParentInfo& pn, int ai) -> void {
        ChildStep c{};
        stepChild(wk, pn, ai, c);
        applyLearnedKills(wk, pn, ai, c);
        checkPresence(wk, pn, ai, c);
        checkStuckAndMenus(wk, pn, ai, c);
        checkEscape(wk, pn, ai, c);
        checkFlyMiss(wk, pn, ai, c);
        checkGoals(wk, pn, ai, c);
        checkLoopBack(wk, pn, ai, c);
        checkExtent(wk, pn, ai, c);
        if (!dropDead(wk, pn, ai, c)) return;
        makeChild(wk, pn, ai, c);
        addInputCosts(wk, pn, ai, c);
        finishChild(wk, pn, ai, c);
    }

    // steps the child: the last input reuses the parent's game, the others a copy from the worker's arena
    auto SearchRun::stepChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        c.act = pn.acts[ai];
        c.hold = (c.act & 1) != 0;
        c.isPress = (c.hold && !pn.holdingBefore) || ((c.act & 2) && !pn.holding2Before);
        if (ai == pn.nActs - 1)
            c.game = pn.parentGame;
        else {
            c.game = wk.arena.alloc();
            *c.game = *pn.parentGame;
        }
        stepTick(*c.game, c.act);
        ++wk.nSteps;
        if (c.act == 0) pn.relItemDelta = c.game->itemChanges - pn.prevItemChanges;
        c.inEndZone = c.game->p1.x >= cues.endZoneX;
    }

    // kills the child where the search learned it must not go: doomed void, dead portals, avoided objects, loop zones, trap corridors and jumps back into the part already played
    auto SearchRun::applyLearnedKills(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        if (!c.game->died && !c.game->isDualMode && !c.inEndZone && c.game->p1.x < cues.voidEndX &&
            cues.voidHull.doomed(c.game->p1) && (c.game->p1.isUpsideDown || pn.nAway >= 0 || !cues.presence.ok()))
            c.game->died = true;

        if (!c.game->died && !deadPortals.empty())
            for (size_t q = 0; q < deadPortals.size(); ++q) {
                DeadPortal const& portal = deadPortals[q];
                if (portal.off || (pn.deadTakenP >> q) & 1u || std::fabs(portal.x - c.game->p1.x) >= 150.f) continue;
                if (portalTakenBy(*c.game, portal.idx)) {
                    c.game->died = true;
                    c.game->killerUid = kDeadPortalKiller;
                    break;
                }
            }

        if (!c.game->died && !avoidTouches.empty())
            for (size_t q = 0; q < avoidTouches.size() && q < 32; ++q) {
                AvoidTouch const& avoid = avoidTouches[q];
                if (avoid.off || (pn.touchAvoidP >> q) & 1u || std::fabs(avoid.x - c.game->p1.x) >= 600.f) continue;
                if (trigActivatedBit(*c.game, avoid.idx)) {
                    c.game->died = true;
                    c.game->killerUid = kAvoidTouchKiller;
                    break;
                }
            }

        if (!c.game->died && !deadChoices.empty())
            for (size_t q = 0; q < deadChoices.size() && !c.game->died; ++q) {
                DeadChoice const& choice = deadChoices[q];
                if (choice.off || (pn.deadChoiceP >> q) & 1u || c.game->p1.x < choice.x0 - 150.f ||
                    c.game->p1.x > choice.x1 + 150.f)
                    continue;
                for (int orb : choice.orbs)
                    if (auto const* state = c.game->osFind(orb); state && state->activated) {
                        c.game->died = true;
                        c.game->killerUid = kDeadChoiceKiller;
                        break;
                    }
            }

        if (!c.game->died && !avoidUids.empty()) {
            for (int uid : c.game->p1.ringRelatedSet)
                if (std::binary_search(avoidUids.begin(), avoidUids.end(), uid)) {
                    c.game->died = true;
                    c.game->killerUid = uid;
                    break;
                }
            if (!c.game->died && c.game->isDualMode)
                for (int uid : c.game->p2.ringRelatedSet)
                    if (std::binary_search(avoidUids.begin(), avoidUids.end(), uid)) {
                        c.game->died = true;
                        c.game->killerUid = uid;
                        break;
                    }
        }

        if (!c.game->died && !loopZones.empty() && !c.game->isPlatformer)
            for (auto const& z : loopZones)
                if (c.game->p1.x >= z.x0 && c.game->p1.x <= z.x1 && std::fabs(c.game->p1.y - z.y) <= 45.f) {
                    c.game->died = true;
                    c.game->killerUid = 0;
                    break;
                }

        if (!c.game->died && !trapCorr.empty() && !c.game->isPlatformer && !c.inEndZone)
            for (auto const& corr : trapCorr) {
                if (corr.off) continue;
                long const col = static_cast<long>(std::floor((c.game->p1.x - corr.x0) / 30.f));
                if (col < 0 || col >= static_cast<long>(corr.band.size())) continue;
                auto const& band = corr.band[static_cast<size_t>(col)];
                if (c.game->p1.y >= band[0] && c.game->p1.y <= band[1] &&
                    (corr.modes[static_cast<size_t>(col)] & modeBitOf(c.game->p1))) {
                    c.game->died = true;
                    c.game->killerUid = kTrapKiller;
                    break;
                }
            }

        if (!c.game->died && revisitOn && !c.game->isDualMode && c.game->p1.x < pn.prevX - kRevisitJump && !c.game->isPlatformer &&
            revisited(*c.game)) {
            bool ok = false;
            for (auto const& z : revisitOk)
                if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                    ok = true;
                    break;
                }
            if (!ok) {
                c.game->died = true;
                c.game->killerUid = kRevisitKiller;
                revisitKillsOf[static_cast<size_t>(wk.worker)].push_back(c.game->p1.x);
            }
        }
    }

    // counts the ticks the child spends away from every object of the level, and kills it after too many
    auto SearchRun::checkPresence(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        c.cAway = pn.nAway;
        if (!c.game->died && cues.presence.ok() && !c.game->isPlatformer &&
            !(c.game->world->twoPlayer && c.game->isDualMode)) {
            int const presence1 =
                    c.inEndZone ? 1 : cues.presence.any(*c.game, c.game->p1.x, c.game->p1.y, opt.awayRx, opt.awayRy);
            int const presence2 =
                    (c.inEndZone || !c.game->isDualMode || presence1 == 0)
                            ? 1
                            : cues.presence.any(*c.game, c.game->p2.x, c.game->p2.y, opt.awayRx, opt.awayRy);
            bool const present = presence1 != 0 && presence2 != 0;
            bool const real = presence1 == 1 && presence2 == 1;
            c.cAway = !present ? (pn.nAway < 0 ? -1 : pn.nAway + 1) : (real || pn.nAway >= 0) ? 0 : -1;
            bool inZone = false;
            for (auto const& z : awayZones)
                if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                    inZone = true;
                    break;
                }
            if (!present && pn.nAway >= 0 && inZone) {
                auto falling = [](Player const& p) {
                    if (p.isShip || p.isBird || p.isDart || p.isSwing || p.isSideways || p.isOnGround) return false;
                    return (p.isUpsideDown ? p.yVelocity : -p.yVelocity) >= 10.0;
                };
                bool const fallOk1 = presence1 != 0 || falling(c.game->p1);
                bool const fallOk2 = !c.game->isDualMode || presence1 == 0
                                    ? (!c.game->isDualMode || falling(c.game->p2) ||
                                    cues.presence.any(*c.game, c.game->p2.x, c.game->p2.y, opt.awayRx, opt.awayRy) != 0)
                                    : (presence2 != 0 || falling(c.game->p2));
                if (fallOk1 && fallOk2) c.cAway = pn.nAway;
            }
            if (!present &&
                (c.game->p1.tpCount != pn.prevTp1 || (c.game->isDualMode && c.game->p2.tpCount != pn.prevTp2)))
                c.cAway = -1;
            if (c.cAway > 0) {
                int limit = awayKill;
                for (auto const& z : awayZones)
                    if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                        limit *= 4;
                        break;
                    }
                bool free = false;
                for (auto const& z : awayFreeZones)
                    if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                        free = true;
                        break;
                    }
                if (c.cAway > limit && !free) {
                    c.game->died = true;
                    c.game->killerUid = kAwayKiller;
                    awayKillsOf[static_cast<size_t>(wk.worker)].push_back(c.game->p1.x);
                }
            }
        }
    }

    // stuck and must-take rules, menus and the menu goal
    auto SearchRun::checkStuckAndMenus(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        c.cSpan = pn.nSpan;
        for (size_t k = pn.choiceLo; k < pn.choiceHi; ++k) {
            if ((pn.choiceAct[(k - pn.choiceLo) >> 6] >> ((k - pn.choiceLo) & 63)) & 1u) continue;
            auto const* state = c.game->osFind(choiceObjs[k].second);
            if (!state || !state->activated) continue;
            Obj const& o = c.game->world->objs[static_cast<size_t>(choiceObjs[k].second)];
            int const mode = o.ringSpawnOnly ? 2 : (o.tf(Obj::TF_ActivateGroup) ? 1 : 0);
            c.cSpan.choiceSig += KeyHash::splitmix(static_cast<uint64_t>(c.game->world->trigOf(o).targetGroup) * 4u + static_cast<uint64_t>(mode));
            c.cSpan.choiceTick = c.game->tick;
        }
        if (!c.game->isPlatformer && !c.inEndZone && c.game->trig.on)
            c.cSpan.touchCheck(trigTouchSig(*c.game), c.game->tick);
        c.escCostNow = 0;
        if (c.game->p1.controlsDisabled && c.cSpan.tick >= 0) c.cSpan.tick = c.game->tick;
        if (!c.game->p1.controlsDisabled)
            c.cSpan.cdFrom = -1;
        else if (c.cSpan.cdFrom < 0)
            c.cSpan.cdFrom = c.game->tick;
        else if (!c.game->died && !c.game->completed && c.game->tick - c.cSpan.cdFrom > stallTicks) {
            c.game->died = true;
            c.game->killerUid = kStallKiller;
        }
        if (!c.game->died && stuckKill > 0 && !c.game->isPlatformer && !c.inEndZone &&
            c.cSpan.step(c.game->p1.x, c.game->p1.y, c.game->tick, stuckKill, opt.stuckMargin, c.game->p1.isGoingLeft)) {
            c.game->died = true;
            c.game->killerUid = kStuckKiller;
            stuckKillsOf[static_cast<size_t>(wk.worker)].push_back(c.game->p1.x);
        }
        if (!c.game->died && monoPruneOn && !monoGoals.empty() && !c.game->isPlatformer && c.game->trig.on) {
            for (MonoGoal const& mg : monoGoals) {
                if (c.game->p1.x <= mg.endX + 60.f && trigItemValue(*c.game, mg.item) > mg.hardMax) {
                    c.game->died = true;
                    c.game->killerUid = kMonoOvershootKiller;
                    break;
                }
            }
        }

        if (!c.game->died && !mustTakes.empty() && !c.game->isPlatformer &&
            (c.game->p1.x > pn.prevX || (c.game->p1.isGoingLeft && c.game->p1.x < pn.prevX && pn.prevX - c.game->p1.x < 100.f)))
            for (auto const& mustTake : mustTakes) {
                bool const crossed = c.game->p1.isGoingLeft
                                             ? (pn.prevX > mustTake.passX && c.game->p1.x <= mustTake.passX)
                                             : (pn.prevX < mustTake.passX && c.game->p1.x >= mustTake.passX);
                if (!crossed) continue;
                World::PortalCluster const& cluster = clusterOf(cues, mustTake.cluster);
                bool active = false;
                for (int member : cluster.members)
                    if (!c.game->obj(member).disabled()) {
                        active = true;
                        break;
                    }
                if (active && !clusterTaken(*c.game, cluster)) {
                    c.game->died = true;
                    c.game->killerUid = kMustKiller;
                    break;
                }
            }
        if (!c.game->died && (!c.game->world->menus.empty() || !c.game->world->ldmTouch.empty())) {
            if (menuViolation(*c.game)) {
                c.game->died = true;
                c.game->killerUid = kMenuKiller;
            } else if (opt.menuGoal && menuGoalReached(*c.game))
                c.game->completed = true;
        }
    }

    // escape rules: the child left the level's structure above or below (cost, then kill)
    auto SearchRun::checkEscape(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        bool const dual2P = c.game->world->twoPlayer && c.game->isDualMode;
        bool const escOn =
                (escapeKill > 0 || opt.escapeCost > 0) && !c.game->died && !c.game->isPlatformer && !c.inEndZone && !dual2P;
        bool const roofOn = opt.escapeRoofCost > 0 && !c.game->died && !c.game->isPlatformer && !c.inEndZone && !dual2P;
        if (!c.game->died && !c.game->isPlatformer && !c.inEndZone) c.cSpan.tpNote(*c.game);
        int const escSide = (escOn || roofOn) ? escapeSide(*c.game, c.cSpan) : 0;
        if (escOn) c.cSpan.escStep(escSide == 2 || (escSide == 1 && opt.escapeRoof), 0);
        if (escOn && opt.escapeCost > 0 && c.cSpan.esc > 2 * escapeGrace) c.escCostNow = opt.escapeCost;
        if (roofOn) {
            c.cSpan.roofStep(escSide == 1);
            if (c.cSpan.escR > 2 * escapeGrace) c.escCostNow += opt.escapeRoofCost;
        }
        bool escOk = false;
        if (escOn && escapeKill > 0 && c.cSpan.esc > 2 * escapeKill)
            for (auto const& z : escOkZones)
                if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                    escOk = true;
                    break;
                }
        if (escOn && escapeKill > 0 && c.cSpan.esc > 2 * escapeKill && !escOk) {
            c.game->died = true;
            c.game->killerUid = kEscapeKiller;
            escapeKillsOf[static_cast<size_t>(wk.worker)].push_back(c.game->p1.x);
        }
    }

    // flying modes: counts the portal exits the child flew past, cost then kill
    auto SearchRun::checkFlyMiss(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        c.cFlyMiss = pn.nFlyMiss;
        c.flyMissPenalty = 0;
        if (modeCharOf(c.game->p1) != pn.parentMode || c.game->isDualMode) c.cFlyMiss = 0;
        if (opt.flyMissKill > 0 && !c.game->died && !c.inEndZone) {
            int const flyMisses = flyExitMisses(
                    *c.game, pn.prevX, cues,
                    opt.outsideMiss && (c.cSpan.escR > 2 * escapeGrace || c.cSpan.esc > 2 * escapeGrace),
                    opt.flyMissWaveOnly, opt.flyMissWaveOnly ? opt.waveMissReach : 1e30f);
            if (flyMisses > 0) {
                c.cFlyMiss = static_cast<uint8_t>(std::min(250, c.cFlyMiss + flyMisses));
                if (c.cFlyMiss >= opt.flyMissKill) {
                    bool ok = false;
                    for (auto const& z : flyOkZones)
                        if (c.game->p1.x >= z.first && c.game->p1.x <= z.second) {
                            ok = true;
                            break;
                        }
                    if (!ok) {
                        c.game->died = true;
                        c.game->killerUid = kFlyKiller;
                    } else if (opt.flyMissWaveOnly) {
                        c.flyMissPenalty += 10 * opt.missedPortalCost * flyMisses;
                    }
                }
            }
        }
    }

    // kills the child when it passes an item target or a group goal that is not done
    auto SearchRun::checkGoals(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        if (!c.game->died)
            for (size_t q = 0; q < itemTargets.size() && q < kMaxItemTargets; ++q) {
                ItemTarget const& target = itemTargets[q];
                bool const missed =(target.cmp >= 0 || target.avoid)
                                ? pn.prevX < target.x && c.game->p1.x >= target.x && itemTargetGap(*c.game, target) != 0
                                : pn.prevX < target.x + 60.f && c.game->p1.x >= target.x + 60.f && !trigGroupOn(*c.game, target.group);
                if (missed) {
                    c.game->died = true;
                    c.game->killerUid = pn.parentGame->world->objs[static_cast<size_t>(target.idx)].uid;
                    break;
                }
            }

        if (!c.game->died)
            for (auto const& goal : groupGoals) {
                if (!(pn.prevX < goal.checkX && c.game->p1.x >= goal.checkX)) continue;
                bool ok = trigGroupOn(*c.game, goal.group);
                for (size_t k = 0; k < goal.acts.size() && !ok; ++k) {
                    Obj const& counter = pn.parentGame->world->objs[static_cast<size_t>(goal.acts[k])];
                    if (trigGroupDisabled(*c.game, counter)) continue;
                    ObjTrig const& ct = pn.parentGame->world->trigOf(counter);
                    int const value = trigItemValue(*c.game, std::clamp(ct.itemID, 0, 9999));
                    bool satisfied;
                    if (counter.id == ObjId::CountTrigger)
                        satisfied = ct.count >= 0 ? value >= ct.count : value <= ct.count;
                    else
                        satisfied = ct.compare == 0   ? value == ct.count : ct.compare == 1 ? value > ct.count : value < ct.count;
                    if (satisfied) ok = true;
                }
                if (!ok) {
                    c.game->died = true;
                    c.game->killerUid = 0;
                    break;
                }
            }
    }

    // a child sent back more than 300 units: kills it when it loops on the same spot and trigger state
    auto SearchRun::checkLoopBack(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        c.cBackX = pn.nBackX;
        c.cBackSig = pn.nBackSig;
        c.cBackSigP = pn.nBackSigP;
        c.cBackN = pn.nBackN;
        c.cBackTick0 = pn.nBackTick0;
        if (!c.game->died && !c.game->isPlatformer && backPortalsOn && c.game->p1.x < pn.prevX - 300.f)
            for (auto const& bp : backPortals)
                if (std::fabs(pn.prevX - bp.sx) < 150.f && std::fabs(c.game->p1.x - bp.dx) < 150.f && std::fabs(c.game->p1.y - bp.dy) < 150.f) {
                    c.game->died = true;
                    c.game->killerUid = kSeedLoopKiller;
                    return;
                }
        if (!c.game->died && !c.game->isPlatformer && c.game->p1.x < pn.prevX - 300.f) {
            uint64_t const sigP = loopSig(*c.game, false);
            uint64_t const sig = loopSig(*c.game, true);
            bool const sameSpot = std::fabs(c.game->p1.x - pn.nBackX) < 2.f && sigP == pn.nBackSigP;
            c.cBackN = sameSpot ? static_cast<uint8_t>(std::min(pn.nBackN + 1, 250)) : uint8_t{1};
            if (!sameSpot) c.cBackTick0 = c.game->tick;
            if ((sameSpot && sig == pn.nBackSig) || c.cBackN >= 3) {
                c.game->died = true;
                c.game->killerUid = 0;
                loopStartsOf[static_cast<size_t>(wk.worker)].push_back(c.cBackTick0);
                loopZonesOf[static_cast<size_t>(wk.worker)].push_back(LoopZone{c.game->p1.x, pn.prevX, c.game->p1.y});
            }
            c.cBackX = c.game->p1.x;
            c.cBackSig = sig;
            c.cBackSigP = sigP;
        }
    }

    // free modes: kills a wave that stays outside the level's extent
    auto SearchRun::checkExtent(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        if (!c.game->died && c.game->isFreeMode && opt.extentCost > 0 && !c.game->isPlatformer && !c.inEndZone &&
            pn.nOut >= freeOutKill && c.game->p1.isDart && outsideExtent(*c.game, cues.extent, opt.extentMargin) &&
            !movedGameplayNear(*c.game, cues.extent, opt.extentMargin)) {
            c.game->died = true;
            c.game->killerUid = 0;
        }
    }

    // a dead child is only counted (its killer is kept for the back off)
    auto SearchRun::dropDead(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> bool {
        c.cOwner = c.game == pn.parentGame ? pn.parentOwner : static_cast<uint8_t>(wk.worker);
        if (c.game->died) {
            if (dbgHoldTrack && pn.parent.dbgHold && c.hold)
                std::fprintf(stderr, "[hold] tick %d : the held lineage dies (uid %d) x=%.1f y=%.1f\n", tick,
                            c.game->killerUid, c.game->p1.x, c.game->p1.y);
            killersOf[static_cast<size_t>(wk.worker)].push_back(c.game->killerUid);
            if (c.game == pn.parentGame)
                arenas[c.cOwner].releaseDeferred(wk.worker, c.game);
            else if (c.cOwner == wk.worker)
                wk.arena.release(c.game);
            else
                arenas[c.cOwner].releaseFrom(wk.worker, c.game);
            return false;
        }
        return true;
    }

    // creates the node of the child with the costs inherited from its parent
    auto SearchRun::makeChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        wk.out.emplace_back();
        c.child = &(wk.out.back());
        c.child->dbgHold = (pn.parent.dbgHold && c.hold) ? 1 : 0;
        c.child->g = c.game;
        c.child->owner = c.cOwner;
        c.child->parent = static_cast<int>(pn.i);
        c.child->action = c.act;
        c.child->cost = pn.nCost;
        c.child->frag = pn.nFrag;
        c.child->debt = pn.nDebt;
        c.child->debtX0 = pn.nDebtX0;
        c.child->debtX1 = pn.nDebtX1;
        c.child->pdebt = pn.nPdebt;
        c.child->away = c.cAway;
        if (c.cAway > 0 && opt.awayCost > 0) c.child->cost += opt.awayCost;
        c.child->backX = c.cBackX;
        c.child->backSig = c.cBackSig;
        c.child->backSigP = c.cBackSigP;
        c.child->backN = c.cBackN;
        c.child->backTick0 = c.cBackTick0;
        c.child->span = c.cSpan;
        c.child->flyMiss = c.cFlyMiss;
    }

    // costs of the inputs (preferFewInputs): presses, missed groups, orbs and pads
    auto SearchRun::addInputCosts(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        if (opt.preferFewInputs) {
            if (pn.needMask)
                for (size_t q = 0; q < needOff.size() && q < 32; ++q)
                    if ((pn.needMask >> q & 1u) && !trigGroupOn(*c.game, needOff[q]))
                        c.child->cost -= opt.missedSpeedCost;

            if (c.isPress) {
                bool const itemChanged =
                        (c.game->itemChanges - pn.prevItemChanges) != (pn.relItemDelta == ~0u ? 0u : pn.relItemDelta);
                bool rewarded = false;
                bool blocked = false;
                if (itemChanged && !trapWin.empty())
                    for (auto const& win : trapWin)
                        if (c.game->p1.x >= win.first && c.game->p1.x <= win.second) {
                            blocked = true;
                            break;
                        }
                if (itemChanged && c.game->p1.x > itemRewardUntilX && !c.game->isPlatformer) blocked = true;
                if (itemChanged && !blocked && !countTargets.empty() && !c.game->isPlatformer) {
                    bool counted = false;
                    bool closer = false;
                    for (size_t q = 0; q < countTargets.size(); ++q) {
                        auto const& target = countTargets[q];
                        if (std::any_of(monoGoals.begin(), monoGoals.end(),
                                        [&](MonoGoal const& mg) { return mg.item == target.item; }))
                            continue;
                        int const v1 = trigItemValue(*c.game, target.item);
                        int const v0 = pn.countV0[q];
                        if (v0 == v1) continue;
                        counted = true;
                        bool const live =
                                target.instant ? target.x >= c.game->p1.x - 60.f : target.x <= c.game->p1.x + 30.f;
                        if (live && std::abs(v1 - target.count) < std::abs(v0 - target.count)) {
                            closer = true;
                            break;
                        }
                    }
                    if (counted && closer) rewarded = true;
                }

                if (rewarded && !paceItems.empty() && !c.game->isPlatformer) {
                    bool anyPace = false;
                    bool ahead = false;
                    for (size_t q = 0; q < paceItems.size() && q < 8; ++q) {
                        int const value = trigItemValue(*c.game, paceItems[q].item);
                        if (value == pn.paceV0[q]) continue;
                        anyPace = true;
                        auto const& thresholds = paceItems[q].th;
                        auto it =
                                std::lower_bound(thresholds.begin(), thresholds.end(),
                                                std::make_pair(c.game->p1.x - 60.f, std::numeric_limits<int>::min()));
                        if (it == thresholds.end()) {
                            ahead = true;
                            continue;
                        }
                        float const sx = start.p1.x;
                        float const span = std::max(it->first - sx, 1.f);
                        float const expected =
                                static_cast<float>(it->second) * std::clamp((c.game->p1.x - sx) / span, 0.f, 1.f);
                        if (static_cast<float>(value) > std::ceil(expected))
                            ahead = true;
                        else {
                            ahead = false;
                            break;
                        }
                    }
                    if (anyPace && ahead) rewarded = false;
                }

                int movedAway = 0;
                for (size_t q = 0; q < itemTargets.size() && q < kMaxItemTargets; ++q) {
                    ItemTarget const& target = itemTargets[q];
                    if (c.game->p1.x >= target.x + 60.f) continue;
                    int const d0 = pn.itemV0[q];
                    int const d1 = itemTargetGap(*c.game, target);
                    if (d1 == d0) continue;
                    if (d1 < d0)
                        rewarded = true;
                    else if (d1 > d0) {
                        rewarded = false;
                        ++movedAway;
                    }
                }
                if (c.isPress && !monoGoals.empty() && !c.game->isPlatformer && c.game->trig.on) {
                    for (size_t q = 0; q < monoGoals.size() && q < 8; ++q) {
                        MonoGoal const& mg = monoGoals[q];
                        if (!mg.clickDriven || !(mg.endX > mg.startX + 100.f) || c.game->p1.x < mg.startX ||
                            c.game->p1.x > mg.endX)
                            continue;
                        int const v1 = trigItemValue(*c.game, mg.item);
                        if (v1 > pn.monoV0[q]) {
                            float const frac = std::clamp((c.game->p1.x - mg.startX) / (mg.endX - mg.startX), 0.f, 1.f);
                            float const expected = static_cast<float>(mg.targetCount) * frac;
                            if (v1 > mg.hardMax) {
                                rewarded = false;
                                ++movedAway;
                            } else if (static_cast<float>(v1) < expected - 8.f) {
                                // Neutralize pressCost only when clearly behind pace.
                                c.child->cost -= opt.pressCost;
                            } else if (frac < 0.97f && static_cast<float>(v1) > expected) {
                                // Preserve click headroom before the final stretch (monotone counters cannot un-click).
                                c.child->cost += opt.pressCost * 2;
                            }
                        }
                    }
                }
                int pressCostNow = opt.pressCost;
                bool const clickLimited = hasClickCountGoal || !monoGoals.empty();
                if (opt.humanClicks && !clickLimited && currentRung <= 1 && !rewarded) {
                    bool const flyNow = c.game->p1.isShip || c.game->p1.isDart || c.game->p1.isBird || c.game->p1.isSwing;
                    int const comfortableGap = scaleTicks(14);
                    int const spamGap = scaleTicks(10);
                    bool const p1Press = (c.hold && !pn.holdingBefore);
                    int const pressInt = p1Press ? (tick - pn.nLastPress) : (tick - pn.nLastPress2);
                    int const relInt = p1Press ? (tick - pn.nLastRelease) : (tick - pn.nLastRelease2);
                    if (pressInt >= comfortableGap && relInt >= scaleTicks(4)) {
                        pressCostNow = flyNow ? 1 : opt.pressCost;
                    } else if (pressInt < spamGap || relInt < scaleTicks(3)) {
                        double const spamDef = std::max(
                            static_cast<double>(spamGap - std::min(pressInt, spamGap)),
                            static_cast<double>(scaleTicks(3) - std::min(relInt, scaleTicks(3))) * 2.0) /
                            std::max(0.01, tpsScale);
                        pressCostNow = opt.pressCost + 18 + static_cast<int>(std::lround(spamDef * 10.0));
                    } else {
                        double const nearDef = static_cast<double>(comfortableGap - pressInt) / std::max(0.01, tpsScale);
                        pressCostNow = opt.pressCost + static_cast<int>(std::lround(nearDef * 1.5));
                    }
                }
                c.child->cost += rewarded ? -opt.pressCost : pressCostNow;
                if (movedAway) c.child->cost += opt.missedSpeedCost * movedAway;
            }
            if (!monoGoals.empty() && !c.game->isPlatformer && c.game->trig.on) {
                for (size_t q = 0; q < monoGoals.size() && q < 8; ++q) {
                    MonoGoal const& mg = monoGoals[q];
                    if (!mg.clickDriven || !(mg.endX > mg.startX + 100.f) || c.game->p1.x < mg.startX ||
                        c.game->p1.x > mg.endX)
                        continue;
                    int const val = trigItemValue(*c.game, mg.item);
                    float const frac = std::clamp((c.game->p1.x - mg.startX) / (mg.endX - mg.startX), 0.f, 1.f);
                    float const expected = static_cast<float>(mg.targetCount) * frac;
                    if (val > mg.hardMax)
                        c.child->cost += 200;
                    else if (frac < 0.97f && static_cast<float>(val) > expected + 2.f)
                        c.child->cost += 2;
                    else if (static_cast<float>(val) < expected - 12.f)
                        c.child->cost += 1;
                }
            }

            if (c.game->tickGap < opt.fragileGap) c.child->frag += opt.fragileCost;
            if (c.game->obbGap < opt.fragileObbGap && !pn.prevObbFragile && !fineNow)
                c.child->cost += opt.fragileObbCost;
            if (opt.humanClicks && currentRung <= 1 && !c.inEndZone && !hasClickCountGoal && monoGoals.empty() &&
                (tick % std::max(1, highTpsStride)) == 0) {
                Player const& hp = c.game->p1;
                bool const flyNow = hp.isShip || hp.isDart || hp.isBird || hp.isSwing;
                if (flyNow) {
                    double const tickW = (tpsScale < 1.0) ? (1.0 / tpsScale) : 1.0;
                    float minGap = std::min(c.game->hazGap, c.game->obbGap);
                    float tunnelH = 1e30f;
                    if (!cues.structure.empty() && !hp.isSideways) {
                        auto const fy = cues.structure.freeAt(hp.x, hp.y);
                        if (fy.first > -1e29f && fy.second < 1e29f) {
                            tunnelH = fy.second - fy.first;
                            if (tunnelH > 0.f && tunnelH <= 300.f) {
                                float const halfH = playerRect(hp).h * 0.5f;
                                float const wallGap =
                                        std::max(0.f, std::min(hp.y - halfH - fy.first, fy.second - (hp.y + halfH)));
                                minGap = std::min(minGap, wallGap);
                            }
                        }
                    }
                    if (minGap < 18.f) {
                        float const clamped = std::max(0.f, minGap);
                        float const frac = (18.f - clamped) / 18.f;
                        c.child->cost += static_cast<int>(std::lround(frac * frac * 12.0f * tickW));
                    }
                    // Straight-fly smoothing: keep flying modes near tunnel center and damp oscillation.
                    if (tunnelH <= 210.f && !hp.isDart && !cues.structure.empty() && !hp.isSideways) {
                        auto const fy = cues.structure.freeAt(hp.x, hp.y);
                        if (fy.first > -1e29f && fy.second < 1e29f) {
                            float const off = std::fabs(hp.y - 0.5f * (fy.first + fy.second));
                            if (off > 6.f)
                                c.child->cost += static_cast<int>(std::lround(std::min(4.0, (off - 6.f) * 0.12) * tickW));
                        }
                        double const absVy = std::fabs(hp.yVelocity);
                        if (absVy > 1.2)
                            c.child->cost += static_cast<int>(std::lround(std::min(6.0, (absVy - 1.2) * 1.1) * tickW));
                    }
                }
            }
            if (opt.antiSecretWay && !hasClickCountGoal && monoGoals.empty() && currentRung <= 2 && !c.inEndZone &&
                !c.game->isPlatformer && !c.game->p1.isSideways && !(c.game->world->twoPlayer && c.game->isDualMode) &&
                !c.cSpan.tpRecent(false, c.game->tick)) {
                if ((tick % std::max(1, highTpsStride)) == 0) {
                    int const envPen = cues.structure.intentPenalty(c.game->p1);
                    if (envPen > 0 &&
                        !(c.game->trig.on && trigMovedGameplayIn(*c.game, c.game->p1.x - 150.f, c.game->p1.x + 150.f,
                                                                 c.game->p1.y - 120.f, c.game->p1.y + 120.f))) {
                        double const tickW = (tpsScale < 1.0) ? (1.0 / tpsScale) : 1.0;
                        c.child->cost += static_cast<int>(std::lround(static_cast<double>(envPen) * tickW));
                    }
                }
                int const bypassPen = antiSecretBypassCost(*c.game, pn.prevX, cues, opt);
                if (bypassPen > 0) c.child->cost += bypassPen;
            }
            if (!fineNow && c.game->hazGap < opt.tightGap && !(pn.prevHaz < opt.tightGap))
                c.child->cost += opt.tightCost;
            if (!fineNow && c.game->hazGap < opt.tightGap2 && !(pn.prevHaz < opt.tightGap2))
                c.child->cost += opt.tightCost2;
            if (opt.lateSpeedCost > 0 && c.game->p1.playerSpeed != pn.prevSpeed)
                c.child->cost += lateSpeedCost(*c.game, pn.prevX, cues, opt);
            if (c.game->rotAmb && !pn.prevRotAmb) c.child->cost += opt.rotAmbCost;
            if (opt.missedOrbCost > 0 && (pn.prevRings1.n || pn.prevRings2.n) && !fineNow)
                c.child->cost += missedOrbsCost(*c.game, pn.prevRings1, pn.prevRings2, opt,
                                                optionalOrbs.empty() ? nullptr : &optionalOrbs);
            if (pn.persistWatch && trigPersistChanged(*c.game) > pn.prevPersist) c.child->cost += opt.persistChangeCost;
            if (!cues.traps.empty() && trapsTouchedNear(*c.game, cues, pn.prevX) > pn.prevTraps)
                c.child->cost += opt.trapTouchCost;

            int speedMisses = 0;
            int const portalsCost = missedPortalsCost(
                    *c.game, pn.prevX, cues, opt, speedMisses,
                    opt.outsideMiss && (c.cSpan.escR > 2 * escapeGrace || c.cSpan.esc > 2 * escapeGrace));
            c.child->cost += portalsCost;
            c.child->cost += portalPrepay(*c.game, pn.prevX, cues, opt, pn.openPortals);
            if (c.child->cost < 0) c.child->cost = 0;
            c.child->debt += speedMisses;
            if (speedMisses > 0) {
                c.child->debtX1 = c.child->debtX0;
                c.child->debtX0 = g_lastMissX;
            }
            c.child->pdebt += g_portalMisses;
            if (!cues.attract.empty()) c.child->cost += attractCost(*c.game, cues);
            if (opt.flyExitCap > 0) c.child->cost += flyExitCost(*c.game, cues, opt);
            if (opt.bandCost > 0 && outOfBand(*c.game, cues)) c.child->cost += opt.bandCost;
            if (opt.emptyCost > 0 && farFromLevel(*c.game, cues)) c.child->cost += opt.emptyCost;

            if (opt.boundCost > 0) {
                Player const& player = c.game->p1;
                bool atBound = false;
                bool const flyMode = player.isShip || player.isBird || player.isDart || player.isSwing;
                if ((flyMode ? player.yVelocity == 0.0 : c.game->isDualMode) && !c.game->isPlatformer) {
                    float const half = playerRect(player).h * 0.5f;
                    float const lo = getMinPortalY(*c.game);
                    float const hi = getMaxPortalY(*c.game);
                    atBound = (player.y - half - lo < 4.f && lo > 130.f) || (hi - player.y - half < 4.f);
                }
                if (flyMode)
                    c.child->boundTicks = atBound ? pn.nBound + 1 : 0;
                else if (c.game->isDualMode) {
                    bool const grounded = player.isOnGround && player.yVelocity == 0.0;
                    c.child->boundTicks =
                            atBound ? pn.nBound + 1 : (grounded ? 0 : (pn.nBound > 0 ? pn.nBound + 1 : 0));
                } else
                    c.child->boundTicks = 0;
                if (c.child->boundTicks > (flyMode ? scaleTicks(30) : scaleTicks(60))) c.child->cost += opt.boundCost;
            }
            if (opt.slowMoCost > 0 && c.game->timeWarp < 0.5f) c.child->cost += opt.slowMoCost;
            if (!failedCausalSigs.empty() && c.cSpan.choiceSig != 0) {
                for (auto const& fs : failedCausalSigs) {
                    if (fs.off || fs.choiceSig != c.cSpan.choiceSig) continue;
                    if (c.game->p1.x >= fs.deadX - 2400.f && c.game->p1.x <= fs.deadX + 60.f) {
                        c.child->cost += opt.missedSpeedCost;
                        break;
                    }
                }
            }
            for (auto const& z : clickZones)
                if (c.game->p1.x >= z.x0 && c.game->p1.x <= z.x1) {
                    int const owed = std::abs(z.count - trigItemValue(*c.game, z.item));
                    c.child->cost += 3 * std::min(owed, 50);
                }
            c.child->cost += c.escCostNow;
            c.child->cost += c.flyMissPenalty;

            if (opt.extentCost > 0) {
                if (outsideExtent(*c.game, cues.extent, opt.extentMargin) &&
                    !movedGameplayNear(*c.game, cues.extent, opt.extentMargin)) {
                    c.child->cost += opt.extentCost;
                    c.child->outTicks = pn.nOut + 1;
                    bool const flying =
                            c.game->p1.isShip || c.game->p1.isBird || c.game->p1.isDart || c.game->p1.isSwing;
                    if (c.child->outTicks == scaleTicks(90) && flying && opt.portalDebt) {
                        ++c.child->debt;
                        ++c.child->pdebt;
                        c.child->outJust = true;
                    }
                } else
                    c.child->outTicks = 0;
            }

            if (track.on && c.child->cost != pn.nCost)
                if (Game const* trackedGame = track.at(tick + 1))
                    if (makeKey(*trackedGame, layerQY, layerQV) == makeKey(*c.game, layerQY, layerQV))
                        std::fprintf(stderr,
                                    "[track-cost] tick %d x %.0f y %.1f : +%d (press %d portals %d orbs %d attract %d "
                                    "band %d empty %d obb %d)\n",
                                    tick + 1, c.game->p1.x, c.game->p1.y, c.child->cost - pn.nCost, c.isPress ? 1 : 0,
                                    portalsCost,
                                    (opt.missedOrbCost > 0 && (pn.prevRings1.n || pn.prevRings2.n))
                                            ? missedOrbsCost(*c.game, pn.prevRings1, pn.prevRings2, opt)
                                            : 0,
                                    cues.attract.empty() ? 0 : attractCost(*c.game, cues),
                                    outOfBand(*c.game, cues) ? 1 : 0, farFromLevel(*c.game, cues) ? 1 : 0,
                                    (c.game->obbGap < opt.fragileObbGap && !pn.prevObbFragile) ? 1 : 0),
                                [&] {
                                    for (int u : pn.prevRings1) std::fprintf(stderr, "  orb uid %d\n", u);
                                }();
        }
    }

    // press times, key, class and lineage of the child, then merges it with an equal child of this worker
    auto SearchRun::finishChild(ExpandWorker& wk, ParentInfo& pn, int ai, ChildStep& c) -> void {
        bool const twoButtons = c.game->twoPlayerMode && c.game->isDualMode;
        bool const press1 = c.hold && !pn.holdingBefore;
        bool const hold2 = (c.act & 2) != 0;
        bool const press2 = twoButtons && hold2 && !pn.holding2Before;
        c.child->lastPress = press1 ? tick : pn.nLastPress;
        c.child->lastRelease = (pn.holdingBefore && !c.hold) ? tick : pn.nLastRelease;
        c.child->lastPress2 = press2 ? tick : pn.nLastPress2;
        c.child->lastRelease2 = (twoButtons && pn.holding2Before && !hold2) ? tick : pn.nLastRelease2;

        int const segCost = std::max(1, opt.pressCost / 2);
        if (pn.segMode && opt.preferFewInputs) {
            if (press1 && tick - pn.nLastRelease < pn.minSeg)
                c.child->cost += segCost;
            else if (pn.holdingBefore && !c.hold && tick - pn.nLastPress < pn.minSeg)
                c.child->cost += segCost;
        } else if (opt.preferFewInputs && currentRung == 0) {
            int const microTicks = scaleTicks(1);
            if (press1 && tick - pn.nLastRelease <= microTicks)
                c.child->cost += segCost;
            else if (pn.holdingBefore && !c.hold && tick - pn.nLastPress <= microTicks)
                c.child->cost += segCost;
            if (twoButtons) {
                if (press2 && tick - pn.nLastRelease2 <= microTicks)
                    c.child->cost += segCost;
                else if (pn.holding2Before && !hold2 && tick - pn.nLastPress2 <= microTicks)
                    c.child->cost += segCost;
            }
        }
        if (opt.humanClicks && opt.preferFewInputs && !hasClickCountGoal && monoGoals.empty() &&
            currentRung <= 1 && !pn.segMode && !c.inEndZone) {
            Player const& hp = c.game->p1;
            bool const flyNow = hp.isShip || hp.isDart || hp.isBird || hp.isSwing;
            if (flyNow && hp.touchingRings.n == 0) {
                int const shortTap = scaleTicks(4);
                if (pn.holdingBefore && !c.hold && (tick - pn.nLastPress) < shortTap)
                    c.child->cost += 14;
                if (twoButtons && pn.holding2Before && !hold2 && (tick - pn.nLastPress2) < shortTap)
                    c.child->cost += 14;
            }
        }
        {
            bool const ringNow1 = c.game->p1.touchedRing || c.game->p1.touchedCustomRing;
            bool const ringNow2 = c.game->isDualMode && (c.game->p2.touchedRing || c.game->p2.touchedCustomRing);
            if (twoButtons) {
                c.child->ringSincePress = press1 ? ringNow1 : (pn.nRing || ringNow1);
                c.child->ringSincePress2 = press2 ? ringNow2 : (pn.nRing2 || ringNow2);
            } else {
                bool const ringNow = ringNow1 || ringNow2;
                c.child->ringSincePress = c.isPress ? ringNow : (pn.nRing || ringNow);
                c.child->ringSincePress2 = false;
            }
        }

        c.child->key = makeKey(*c.game, layerQY, layerQV);
        uint64_t const keyHash = static_cast<uint64_t>(KeyHash{}(c.child->key));
        uint32_t const trigH = c.game->trig.on ? trigHashMain(*c.game) : 0u;
        uint64_t const mergeHash =
                trigH ? KeyHash::splitmix(keyHash ^ (static_cast<uint64_t>(trigH) * 0x9e3779b97f4a7c15ull)) : keyHash;
        c.child->keyHash = keyHash;
        c.child->trigH = trigH;
        c.child->trigHOk = true;
        c.child->mergeHash = mergeHash;
        c.child->cls = classOfState(c.child->key, *c.game);
        if (lineageBoundary) {
            c.child->lin1 = pn.parent.lin0;
            c.child->lin0 = static_cast<uint32_t>(pn.i);
        } else {
            c.child->lin0 = pn.parent.lin0;
            c.child->lin1 = pn.parent.lin1;
        }
        c.child->dead = false;
        c.child->kept = false;
        c.child->sameNext = -1;
        auto const found = wk.seenLocal.findOrInsert(c.child->key, trigH, mergeHash, static_cast<int>(wk.out.size()) - 1);
        if (found.second) {
            int last = -1;
            bool merged = false;
            for (int sameIdx = *found.first; sameIdx >= 0; sameIdx = wk.out[static_cast<size_t>(sameIdx)].sameNext) {
                last = sameIdx;
                Node& same = wk.out[static_cast<size_t>(sameIdx)];
                if (!sameTrig(same, (*c.child))) continue;
                if (nodeLess((*c.child), same)) {
                    int const link = same.sameNext;
                    std::swap(same, (*c.child));
                    same.sameNext = link;
                    same.trigSig = computeTrigSig(*same.g);
                    same.trigSigOk = true;
                }
                arenas[c.child->owner].releaseDeferred(wk.worker, c.child->g);
                wk.out.pop_back();
                merged = true;
                break;
            }
            if (!merged) {
                wk.out[static_cast<size_t>(last)].sameNext = static_cast<int>(wk.out.size()) - 1;
                c.child->trigSig = computeTrigSig(*c.game);
                c.child->trigSigOk = true;
            }
        } else {
            c.child->trigSig = computeTrigSig(*c.game);
            c.child->trigSigOk = true;
        }
    }

    // expands every live state by its inputs on the workers
    auto SearchRun::expandLayer() -> void {
        nNodes = live.size();
        expandStart = std::chrono::steady_clock::now();
        perThread = 6;
        if (nodeCostUs > 0.0) perThread = std::clamp(static_cast<int>(32.0 / nodeCostUs), 1, 8);
        nWorkers = std::min(useThreads, std::max(1, static_cast<int>((nNodes + static_cast<size_t>(perThread) - 1) / static_cast<size_t>(perThread))));
        if (nNodes <= 8 && nodeCostUs < 40.0) nWorkers = 1;
        if (nWorkers > 1 && nodeCostUs > 100.0 && nNodes < static_cast<size_t>(useThreads) * 16) chunk = 1;
        if (nWorkers == 1) {
            for (int w = 1; w < nThreads; ++w) nextBuckets[static_cast<size_t>(w)].clear();
            expand(0);
        } else {
            // Clear worker buckets and shards up front: open-gate Pool may skip late workers after job(0) drains work.
            for (int w = 1; w < nThreads; ++w) {
                nextBuckets[static_cast<size_t>(w)].clear();
                for (auto& sl : shardLists[static_cast<size_t>(w)]) sl.clear();
            }
            for (auto& sl : shardLists[0]) sl.clear();
            pool->run([&](int w) { expand(w); }, nWorkers);
        }
        if (nThreads > 1)
            for (auto& ctx : localCtx) trigLocalFlush(ctx);
        if (nThreads > 1)
            for (auto& arena : arenas) arena.collect();
        for (int w = 0; w < nWorkers; ++w) {
            auto& src = missRectsOf[static_cast<size_t>(w)];
            if (src.empty()) continue;
            for (MissRect const& r : src) {
                bool replaced = false;
                for (auto& e : missRects)
                    if (e.cluster == r.cluster) {
                        e = r;
                        replaced = true;
                        break;
                    }
                if (!replaced && missRects.size() < 256) missRects.push_back(r);
            }
            src.clear();
        }
        {
            double busyNow = 0;
            long nodesNow = 0;
            for (int w = 0; w < nThreads; ++w) {
                busyNow += busy[static_cast<size_t>(w)];
                nodesNow += nodesDone[static_cast<size_t>(w)];
            }
            double const busyDelta = busyNow - busyPrev;
            long const nodesDelta = nodesNow - nodesPrev;
            busyPrev = busyNow;
            nodesPrev = nodesNow;
            if (nodesDelta > 0) {
                double const costUs = busyDelta * 1e6 / static_cast<double>(nodesDelta);
                nodeCostUs = nodeCostUs <= 0.0 ? costUs : 0.95 * nodeCostUs + 0.05 * costUs;
            }
        }
        expandEnd = std::chrono::steady_clock::now();
        double const expandSeconds = std::chrono::duration<double>(expandEnd - expandStart).count();
        res.stats.expandSeconds += expandSeconds;
        tuneRecord(expandSeconds);
    }

    auto SearchRun::tuneWorkers() -> void {
        tune.current = -1;
        if (tune.choices.empty()) {
            useThreads = nThreads;
            return;
        }
        useThreads = tune.choices[static_cast<size_t>(tune.best)];
        auto const now = std::chrono::steady_clock::now();
        if (!tune.measuring) {
            bool const otherPart = tune.keptCostUs > 0.0 && nodeCostUs > 0.0 &&
                                   (nodeCostUs > 4.0 * tune.keptCostUs || nodeCostUs < 0.25 * tune.keptCostUs);
            if (!otherPart && std::chrono::duration<double>(now - tune.keptSince).count() < kTuneKeepSeconds) return;
            tune.measuring = true;
            tune.measureLayers = 0;
            std::fill(tune.wall.begin(), tune.wall.end(), 0.0);
            std::fill(tune.nodes.begin(), tune.nodes.end(), 0);
            std::fill(tune.layers.begin(), tune.layers.end(), 0);
        }
        int const per = nodeCostUs > 0.0 ? std::clamp(static_cast<int>(250.0 / nodeCostUs), 1, 24) : 24;
        if (nodeCostUs <= 0.0 || static_cast<int>(live.size()) / per < tune.choices.back() ||
            static_cast<double>(live.size()) * nodeCostUs < kTuneThreadUs * tune.choices.back()) {
            if (++tune.measureLayers > kTuneMaxLayers) {
                tune.measuring = false;
                tune.keptSince = now;
                tune.keptCostUs = nodeCostUs;
            }
            return;
        }
        ++tune.measureLayers;
        tune.current = tune.next;
        tune.next = (tune.next + 1) % static_cast<int>(tune.choices.size());
        useThreads = tune.choices[static_cast<size_t>(tune.current)];
    }

    auto SearchRun::tuneRecord(double seconds) -> void {
        if (tune.current < 0) return;
        size_t const k = static_cast<size_t>(tune.current);
        tune.wall[k] += seconds;
        tune.nodes[k] += static_cast<long>(nNodes);
        ++tune.layers[k];
        for (size_t c = 0; c < tune.choices.size(); ++c)
            if (tune.layers[c] < kTuneLayers || tune.wall[c] < kTuneMinSeconds) return;
        int best = 0;
        double bestCost = 1e30;
        for (size_t c = 0; c < tune.choices.size(); ++c) {
            double const cost = tune.wall[c] / static_cast<double>(std::max(1L, tune.nodes[c]));
            if (cost < bestCost * 0.98) {
                best = static_cast<int>(c);
                bestCost = cost;
            }
        }
        if (debugOptions().check) {
            std::fprintf(stderr, "[threads] tick %d :", tick);
            for (size_t c = 0; c < tune.choices.size(); ++c)
                std::fprintf(stderr, " %d threads %.1f us/state (%d layers)%s", tune.choices[c],
                            tune.wall[c] * 1e6 / static_cast<double>(std::max(1L, tune.nodes[c])), tune.layers[c],
                            static_cast<int>(c) == best ? " <-" : "");
            std::fprintf(stderr, "\n");
        }
        tune.best = best;
        tune.measuring = false;
        tune.keptSince = std::chrono::steady_clock::now();
        tune.keptCostUs = nodeCostUs;
        res.stats.threadsUsed = tune.choices[static_cast<size_t>(best)];
    }

}
