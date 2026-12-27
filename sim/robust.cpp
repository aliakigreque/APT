// Measures how much each press of a path can move in time and centers it in its window.

#include "robust.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <system_error>
#include <thread>
#include <tuple>
#include <utility>

#include "triggers.hpp"
#include "camera.hpp"

namespace ap::sim {

    namespace {
        struct Seg {
            int bit;
            int a;
            int b;
        };

        // exact compare of the player fields that decide what happens next
        bool samePlayer(Player const& p, Player const& q) {
            if (p.x != q.x || p.y != q.y || p.lastX != q.lastX || p.lastY != q.lastY ||
                p.yVelocity != q.yVelocity || p.playerSpeed != q.playerSpeed ||
                p.speedMultiplier != q.speedMultiplier || p.yStart != q.yStart || p.gravity != q.gravity ||
                p.gravityMod != q.gravityMod || p.vehicleSize != q.vehicleSize ||
                p.hitboxSize != q.hitboxSize || p.width != q.width || p.height != q.height ||
                p.scaleX != q.scaleX || p.scaleY != q.scaleY ||
                p.spriteWidthScale != q.spriteWidthScale || p.spriteHeightScale != q.spriteHeightScale ||
                p.accelerationOrSpeed != q.accelerationOrSpeed || p.fallSpeed != q.fallSpeed ||
                p.yVelocityRelated3 != q.yVelocityRelated3 || p.yVelocityRelated != q.yVelocityRelated ||
                p.groundYVelocity != q.groundYVelocity || p.yVelocityBeforeSlope != q.yVelocityBeforeSlope ||
                p.currentSlopeYVelocity != q.currentSlopeYVelocity || p.slopeRotation != q.slopeRotation ||
                p.snapDistance != q.snapDistance || p.maybeReverseSpeed != q.maybeReverseSpeed ||
                p.maybeReverseAcceleration != q.maybeReverseAcceleration)
                return false;
            if (p.isShip != q.isShip || p.isBird != q.isBird || p.isBall != q.isBall || p.isDart != q.isDart ||
                p.isRobot != q.isRobot || p.isSpider != q.isSpider || p.isSwing != q.isSwing ||
                p.isUpsideDown != q.isUpsideDown || p.isGoingLeft != q.isGoingLeft ||
                p.isSideways != q.isSideways || p.isPlatformer != q.isPlatformer ||
                p.isOnGround != q.isOnGround || p.isOnGround2 != q.isOnGround2 ||
                p.isOnGround3 != q.isOnGround3 || p.isOnGround4 != q.isOnGround4 ||
                p.isOnSlope != q.isOnSlope || p.wasOnSlope != q.wasOnSlope ||
                p.isCollidingWithSlope != q.isCollidingWithSlope || p.slopeVelocity != q.slopeVelocity ||
                p.slopeAngle != q.slopeAngle || p.slopeAngleRadians != q.slopeAngleRadians ||
                p.slopeStartTime != q.slopeStartTime || p.slopeEndTime != q.slopeEndTime ||
                p.slopeFlipGravityRelated != q.slopeFlipGravityRelated ||
                p.isCurrentSlopeTop != q.isCurrentSlopeTop ||
                p.maybeUpsideDownSlope != q.maybeUpsideDownSlope ||
                p.slopeSlidingMaybeRotated != q.slopeSlidingMaybeRotated ||
                p.unk_584 != q.unk_584 || p.unk3d0 != q.unk3d0 || p.blackOrbRelated != q.blackOrbRelated ||
                p.unk3e0 != q.unk3e0 || p.unk3e1 != q.unk3e1 || p.maybeSlidingTime != q.maybeSlidingTime ||
                p.collidingWithSlopeId != q.collidingWithSlopeId)
                return false;
            if (p.jumpBuffered != q.jumpBuffered || p.stateRingJump != q.stateRingJump ||
                p.wasJumpBuffered != q.wasJumpBuffered || p.wasRobotJump != q.wasRobotJump ||
                p.stateJumpBuffered != q.stateJumpBuffered || p.stateRingJump2 != q.stateRingJump2 ||
                p.touchedRing != q.touchedRing || p.touchedCustomRing != q.touchedCustomRing ||
                p.touchedGravityPortal != q.touchedGravityPortal ||
                p.maybeTouchedBreakableBlock != q.maybeTouchedBreakableBlock ||
                p.touchedPad != q.touchedPad || p.isAccelerating != q.isAccelerating ||
                p.affectedByForces != q.affectedByForces || p.maybeIsBoosted != q.maybeIsBoosted ||
                p.maybeIsFalling != q.maybeIsFalling || p.padRingRelated != q.padRingRelated ||
                p.ringJumpRelated != q.ringJumpRelated || p.maybeIsColliding != q.maybeIsColliding ||
                p.isSliding != q.isSliding || p.isOnIce != q.isOnIce ||
                p.isLocked != q.isLocked || p.controlsDisabled != q.controlsDisabled ||
                p.inputsLocked != q.inputsLocked || p.isDashing != q.isDashing || p.isDead != q.isDead ||
                p.isOutOfBounds != q.isOutOfBounds || p.wasTeleported != q.wasTeleported ||
                p.decreaseBoostSlide != q.decreaseBoostSlide || p.reverseRelated != q.reverseRelated ||
                p.holdingJump != q.holdingJump || p.isHidden != q.isHidden)
                return false;
            if (p.lastFlipTime != q.lastFlipTime || p.lastSpiderFlipTime != q.lastSpiderFlipTime ||
                p.fallStartY != q.fallStartY || p.dashX != q.dashX || p.dashY != q.dashY ||
                p.dashAngle != q.dashAngle || p.dashStartTime != q.dashStartTime ||
                p.dashRing != q.dashRing || p.dashArtTick != q.dashArtTick ||
                p.dashArtSign != q.dashArtSign)
                return false;
            if (p.stateOnGround != q.stateOnGround || p.stateNoAutoJump != q.stateNoAutoJump ||
                p.stateDartSlide != q.stateDartSlide || p.stateHitHead != q.stateHitHead ||
                p.stateFlipGravity != q.stateFlipGravity || p.stateBoostX != q.stateBoostX ||
                p.stateBoostY != q.stateBoostY || p.maybeStateForce2 != q.maybeStateForce2 ||
                p.stateScale != q.stateScale || p.stateForce != q.stateForce ||
                p.stateForceX != q.stateForceX || p.stateForceY != q.stateForceY ||
                p.nForceKeys != q.nForceKeys || p.groundObjectMaterial != q.groundObjectMaterial)
                return false;
            for (int i = 0; i < p.nForceKeys; ++i)
                if (p.forceKeys[i] != q.forceKeys[i]) return false;
            if (p.unk50C != q.unk50C || p.unk510 != q.unk510 || p.collidedObject != q.collidedObject ||
                p.lastGroundObject != q.lastGroundObject || p.preLastGroundObject != q.preLastGroundObject ||
                p.currentSlope != q.currentSlope || p.currentSlope2 != q.currentSlope2 ||
                p.objectSnappedTo != q.objectSnappedTo || p.lastActivatedPortal != q.lastActivatedPortal ||
                p.isRotating != q.isRotating || p.isBallRotating != q.isBallRotating ||
                p.isBallRotating2 != q.isBallRotating2 || p.rotationSpeed != q.rotationSpeed ||
                p.rotateSpeed != q.rotateSpeed || p.rotation != q.rotation ||
                p.rotUncertain != q.rotUncertain || p.rotUnc != q.rotUnc ||
                p.shipRotX != q.shipRotX || p.shipRotY != q.shipRotY)
                return false;
            if (p.touchingRings.size() != q.touchingRings.size() ||
                p.potentialSlopes.size() != q.potentialSlopes.size())
                return false;
            for (size_t i = 0; i < p.touchingRings.size(); ++i)
                if (p.touchingRings[i] != q.touchingRings[i]) return false;
            for (size_t i = 0; i < p.potentialSlopes.size(); ++i)
                if (p.potentialSlopes[i] != q.potentialSlopes[i]) return false;
            return true;
        }

        // returns true if both games will play the rest of the plan the same way
        bool samePhys(Game const& x, Game const& y) {
            if (x.died != y.died || x.completed != y.completed) return false;
            if (!samePlayer(x.p1, y.p1)) return false;
            if (x.isDualMode != y.isDualMode) return false;
            if (x.isDualMode && !samePlayer(x.p2, y.p2)) return false;
            if (x.timeWarp != y.timeWarp || x.cameraZoom != y.cameraZoom ||
                x.targetCameraZoom != y.targetCameraZoom || x.cameraOffsetY != y.cameraOffsetY ||
                x.isFreeMode != y.isFreeMode || x.hasModeGround != y.hasModeGround ||
                x.lastModeHeight != y.lastModeHeight || x.portalCenterY != y.portalCenterY ||
                x.unlinkDualGravity != y.unlinkDualGravity || x.dualTouchTrigger != y.dualTouchTrigger ||
                x.mirrorOn != y.mirrorOn || x.mirrorBack != y.mirrorBack ||
                x.mirrorT != y.mirrorT || x.mirrorDir != y.mirrorDir ||
                x.rng != y.rng || x.tpRng != y.tpRng ||
                x.parkedSpeed != y.parkedSpeed || x.parkedSpeedNoEffects != y.parkedSpeedNoEffects ||
                x.lastMaxPortalY != y.lastMaxPortalY || x.currentChannel != y.currentChannel ||
                x.p1Btn != y.p1Btn || x.p2Btn != y.p2Btn ||
                x.reversedChannels.hash() != y.reversedChannels.hash())
                return false;
            if (x.osSize() != y.osSize() || x.triggeredIDs.size() != y.triggeredIDs.size()) return false;
            for (auto const& e : x.objState.items) {
                ObjState const* s = y.osFind(e.first);
                if (!s || e.second.activated != s->activated ||
                    e.second.activatedByPlayer1 != s->activatedByPlayer1 ||
                    e.second.activatedByPlayer2 != s->activatedByPlayer2 ||
                    e.second.destroyed != s->destroyed ||
                    e.second.spawnStored != s->spawnStored)
                    return false;
            }
            if (x.objCold && x.objCold != y.objCold) {
                for (auto const& e : x.objCold->items) {
                    if (x.objState.find(e.first)) continue;
                    ObjState const* s = y.osFind(e.first);
                    if (!s || e.second.activated != s->activated ||
                        e.second.activatedByPlayer1 != s->activatedByPlayer1 ||
                        e.second.activatedByPlayer2 != s->activatedByPlayer2 ||
                        e.second.destroyed != s->destroyed ||
                        e.second.spawnStored != s->spawnStored)
                        return false;
                }
            }
            for (auto const& id : x.triggeredIDs.items)
                if (!y.triggeredIDs.count(id)) return false;
            if (x.cam.on != y.cam.on) return false;
            if (x.cam.on && cameraHash(x.cam) != cameraHash(y.cam)) return false;
            if (x.trig.on && trigHash(x) != trigHash(y)) return false;
            return true;
        }

        bool isSet(std::atomic<bool> const* flag) { return flag && flag->load(std::memory_order_relaxed); }

        // plays the plan from tick `from` to `to`, stops on death, level end or cancel
        void run(Game& g, std::vector<uint8_t> const& plan, int from, int to, std::atomic<bool> const* cancel) {
            for (int t = from; t < to && !g.died && !g.completed && !isSet(cancel); ++t)
                stepTick(g, t < static_cast<int>(plan.size()) ? plan[static_cast<size_t>(t)] : 0);
        }

        struct RefFrame {
            float x = 0.f;
            float y = 0.f;
            double vy = 0.0;
            uint8_t mode = 0;
            bool grav = false;
            bool dual = false;
            bool completed = false;
            std::vector<int> activated;
        };

        uint8_t playerModeBits(Player const& p) {
            return static_cast<uint8_t>((p.isShip ? 1 : 0) | (p.isBird ? 2 : 0) | (p.isBall ? 4 : 0) |
                                        (p.isDart ? 8 : 0) | (p.isRobot ? 16 : 0) | (p.isSpider ? 32 : 0) |
                                        (p.isSwing ? 64 : 0));
        }

        bool objActivated(Game const& g, int idx) {
            ObjState const* s = g.osFind(idx);
            if (!s) return false;
            return s->activated || s->activatedByPlayer1 || s->activatedByPlayer2;
        }

        bool matchesObjectives(Game const& g, std::vector<int> const& reqActivated) {
            for (int idx : reqActivated)
                if (!objActivated(g, idx)) return false;
            return true;
        }

        bool nearRef(Game const& g, RefFrame const& rf, float tolX, float tolY, double tolVy) {
            if (g.died) return false;
            if (rf.completed) return g.completed;
            if (g.completed) return false;
            if (g.isDualMode != rf.dual) return false;
            if (playerModeBits(g.p1) != rf.mode || g.p1.isUpsideDown != rf.grav) return false;
            if (std::fabs(g.p1.x - rf.x) > tolX || std::fabs(g.p1.y - rf.y) > tolY) return false;
            if (tolVy >= 0.0 && std::fabs(g.p1.yVelocity - rf.vy) > tolVy) return false;
            return matchesObjectives(g, rf.activated);
        }

        struct RecTail {
            bool ok = false;
            bool spliced = false;
            int startTick = 0;
            int endTick = 0;
            std::vector<uint8_t> inputs;
        };

        // Checks whether `variant` (already shifted at edge `seg`) can survive and recover to the reference
        // corridor/objectives by `targetTick`, first via direct replay, then via a bounded local beam search.
        RecTail findRecovery(Game const& startCur, int firstTouched, int lockEnd, int targetTick,
                             std::vector<uint8_t> const& basePlan, std::vector<uint8_t> const& variant,
                             int segBit, int initLastPress, int minPressGap, int beamWidth,
                             std::vector<Game> const& refStates, std::vector<RefFrame> const& refFrames,
                             std::atomic<bool> const* cancel) {
            RecTail out;
            int const nFrames = static_cast<int>(refFrames.size());
            if (nFrames <= 0 || targetTick <= firstTouched) return out;
            auto frameAt = [&](int t) -> RefFrame const& {
                int const idx = std::clamp(t - firstTouched, 0, nFrames - 1);
                return refFrames[static_cast<size_t>(idx)];
            };
            RefFrame const& endRf = frameAt(targetTick);

            // Step 1: fast direct replay check (no edits after the shifted edge).
            Game g = startCur;
            std::optional<Game> locked;
            bool exactEarly = false;
            int exactTick = targetTick;
            for (int t = firstTouched; t < targetTick && !g.died && !g.completed && !isSet(cancel); ++t) {
                if (t == lockEnd) locked = g;
                stepTick(g, t < static_cast<int>(variant.size()) ? variant[static_cast<size_t>(t)] : 0);
                if (!g.died && t + 1 >= lockEnd && t + 1 - firstTouched < static_cast<int>(refStates.size()) &&
                    samePhys(g, refStates[static_cast<size_t>(t + 1 - firstTouched)])) {
                    exactEarly = true;
                    exactTick = t + 1;
                    break;
                }
            }
            if (exactEarly || (!g.died && (endRf.completed ? g.completed : nearRef(g, endRf, 36.f, 48.f, -1.0)))) {
                out.ok = true;
                out.spliced = false;
                out.endTick = exactTick;
                return out;
            }
            if (cancel && cancel->load()) return out;

            // Step 2: from `lockEnd` (which keeps the shifted press/release edge), run a tiny bounded beam search to
            // recover toward the reference trajectory.
            if (!locked) return out;
            int lastPress = initLastPress;
            for (int t = firstTouched; t < lockEnd; ++t) {
                auto const held = [&](int at) {
                    return at >= 0 && at < static_cast<int>(variant.size()) && ((variant[static_cast<size_t>(at)] >> segBit) & 1u);
                };
                if (held(t) && !held(t - 1)) lastPress = t;
            }

            struct BNode {
                std::unique_ptr<Game> g;
                int parent = -1;
                uint8_t act = 0;
                int lastPress = -1000000;
                int extraPress = 0;
                double score = 0.0;
                int keyY = 0;
                int keyV = 0;
                uint8_t keyHold = 0;
            };
            int const maxBeam = std::clamp(beamWidth, 4, 64);
            int const gapMin = std::max(1, minPressGap);
            uint8_t const bitMask = static_cast<uint8_t>(1u << segBit);
            uint8_t const otherMask = static_cast<uint8_t>(~bitMask & 3u);

            std::vector<std::vector<std::pair<int, uint8_t>>> history;
            history.reserve(static_cast<size_t>(targetTick - lockEnd));
            std::vector<BNode> curBeam;
            BNode root;
            root.g = std::make_unique<Game>(std::move(*locked));
            root.lastPress = lastPress;
            curBeam.push_back(std::move(root));

            // games of dropped nodes, reused to keep their buffers
            std::vector<std::unique_ptr<Game>> spare;
            auto copyOf = [&](Game const& src) {
                if (spare.empty()) return std::make_unique<Game>(src);
                std::unique_ptr<Game> copy = std::move(spare.back());
                spare.pop_back();
                *copy = src;
                return copy;
            };

            int winLayer = -1;
            int winIdx = -1;
            int winTick = targetTick;

            for (int t = lockEnd; t < targetTick; ++t) {
                if (cancel && cancel->load()) return out;
                RefFrame const& rf = frameAt(t + 1);
                uint8_t const baseAct = t < static_cast<int>(basePlan.size()) ? basePlan[static_cast<size_t>(t)] : 0;
                uint8_t const baseBit = baseAct & bitMask;
                uint8_t const otherBits = baseAct & otherMask;
                std::vector<BNode> nextBeam;
                nextBeam.reserve(curBeam.size() * 2);

                for (size_t i = 0; i < curBeam.size(); ++i) {
                    BNode& pn = curBeam[i];
                    bool const holding = segBit == 0 ? pn.g->p1Btn : pn.g->p2Btn;
                    bool const canPress = holding || (t - pn.lastPress >= gapMin);
                    int const nActs = canPress ? 2 : 1;
                    for (int on = 0; on < nActs; ++on) {
                        uint8_t const act = static_cast<uint8_t>(otherBits | (on ? bitMask : 0u));
                        BNode ch;
                        ch.g = on + 1 < nActs ? copyOf(*pn.g) : std::move(pn.g);
                        stepTick(*ch.g, act);
                        if (ch.g->died) {
                            spare.push_back(std::move(ch.g));
                            continue;
                        }
                        if (t + 1 - firstTouched < static_cast<int>(refStates.size()) &&
                            samePhys(*ch.g, refStates[static_cast<size_t>(t + 1 - firstTouched)])) {
                            history.push_back({});
                            auto& stepHist = history.back();
                            stepHist.resize(nextBeam.size() + 1);
                            for (size_t h = 0; h < nextBeam.size(); ++h)
                                stepHist[h] = {nextBeam[h].parent, nextBeam[h].act};
                            stepHist.back() = {static_cast<int>(i), act};
                            winLayer = static_cast<int>(history.size()) - 1;
                            winIdx = static_cast<int>(nextBeam.size());
                            winTick = t + 1;
                            break;
                        }
                        if (ch.g->completed) {
                            if (endRf.completed) {
                                history.push_back({});
                                auto& stepHist = history.back();
                                stepHist.resize(nextBeam.size() + 1);
                                for (size_t h = 0; h < nextBeam.size(); ++h)
                                    stepHist[h] = {nextBeam[h].parent, nextBeam[h].act};
                                stepHist.back() = {static_cast<int>(i), act};
                                winLayer = static_cast<int>(history.size()) - 1;
                                winIdx = static_cast<int>(nextBeam.size());
                                winTick = t + 1;
                                break;
                            }
                            continue;
                        }
                        double pen = 0.0;
                        if (playerModeBits(ch.g->p1) != rf.mode || ch.g->p1.isUpsideDown != rf.grav ||
                            ch.g->isDualMode != rf.dual)
                            pen += 5000.0;
                        double const dx = std::fabs(ch.g->p1.x - rf.x);
                        double const dy = std::fabs(ch.g->p1.y - rf.y);
                        double const dv = std::fabs(ch.g->p1.yVelocity - rf.vy);
                        if (dy > 240.0) continue;
                        int missObj = 0;
                        for (int idx : rf.activated)
                            if (!objActivated(*ch.g, idx)) ++missObj;
                        bool const isPress = (on != 0) && !holding;
                        ch.lastPress = isPress ? t : pn.lastPress;
                        ch.extraPress = pn.extraPress + (isPress ? 1 : 0);
                        ch.parent = static_cast<int>(i);
                        ch.act = act;
                        ch.score = dx * 0.5 + dy * 1.2 + dv * 12.0 + pen + missObj * 1000.0 +
                                   ((act & bitMask) != baseBit ? 2.5 : 0.0) +
                                   ch.extraPress * 4.0 +
                                   (ch.g->hazGap < 6.f ? (6.0 - ch.g->hazGap) * 3.0 : 0.0);
                        ch.keyY = static_cast<int>(std::floor(ch.g->p1.y / 2.f));
                        ch.keyV = static_cast<int>(std::floor(ch.g->p1.yVelocity / 0.5));
                        ch.keyHold = static_cast<uint8_t>(on);
                        nextBeam.push_back(std::move(ch));
                    }
                    if (winLayer >= 0) break;
                }
                if (winLayer >= 0) break;
                if (nextBeam.empty()) return out;

                std::sort(nextBeam.begin(), nextBeam.end(),
                          [](BNode const& a, BNode const& b) { return a.score < b.score; });
                std::vector<BNode> pruned;
                pruned.reserve(static_cast<size_t>(maxBeam));
                for (auto& cand : nextBeam) {
                    bool dup = false;
                    for (auto const& kept : pruned) {
                        if (kept.keyY == cand.keyY && kept.keyV == cand.keyV && kept.keyHold == cand.keyHold &&
                            playerModeBits(kept.g->p1) == playerModeBits(cand.g->p1) &&
                            kept.g->p1.isUpsideDown == cand.g->p1.isUpsideDown) {
                            dup = true;
                            break;
                        }
                    }
                    if (dup) continue;
                    pruned.push_back(std::move(cand));
                    if (static_cast<int>(pruned.size()) >= maxBeam) break;
                }
                for (auto& cand : nextBeam)
                    if (cand.g) spare.push_back(std::move(cand.g));
                std::vector<std::pair<int, uint8_t>> stepHist;
                stepHist.reserve(pruned.size());
                for (auto const& n : pruned) stepHist.emplace_back(n.parent, n.act);
                history.push_back(std::move(stepHist));
                curBeam = std::move(pruned);
            }

            if (winLayer < 0) {
                for (size_t i = 0; i < curBeam.size(); ++i) {
                    if (nearRef(*curBeam[i].g, endRf, 36.f, 48.f, 4.5)) {
                        winLayer = static_cast<int>(history.size()) - 1;
                        winIdx = static_cast<int>(i);
                        winTick = targetTick;
                        break;
                    }
                }
            }
            if (winLayer < 0) return out;

            std::vector<uint8_t> tail(static_cast<size_t>(winLayer + 1), 0);
            int idx = winIdx;
            for (int l = winLayer; l >= 0; --l) {
                auto const& e = history[static_cast<size_t>(l)][static_cast<size_t>(idx)];
                tail[static_cast<size_t>(l)] = e.second;
                idx = e.first;
            }
            bool differs = false;
            for (size_t k = 0; k < tail.size(); ++k) {
                int const t = lockEnd + static_cast<int>(k);
                uint8_t const orig = t < static_cast<int>(variant.size()) ? variant[static_cast<size_t>(t)] : 0;
                if (tail[k] != orig) {
                    differs = true;
                    break;
                }
            }
            out.ok = true;
            out.spliced = differs;
            out.startTick = lockEnd;
            out.endTick = winTick;
            if (differs) out.inputs = std::move(tail);
            return out;
        }

        std::vector<Seg> extractSegs(std::vector<uint8_t> const& plan) {
            int const planSize = static_cast<int>(plan.size());
            std::vector<Seg> segs;
            for (int bit = 0; bit < 2; ++bit) {
                int segStart = -1;
                for (int t = 0; t <= planSize; ++t) {
                    bool const on = t < planSize && ((plan[static_cast<size_t>(t)] >> bit) & 1u);
                    if (on && segStart < 0) segStart = t;
                    if (!on && segStart >= 0) {
                        segs.push_back(Seg{bit, segStart, t});
                        segStart = -1;
                    }
                }
            }
            std::sort(segs.begin(), segs.end(), [](Seg const& x, Seg const& y) { return x.a != y.a ? x.a < y.a : x.bit < y.bit; });
            return segs;
        }

        struct Edge {
            int pos;
            int seg;
            bool press;
        };

        // how far robustifyPlan has walked through the edges
        struct Walk {
            std::vector<uint8_t> plan;
            std::vector<Seg> segs;
            std::vector<Edge> edges;
            std::vector<int> pressWindow;
            Game cur;
            int curTick = 0;
            int skipUntil = 0;
            size_t ei = 0;
            RobustReport rep;
        };

        // plays a changed plan to its end, to know if the change can stay
        struct TailCheck {
            enum class State { Pending, Passed, Failed };

            Game g;
            std::vector<uint8_t> plan;
            std::optional<Game> old;  // the plan before the change, when the end state has to match it
            int from = 0;
            int tick = 0;
            Walk before;
            State state = State::Pending;
            bool busy = false;
            std::atomic<bool> dropped{false};

            // plays until the verdict is known, stays Pending if stopped before
            State play(std::atomic<bool> const& pause, std::atomic<bool> const* cancel) {
                int const size = static_cast<int>(plan.size());
                while (tick < size && !g.died && (old || !g.completed)) {
                    if (isSet(&pause) || isSet(cancel) || isSet(&dropped)) {
                        // another thread may go on, while the memos of this one still hold parts of the state
                        trigFillHashes(g);
                        if (old) trigFillHashes(*old);
                        return State::Pending;
                    }
                    run(g, plan, tick, tick + 1, nullptr);
                    if (old) run(*old, before.plan, tick, tick + 1, nullptr);
                    ++tick;
                }
                bool const ok = !g.died && (old ? !old->died && samePhys(*old, g) : g.completed);
                return ok ? State::Passed : State::Failed;
            }
        };

        // The threads of robustifyPlan. The probes of the current edge come first, the main thread waits for them. In the
        // time left they run the tail checks: the walk goes on as if a changed plan was fine and comes back if it was not,
        // so the result is the same as when each check is awaited.
        class Crew {
        public:
            Crew(int threads, std::function<void()> const& init, std::atomic<bool> const* cancel) : m_cancel(cancel) {
                for (int i = 1; i < threads; ++i) {
                    try {
                        m_workers.emplace_back([this, init] { loop(init); });
                    } catch (std::system_error const&) {
                        break;
                    }
                }
            }

            ~Crew() {
                {
                    std::lock_guard<std::mutex> lock(m_mx);
                    m_quit = true;
                    m_pause = true;
                }
                m_wake.notify_all();
                for (auto& t : m_workers) t.join();
            }

            // runs job(0) to job(count - 1) on all the threads, started in that order
            void probe(int count, std::function<void(int)> const& job) {
                std::unique_lock<std::mutex> lock(m_mx);
                m_job = &job;
                m_next = 0;
                m_count = count;
                m_pause = count > 0;
                m_wake.notify_all();
                while (m_next < m_count) runProbe(lock);
                m_done.wait(lock, [this] { return m_active == 0; });
                m_job = nullptr;
                rethrow();
            }

            void check(std::shared_ptr<TailCheck> tail) {
                {
                    std::lock_guard<std::mutex> lock(m_mx);
                    m_tails.push_back(std::move(tail));
                }
                m_wake.notify_one();
            }

            // Takes the walk back to before the first change that failed, returns false if there is none. Waits for every
            // check if `all`, else only when too many are left.
            bool rollBack(Walk& walk, bool all) {
                size_t const most = all ? 0 : m_workers.size() * 4;
                std::unique_lock<std::mutex> lock(m_mx);
                while (true) {
                    rethrow();
                    if (isSet(m_cancel)) return false;
                    std::erase_if(m_tails, [](auto const& t) { return t->state == TailCheck::State::Passed; });
                    auto const failed = std::find_if(m_tails.begin(), m_tails.end(),
                                                     [](auto const& t) { return t->state == TailCheck::State::Failed; });
                    if (failed != m_tails.end()) {
                        walk = std::move((*failed)->before);
                        for (auto it = failed; it != m_tails.end(); ++it) (*it)->dropped = true;
                        m_tails.erase(failed, m_tails.end());
                        return true;
                    }
                    if (m_tails.size() <= most) return false;
                    if (auto const tail = nextTail())
                        runTail(lock, tail);
                    else if (!isSet(m_cancel))
                        m_done.wait(lock);
                }
            }

        private:
            std::atomic<bool> const* m_cancel;
            std::vector<std::thread> m_workers;
            std::mutex m_mx;
            std::condition_variable m_wake;
            std::condition_variable m_done;
            std::function<void(int)> const* m_job = nullptr;
            int m_next = 0;
            int m_count = 0;
            int m_active = 0;
            std::deque<std::shared_ptr<TailCheck>> m_tails;
            std::atomic<bool> m_pause{false};  // tail checks give their thread back
            bool m_quit = false;
            std::exception_ptr m_error;

            void rethrow() {
                if (m_error) std::rethrow_exception(std::exchange(m_error, nullptr));
            }

            // the free check that played the least: a bad change mostly dies early
            std::shared_ptr<TailCheck> nextTail() const {
                std::shared_ptr<TailCheck> best;
                if (m_error || isSet(m_cancel)) return best;
                for (auto const& t : m_tails)
                    if (!t->busy && t->state == TailCheck::State::Pending && (!best || t->tick - t->from < best->tick - best->from))
                        best = t;
                return best;
            }

            // runs f without the lock, keeps its exception for the main thread
            template <class F>
            void unlocked(std::unique_lock<std::mutex>& lock, F&& f) {
                std::exception_ptr error;
                lock.unlock();
                try {
                    f();
                } catch (...) {
                    error = std::current_exception();
                }
                lock.lock();
                if (error && !m_error) m_error = error;
            }

            void runProbe(std::unique_lock<std::mutex>& lock) {
                int const k = m_next++;
                if (m_next == m_count) m_pause = false;
                ++m_active;
                unlocked(lock, [&] { (*m_job)(k); });
                if (--m_active == 0) m_done.notify_one();
            }

            void runTail(std::unique_lock<std::mutex>& lock, std::shared_ptr<TailCheck> const& tail) {
                auto state = TailCheck::State::Pending;
                tail->busy = true;
                unlocked(lock, [&] { state = tail->play(m_pause, m_cancel); });
                tail->busy = false;
                tail->state = state;
                m_done.notify_one();
            }

            void loop(std::function<void()> const& init) {
                if (init) init();
                std::unique_lock<std::mutex> lock(m_mx);
                while (!m_quit) {
                    if (m_next < m_count)
                        runProbe(lock);
                    else if (auto const tail = nextTail())
                        runTail(lock, tail);
                    else
                        m_wake.wait(lock);
                }
            }
        };
    }

    // tries every shift of each edge, keeps the ones that end in the same state (or recover safely when opt.recoverySafe), then centers the edge
    std::vector<uint8_t> robustifyPlan(Game const& start, std::vector<uint8_t> const& inputs, RobustOptions const& opt, RobustReport* report, std::atomic<bool> const* cancel) {
        int const planSize = static_cast<int>(inputs.size());
        int const startTick = start.tick;
        double const tps = (opt.tps > 0.0 && std::isfinite(opt.tps)) ? opt.tps
                         : (start.world && start.world->tps > 0.0 ? start.world->tps : 240.0);
        double const tpsScale = (tps == 240.0) ? 1.0 : (tps / 240.0);
        auto scaleTicks = [tpsScale](int t240) {
            if (tpsScale == 1.0) return t240;
            return std::max(1, static_cast<int>(std::llround(static_cast<double>(t240) * tpsScale)));
        };
        int const recHorizon = scaleTicks(std::max(16, opt.recoveryHorizon));

        Walk walk;
        RobustReport& rep = walk.rep;
        std::vector<Seg>& segs = walk.segs;
        std::vector<uint8_t>& plan = walk.plan;
        Game& cur = walk.cur;
        int& curTick = walk.curTick;
        segs = extractSegs(inputs);
        plan = inputs;
        cur = start;
        auto buildEdges = [&](std::vector<Seg> const& s) {
            std::vector<Edge> out;
            for (size_t k = 0; k < s.size(); ++k) {
                out.push_back(Edge{s[k].a, static_cast<int>(k), true});
                if (s[k].b < planSize) out.push_back(Edge{s[k].b, static_cast<int>(k), false});
            }
            std::sort(out.begin(), out.end(), [](Edge const& x, Edge const& y) { return x.pos != y.pos ? x.pos < y.pos : x.seg < y.seg; });
            return out;
        };
        std::vector<Edge>& edges = walk.edges;
        edges = buildEdges(segs);
        auto setSeg = [&](std::vector<uint8_t>& p, Seg const& sg, bool on) {
            uint8_t const mask = static_cast<uint8_t>(1u << sg.bit);
            for (int t = std::max(0, sg.a); t < std::min(planSize, sg.b); ++t) {
                if (on)
                    p[static_cast<size_t>(t)] |= mask;
                else
                    p[static_cast<size_t>(t)] &= static_cast<uint8_t>(~mask);
            }
        };
        double windowSum = 0;
        int windowCount = 0;
        int minWindow = 1 << 30;
        std::vector<int>& pressWindow = walk.pressWindow;
        pressWindow.assign(segs.size(), -1);
        int& skipUntil = walk.skipUntil;
        std::optional<Game> original;
        if (opt.recoverySafe) {
            original = start;
            run(*original, inputs, 0, planSize, cancel);
        }

        if (opt.threads > 1) g_spillEnabled.store(true, std::memory_order_relaxed);
        Crew crew(opt.threads, opt.threadInit, cancel);
        // widest range of shifts around 0 that all pass `ok`
        auto windowOf = [&](int lo, int hi, auto const& ok) {
            std::vector<int> shifts;
            for (int d = 1; d <= std::max(-lo, hi); ++d) {
                if (-d >= lo) shifts.push_back(-d);
                if (d <= hi) shifts.push_back(d);
            }
            std::atomic<int> failLo{lo - 1};
            std::atomic<int> failHi{hi + 1};
            crew.probe(static_cast<int>(shifts.size()), [&](int k) {
                int const shift = shifts[static_cast<size_t>(k)];
                if (shift <= failLo.load() || shift >= failHi.load() || ok(shift)) return;
                std::atomic<int>& fail = shift < 0 ? failLo : failHi;
                int seen = fail.load();
                while (std::abs(shift) < std::abs(seen) && !fail.compare_exchange_weak(seen, shift)) {}
            });
            return std::pair<int, int>{failLo.load() + 1, failHi.load() - 1};
        };

        size_t& ei = walk.ei;
        for (;; ++ei) {
            if (crew.rollBack(walk, ei >= edges.size())) continue;
            if (isSet(cancel) || ei >= edges.size()) break;
            Edge const e = edges[ei];
            if (e.pos < skipUntil) continue;
            Seg& seg = segs[static_cast<size_t>(e.seg)];
            bool const press = e.press;
            int const pos = press ? seg.a : seg.b;

            int prevEnd = -1000000;
            int prevStart = -1000000;
            int nextStart = 1000000;
            for (size_t j = 0; j < segs.size(); ++j) {
                if (static_cast<int>(j) == e.seg) continue;
                Seg const& other = segs[j];
                if (other.bit != seg.bit) continue;
                if (other.a < seg.a) {
                    prevEnd = std::max(prevEnd, other.b);
                    prevStart = std::max(prevStart, other.a);
                } else {
                    nextStart = std::min(nextStart, other.a);
                }
            }

            int lo = -opt.maxShift;
            int hi = opt.maxShift;
            if (press) {
                lo = std::max(lo, prevEnd + 1 - seg.a);
                lo = std::max(lo, prevStart + opt.minPressGap - seg.a);
                if (opt.recoverySafe) {
                    hi = std::min(hi, nextStart - std::max(1, opt.minPressGap) - seg.a);
                    hi = std::min(hi, planSize - 2 - seg.a);
                } else {
                    hi = std::min(hi, seg.b - 1 - seg.a);
                    hi = std::min(hi, nextStart - opt.minPressGap - seg.a);
                }
            } else {
                lo = std::max(lo, seg.a + 1 - seg.b);
                hi = std::min(hi, nextStart - 1 - seg.b);
            }
            lo = std::max(lo, curTick - pos);
            if (hi < 0) hi = 0;
            if (lo > 0) lo = 0;
            if (lo == hi) continue;

            int nextEdge = 1000000;
            for (Edge const& f : edges) {
                if (f.seg == e.seg && (f.press == press || press)) continue;
                Seg const& other = segs[static_cast<size_t>(f.seg)];
                int const otherPos = f.press ? other.a : other.b;
                if (otherPos > pos + hi) nextEdge = std::min(nextEdge, otherPos);
            }
            int const lastTouched = pos + hi;
            int compareTick = std::min(lastTouched + opt.settle, pos + opt.maxHorizon);
            if (nextEdge < 1000000) compareTick = std::min(compareTick, nextEdge);
            compareTick = std::min(compareTick, planSize);
            bool const canExact = compareTick > lastTouched;
            if (!canExact && !opt.recoverySafe) continue;

            int const firstTouched = pos + lo;
            run(cur, plan, curTick, firstTouched, cancel);
            curTick = firstTouched;
            if (cur.died || cur.completed) {
                ei = edges.size() - 1;
                continue;
            }
            trigFillHashes(cur);
            auto buildVariant = [&](int shift, Seg& shiftedOut) {
                std::vector<uint8_t> variant = plan;
                shiftedOut = seg;
                if (press) {
                    shiftedOut.a += shift;
                    if (shiftedOut.a >= shiftedOut.b) shiftedOut.b = std::min(nextStart - 1, shiftedOut.a + 1);
                } else {
                    shiftedOut.b += shift;
                }
                if (shiftedOut.b <= shiftedOut.a) return std::vector<uint8_t>{};
                setSeg(variant, seg, false);
                setSeg(variant, shiftedOut, true);
                return variant;
            };

            int windowLo = 0;
            int windowHi = 0;
            int width = 1;
            bool anyConverged = false;
            bool exactOk = false;

            if (canExact) {
                Game ref = cur;
                run(ref, plan, firstTouched, compareTick, cancel);
                if (ref.died) continue;
                exactOk = true;
                trigFillHashes(ref);

                std::tie(windowLo, windowHi) = windowOf(lo, hi, [&](int shift) {
                    Seg shifted{};
                    std::vector<uint8_t> const variant = buildVariant(shift, shifted);
                    if (variant.empty()) return false;
                    Game g = cur;
                    run(g, variant, firstTouched, compareTick, cancel);
                    return !g.died && samePhys(g, ref);
                });
                width = windowHi - windowLo + 1;
                anyConverged = width > 1;
            }

            // Use recovery-safe probing when requested and the exact-rejoin window is narrow or non-converging.
            if (opt.recoverySafe && (!anyConverged || width <= 2)) {
                int const targetTick = std::min(planSize, std::max(pos + hi + 1, pos + recHorizon));
                if (targetTick <= firstTouched) continue;
                std::vector<Game> refStates;
                std::vector<RefFrame> refFrames;
                refStates.reserve(static_cast<size_t>(targetTick - firstTouched + 1));
                refFrames.reserve(static_cast<size_t>(targetTick - firstTouched + 1));
                std::vector<int> watchIdx;
                std::vector<int> activatedSoFar;
                Game refFull = cur;
                auto pushFrame = [&](Game const& gg) {
                    if (exactOk == false && gg.died) return;
                    refStates.push_back(gg);
                    trigFillHashes(gg);
                    RefFrame rf;
                    rf.x = gg.p1.x;
                    rf.y = gg.p1.y;
                    rf.vy = gg.p1.yVelocity;
                    rf.mode = playerModeBits(gg.p1);
                    rf.grav = gg.p1.isUpsideDown;
                    rf.dual = gg.isDualMode;
                    rf.completed = gg.completed;
                    for (int idx : watchIdx)
                        if (objActivated(gg, idx) &&
                            std::find(activatedSoFar.begin(), activatedSoFar.end(), idx) == activatedSoFar.end())
                            activatedSoFar.push_back(idx);
                    rf.activated = activatedSoFar;
                    refFrames.push_back(std::move(rf));
                };
                if (refFull.world) {
                    float const wx0 = refFull.p1.x - 120.f;
                    float const wx1 = refFull.p1.x + static_cast<float>(targetTick - firstTouched) * 5.0f + 400.f;
                    for (size_t oi = 0; oi < refFull.world->objs.size(); ++oi) {
                        Obj const& o = refFull.world->objs[oi];
                        if ((o.isPortal() || o.isSpeedPortal() || o.isRing() || o.isPad()) &&
                            o.rect.maxX() >= wx0 && o.rect.x <= wx1 && !objActivated(refFull, static_cast<int>(oi))) {
                            watchIdx.push_back(static_cast<int>(oi));
                        }
                    }
                }
                pushFrame(refFull);
                bool refDied = false;
                for (int t = firstTouched; t < targetTick && !refFull.completed && !isSet(cancel); ++t) {
                    stepTick(refFull, t < static_cast<int>(plan.size()) ? plan[static_cast<size_t>(t)] : 0);
                    if (refFull.died) {
                        refDied = true;
                        break;
                    }
                    pushFrame(refFull);
                }
                if (refDied) continue;
                int const effTarget = firstTouched + static_cast<int>(refFrames.size()) - 1;
                if (effTarget <= pos) continue;

                std::vector<RecTail> recTails(static_cast<size_t>(hi - lo + 1));
                auto const [rLo, rHi] = windowOf(lo, hi, [&](int shift) {
                    Seg shifted{};
                    std::vector<uint8_t> const variant = buildVariant(shift, shifted);
                    if (variant.empty()) return false;
                    int const edgePos = press ? shifted.a : shifted.b;
                    int const lockEnd = std::min(effTarget, edgePos + 1);
                    int const initLp = press ? shifted.a : prevStart;
                    RecTail& rt = recTails[static_cast<size_t>(shift - lo)];
                    rt = findRecovery(cur, firstTouched, lockEnd, effTarget, plan, variant, seg.bit, initLp,
                                      opt.minPressGap, opt.recoveryBeam, refStates, refFrames, cancel);
                    return rt.ok;
                });
                int const rWidth = rHi - rLo + 1;
                if (rWidth > 1) {
                    windowLo = rLo;
                    windowHi = rHi;
                    width = rWidth;
                    ++rep.recoveryUsed;
                    if (press) pressWindow[static_cast<size_t>(e.seg)] = width;
                    if (!press && width == 1) ++rep.narrowRelease;

                    int const sum = windowLo + windowHi;
                    int const center = (sum >= 0 ? sum : sum - 1) / 2;
                    if (opt.apply && center != 0) {
                        Seg shifted{};
                        std::vector<uint8_t> cand = buildVariant(center, shifted);
                        RecTail const& rt = recTails[static_cast<size_t>(center - lo)];
                        if (!cand.empty() && rt.ok) {
                            if (rt.spliced) {
                                for (size_t k = 0; k < rt.inputs.size(); ++k) {
                                    int const t = rt.startTick + static_cast<int>(k);
                                    if (t >= 0 && t < planSize) cand[static_cast<size_t>(t)] = rt.inputs[k];
                                }
                            }
                            auto tail = std::make_shared<TailCheck>();
                            tail->g = cur;
                            if (!original->completed) tail->old = cur;
                            tail->plan = cand;
                            tail->from = tail->tick = firstTouched;
                            tail->before = walk;
                            crew.check(std::move(tail));
                            plan = std::move(cand);
                            ++rep.moved;
                            ++rep.recoveryCentered;
                            if (rt.spliced) {
                                skipUntil = std::max(skipUntil, rt.endTick);
                                int const prevSegCount = static_cast<int>(segs.size());
                                std::vector<int> oldWins;
                                oldWins.reserve(pressWindow.size());
                                std::vector<std::pair<int, int>> savedWins;
                                for (size_t sk = 0; sk < segs.size(); ++sk)
                                    if (pressWindow[sk] >= 0) savedWins.emplace_back(segs[sk].a, pressWindow[sk]);
                                segs = extractSegs(plan);
                                pressWindow.assign(segs.size(), -1);
                                for (auto const& [pa, pw] : savedWins) {
                                    for (size_t sk = 0; sk < segs.size(); ++sk) {
                                        if (segs[sk].a == pa && pressWindow[sk] < 0) {
                                            pressWindow[sk] = pw;
                                            break;
                                        }
                                    }
                                }
                                (void)prevSegCount;
                                edges = buildEdges(segs);
                                // Reset loop index so we advance cleanly past skipUntil.
                                ei = 0;
                                while (ei < edges.size() && edges[ei].pos < skipUntil) ++ei;
                                --ei;
                            } else {
                                seg = shifted;
                            }
                        }
                    }
                    continue;
                }
            }

            if (!anyConverged) {
                bool const fly = cur.p1.isShip || cur.p1.isDart || cur.p1.isBird || cur.p1.isSwing;
                if (fly) continue;
            }
            if (press) pressWindow[static_cast<size_t>(e.seg)] = width;
            if (!press && width == 1) ++rep.narrowRelease;

            int const sum = windowLo + windowHi;
            int const center = (sum >= 0 ? sum : sum - 1) / 2;
            if (opt.apply && center != 0) {
                Seg shifted = seg;
                if (press) {
                    shifted.a += center;
                    if (shifted.a >= shifted.b) shifted.b = std::min(nextStart - 1, shifted.a + 1);
                } else {
                    shifted.b += center;
                }
                if (shifted.b > shifted.a) {
                    setSeg(plan, seg, false);
                    setSeg(plan, shifted, true);
                    seg = shifted;
                    ++rep.moved;
                }
            }
        }

        for (size_t k = 0; k < segs.size(); ++k) {
            ++rep.segments;
            int const window = pressWindow[k];
            rep.windows.push_back(window);
            if (window < 0) {
                ++rep.noConverge;
                continue;
            }
            windowSum += window;
            ++windowCount;
            minWindow = std::min(minWindow, window);
            if (window == 1) ++rep.narrow;
        }
        (void)startTick;
        rep.avgWindow = windowCount ? windowSum / windowCount : 0.0;
        rep.minWindow = windowCount ? minWindow : 0;

        std::vector<uint8_t> result = plan;
        if (rep.moved > 0) {
            if (!original) {
                original = start;
                run(*original, inputs, 0, planSize, cancel);
            }
            Game changed = start;
            run(changed, plan, 0, planSize, cancel);
            bool const okFinal = !isSet(cancel) && !changed.died && (changed.completed == original->completed) &&
                                 (original->completed || samePhys(*original, changed));
            if (!okFinal) {
                result = inputs;
                rep.moved = 0;
                rep.recoveryCentered = 0;
                rep.validated = false;
            } else {
                rep.validated = true;
            }
        } else {
            rep.validated = true;
        }
        if (report) *report = rep;
        return result;
    }

}
