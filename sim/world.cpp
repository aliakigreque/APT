// Builds the World from a level file: object parsing, section grid, groups and level settings.

#include <string_view>
#include <cstdio>
#include "world.hpp"
#include <cstdlib>
#include "timeline.hpp"
#include "triggers.hpp"
#include "jsonl.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <thread>

namespace ap::sim {

    namespace {
        inline void obbCornersOf(Obj const& o, float px, float py, float rot, float out[8]) {
            float const angle = -rot * 0.017453292f;
            float const sn = gsin(angle);
            float const cs = gcos(angle);
            float const halfWidth = (o.sws * o.width * o.scaleX) * 0.5f;
            float const halfHeight = (o.shs * o.height * o.scaleY) * 0.5f;
            float const widthX = cs * halfWidth;
            float const widthY = sn * halfWidth;
            float const heightX = -sn * halfHeight;
            float const heightY = cs * halfHeight;
            float const cx = px + o.boxOffX;
            float const cy = py + o.boxOffY;
            out[0] = cx - widthX - heightX;
            out[1] = cy - widthY - heightY;
            out[2] = cx + widthX - heightX;
            out[3] = cy + widthY - heightY;
            out[4] = cx + widthX + heightX;
            out[5] = cy + widthY + heightY;
            out[6] = cx - widthX + heightX;
            out[7] = cy - widthY + heightY;
        }

        inline uint32_t buildHotFlags(Obj const& o, bool mayDyn, bool areaTgt, bool dynTimeline) noexcept {
            uint32_t f = 0;
            if (o.hasObb) f |= HF_HasObb;
            if (o.rectGen) f |= HF_RectGen;
            if (o.obbGen) f |= HF_ObbGen;
            if (o.useOuterOb) f |= HF_UseOuterOb;
            if (o.slopeUphill) f |= HF_SlopeUphill;
            if (o.slopeHazard) f |= HF_SlopeHazard;
            if (o.gripSlope) f |= HF_GripSlope;
            if (o.disabled) f |= HF_Disabled;
            if (o.extendedCollision) f |= HF_Extended;
            // Touching one does nothing in playerTouchedTrigger. Objects that can have an oriented box are left out: their
            // overlap test still updates obbGap and rotAmb, which the search reads.
            if ((o.type == Modifier || o.type == EnterEffectObject) && !o.touchTriggered && o.id != ObjId::StateBlock &&
                !o.useOuterOb && !o.movable)
                f |= HF_CollisionNoop;
            if (o.passable) f |= HF_Passable;
            if (o.noTouch) f |= HF_NoTouch;
            if (o.hide) f |= HF_Hide;
            if (o.groupDisabled) f |= HF_GroupDisabled;
            if (o.flipX) f |= HF_FlipX;
            if (o.flipY) f |= HF_FlipY;
            if (o.rotationAligned) f |= HF_RotAligned;
            if (o.hasNoEffects) f |= HF_HasNoEffects;
            if (o.iceBlock) f |= HF_IceBlock;
            if (o.dontBoostY) f |= HF_DontBoostY;
            if (o.dontBoostX) f |= HF_DontBoostX;
            if (o.extraSticky) f |= HF_ExtraSticky;
            if (o.nonStickX) f |= HF_NonStickX;
            if (o.nonStickY) f |= HF_NonStickY;
            if (o.scaleStick) f |= HF_ScaleStick;
            if (o.reverse) f |= HF_Reverse;
            if (o.movable) f |= HF_Movable;
            if (o.toggleable) f |= HF_Toggleable;
            if (mayDyn) f |= HF_MayHaveDyn;
            if (areaTgt) f |= HF_AreaTarget;
            if (!o.hasObb && o.radius <= 0.f && !o.movable && !o.groupDisabled && !o.disabled && !o.toggleable &&
                !mayDyn && !areaTgt && !dynTimeline &&
                (o.type == Solid || o.type == Hazard || o.type == AnimatedHazard)) {
                f |= HF_SimpleStatic;
            }
            return f;
        }
    }

    // brings every object back to its start state, runs UI detection, and builds uid lookup
    void World::buildStatic() {
        for (auto& o : objs) {
            bool geomChanged = !o.geomDone;
            if (!o.rectGenDone) {
                o.rectGenDone = true;
                geomChanged = true;
                float const px = static_cast<float>(o.posX);
                float const py = static_cast<float>(o.posY);
                Rect const genRect = genericObjRect(o, px, py, o.scaleX, o.scaleY, o.rotationAligned);
                o.rectGen = !o.useOuterOb && genRect.x == o.rect.x && genRect.y == o.rect.y && genRect.w == o.rect.w &&
                            genRect.h == o.rect.h;
                if (o.hasObb) {
                    float corners[8];
                    obbCornersOf(o, px, py, o.rotX, corners);
                    bool same = true;
                    for (int i = 0; i < 8; ++i) {
                        if (corners[i] != o.obb[i]) {
                            same = false;
                            break;
                        }
                    }
                    o.obbGen = same;
                }
            }
            {
                double const dx = static_cast<double>(o.startX) - o.posX;
                double const dy = static_cast<double>(o.startY) - o.posY;
                if (!(std::fabs(dx) < 1e-4 && std::fabs(dy) < 1e-4)) {
                    geomChanged = true;
                    o.posX = o.startX;
                    o.posY = o.startY;
                    o.x = o.startX;
                    o.y = o.startY;
                    float const px = static_cast<float>(o.posX);
                    float const py = static_cast<float>(o.posY);
                    if (o.rectGen) {
                        o.rect = genericObjRect(o, px, py, o.scaleX, o.scaleY, o.rotationAligned);
                    } else {
                        o.rect.x += static_cast<float>(dx);
                        o.rect.y += static_cast<float>(dy);
                    }
                    if (o.obbGen) {
                        obbCornersOf(o, px, py, o.rotX, o.obb);
                    } else {
                        for (int i = 0; i < 4; ++i) {
                            o.obb[i * 2] += static_cast<float>(dx);
                            o.obb[i * 2 + 1] += static_cast<float>(dy);
                        }
                    }
                    if (o.useOuterOb && o.obbGen) {
                        float x0 = 0.f;
                        float x1 = 0.f;
                        float y0 = 0.f;
                        float y1 = 0.f;
                        for (int i = 0; i < 4; ++i) {
                            float const cornerX = o.obb[i * 2];
                            float const cornerY = o.obb[i * 2 + 1];
                            if (!(cornerX <= x1)) x1 = cornerX;
                            if (cornerX < x0 || x0 == 0.f) x0 = cornerX;
                            if (!(cornerY <= y1)) y1 = cornerY;
                            if (cornerY < y0 || y0 == 0.f) y0 = cornerY;
                        }
                        o.rect = Rect{x0, y0, x1 - x0, y1 - y0};
                    }
                }
            }
            if (o.hasStartRS) {
                geomChanged = true;
                o.hasStartRS = false;
                float const oldRot = o.rotX;
                float const newRot = o.startRotX;
                auto off90 = [](float r) {
                    float const m = std::fmod(std::fabs(r), 90.f);
                    return m > 1e-3f && m < 90.f - 1e-3f;
                };
                bool const wasOff = off90(oldRot);
                bool const isOff = off90(newRot);
                o.rot = newRot;
                o.rotX = o.startRotX;
                o.rotY = o.startRotY;
                o.scaleX = o.startScaleX;
                o.scaleY = o.startScaleY;
                o.rotationAligned = newRot == 90.f || newRot == -90.f || newRot == 270.f || newRot == -270.f;
                if (isOff)
                    o.useOuterOb = true;
                else if (wasOff)
                    o.useOuterOb = false;
                if (o.sws == 0.f) o.sws = 1.f;
                if (o.shs == 0.f) o.shs = 1.f;
                float corners[8];
                obbCornersOf(o, static_cast<float>(o.posX), static_cast<float>(o.posY), newRot, corners);
                for (int i = 0; i < 8; ++i) o.obb[i] = corners[i];
                o.hasObb = true;
                o.obbGen = true;
                if (o.useOuterOb) {
                    float x0 = 0.f;
                    float x1 = 0.f;
                    float y0 = 0.f;
                    float y1 = 0.f;
                    for (int i = 0; i < 4; ++i) {
                        float const cornerX = corners[i * 2];
                        float const cornerY = corners[i * 2 + 1];
                        if (!(cornerX <= x1)) x1 = cornerX;
                        if (cornerX < x0 || x0 == 0.f) x0 = cornerX;
                        if (!(cornerY <= y1)) y1 = cornerY;
                        if (cornerY < y0 || y0 == 0.f) y0 = cornerY;
                    }
                    o.rect = Rect{x0, y0, x1 - x0, y1 - y0};
                } else {
                    o.rect = genericObjRect(o, static_cast<float>(o.posX), static_cast<float>(o.posY), o.scaleX,
                                            o.scaleY, o.rotationAligned);
                    o.rectGen = true;
                }
            }
            if (geomChanged) {
                o.geomDone = true;
                if (o.obbGen) {
                    float const angle = -o.rotX * 0.017453292f;
                    float const sn = gsin(angle);
                    float const cs = gcos(angle);
                    float const halfWidth = (o.sws * o.width * o.scaleX) * 0.5f;
                    float const halfHeight = (o.shs * o.height * o.scaleY) * 0.5f;
                    o.obbHx = cs * halfWidth;
                    o.obbHy = sn * halfWidth;
                    o.obbVx = -sn * halfHeight;
                    o.obbVy = cs * halfHeight;
                }
                float w = (o.scaleX * o.width) * o.sws;
                float h = (o.scaleY * o.height) * o.shs;
                if (o.rotationAligned) std::swap(w, h);
                o.genHW = w * 0.5f;
                o.genHH = h * 0.5f;
                o.genW = w < 0.f ? 0.f : w;
                o.genH = h < 0.f ? 0.f : h;
            }
        }
        if (!uiDone) {
            uiDone = true;
            bool anyUi = false;
            int maxGrp = 0;
            for (auto const& o : objs) {
                ObjTrig const& ot = trigOf(o);
                if (o.cls == 1 && o.id == ObjId::UiTrigger && ot.targetGroup > 0 && ot.centerGroup > 0) {
                    anyUi = true;
                    maxGrp = std::max(maxGrp, ot.centerGroup);
                }
            }
            int uiCount = 0;
            if (anyUi) {
                // O(total group memberships) replacement for the previous O(N_ui * N_objs) scan.
                std::vector<uint8_t> grpCount(static_cast<size_t>(maxGrp) + 1, 0);
                std::vector<uint8_t> grpHasParent(static_cast<size_t>(maxGrp) + 1, 0);
                std::vector<uint32_t> grpStamp(static_cast<size_t>(maxGrp) + 1, 0);
                uint32_t stamp = 0;
                for (auto const& o : objs) {
                    auto const oGrps = groupsOf(o);
                    if (oGrps.empty()) continue;
                    bool const isParent = o.tf(Obj::TF_GroupParent);
                    if (++stamp == 0) {
                        std::fill(grpStamp.begin(), grpStamp.end(), 0u);
                        stamp = 1;
                    }
                    for (short g : oGrps) {
                        if (g < 1 || g > maxGrp) continue;
                        size_t const gi = static_cast<size_t>(g);
                        if (grpStamp[gi] == stamp) continue;
                        grpStamp[gi] = stamp;
                        if (grpCount[gi] < 2) ++grpCount[gi];
                        if (isParent) grpHasParent[gi] = 1;
                    }
                }
                std::vector<char> uiGroups;
                for (auto const& o : objs) {
                    ObjTrig const& ot = trigOf(o);
                    if (o.cls != 1 || o.id != ObjId::UiTrigger || ot.targetGroup <= 0) continue;
                    int const cg = ot.centerGroup;
                    if (cg < 1 || cg > maxGrp) continue;
                    if (grpCount[static_cast<size_t>(cg)] != 1 && !grpHasParent[static_cast<size_t>(cg)]) continue;
                    if (uiGroups.size() <= static_cast<size_t>(ot.targetGroup))
                        uiGroups.resize(static_cast<size_t>(ot.targetGroup) + 1, 0);
                    uiGroups[static_cast<size_t>(ot.targetGroup)] = 1;
                }
                if (!uiGroups.empty()) {
                    for (auto& o : objs) {
                        bool const positional = (o.cls == 1 && o.trigger && !o.touchTriggered) ||
                                                (o.type == Modifier && !o.touchTriggered);
                        if (positional || o.type == Decoration || o.type == CollisionObject || o.type == Special)
                            continue;
                        bool inUiGroup = false;
                        for (short group : groupsOf(o)) {
                            if (group > 0 && static_cast<size_t>(group) < uiGroups.size() &&
                                uiGroups[static_cast<size_t>(group)]) {
                                inUiGroup = true;
                                break;
                            }
                        }
                        if (!inUiGroup) continue;
                        o.uiObject = true;
                        o.uiType = o.type;
                        o.type = Decoration;
                        ++uiCount;
                    }
                }
            }
            uiObjects = uiCount;
        }
        uidMax = 0;
        for (auto const& o : objs) uidMax = std::max(uidMax, o.uid);
        byUid.assign(static_cast<size_t>(uidMax) + 1, -1);
        for (size_t i = 0; i < objs.size(); ++i) {
            int const uid = objs[i].uid;
            if (uid >= 0) byUid[static_cast<size_t>(uid)] = static_cast<int>(i);
        }
    }

    // builds spatial cells, compact HotObj/BandHot collision records, and portal clusters (once after analyzeTriggers)
    void World::buildPostAnalysis() {
        if (!platformer && !startPos.active) startX = 0.f;
        if (spawnGroup > 0 && !startPos.active) {
            int const mainIdx = mainObjectOf(spawnGroup);
            if (mainIdx >= 0) {
                Obj const& spawnObj = objs[static_cast<size_t>(mainIdx)];
                startX = platformer ? spawnObj.startX : 0.f;
                startY = spawnObj.startY;
            }
        }
        cells.clear();
        extended.clear();
        checkedItems.assign(10000, 0);
        hotObjs.resize(objs.size());
        hotObbs.clear();
        hotObbs.reserve(std::min<size_t>(objs.size(), 16384));
        bool const useTimeline = timeline && !triggersSimulable();
        for (size_t i = 0; i < objs.size(); ++i) {
            auto const& o = objs[i];
            if (o.cls == 1) {
                auto mark = [&](int item) {
                    if (item >= 0 && item < 10000) checkedItems[static_cast<size_t>(item)] = 1;
                };
                ObjTrig const& ot = trigOf(o);
                if (o.id == ObjId::CountTrigger || o.id == ObjId::InstantCountTrigger) mark(ot.itemID);
                if (o.id == ObjId::ItemCompareTrigger) {
                    int firstType = static_cast<int>(prop(o, 476));
                    if (firstType < 1) firstType = 1;
                    if (firstType == 1) mark(ot.itemID);
                    if (static_cast<int>(prop(o, 477)) == 1) mark(ot.itemID2);
                }
            }
            bool const mayDyn = i < mayHaveDyn.size() && mayHaveDyn[i] != 0;
            bool const areaTgt = i < areaTarget.size() && areaTarget[i] != 0;
            bool const dynTl = useTimeline && i < timeline->dynOf.size() && timeline->dynOf[i] >= 0;
            int obbIdx = -1;
            if (o.hasObb && o.type != Decoration) {
                obbIdx = static_cast<int>(hotObbs.size());
                HotObb hb;
                for (int k = 0; k < 8; ++k) hb.corner[k] = o.obb[k];
                hb.hx = o.obbHx;
                hb.hy = o.obbHy;
                hb.vx = o.obbVx;
                hb.vy = o.obbVy;
                hb.boxOffX = o.boxOffX;
                hb.boxOffY = o.boxOffY;
                hb.sws = o.sws;
                hb.shs = o.shs;
                hotObbs.push_back(hb);
            }
            HotObj ho;
            ho.x0 = o.rect.x;
            ho.y0 = o.rect.y;
            ho.x1 = o.rect.x + o.rect.w;
            ho.y1 = o.rect.y + o.rect.h;
            ho.x = static_cast<float>(o.posX);
            ho.y = static_cast<float>(o.posY);
            ho.radius = o.radius;
            ho.rot = o.rotX;
            ho.uid = o.uid;
            ho.id = o.id;
            ho.idx = static_cast<int>(i);
            ho.obbIdx = obbIdx;
            ho.flags = buildHotFlags(o, mayDyn, areaTgt, dynTl);
            ho.type = static_cast<uint16_t>(o.type);
            ho.cls = static_cast<uint8_t>(o.cls);
            ho.slopeDir = static_cast<uint8_t>(o.slopeDir);
            ho.material = o.material;
            ho.pad = 0;
            ho.channel = o.channel;
            hotObjs[i] = ho;
            if (o.type == Decoration) continue;
            if (o.id != 0x718 && o.extendedCollision) {
                extended.push_back(static_cast<int>(i));
                continue;
            }
            if (dynTl) continue;
            int const cx = cellOf(o.posX);
            int const cy = cellYOf(o.posY);
            if (cells.size() <= static_cast<size_t>(cx)) cells.resize(static_cast<size_t>(cx) + 1);
            auto& column = cells[static_cast<size_t>(cx)];
            if (column.size() <= static_cast<size_t>(cy)) column.resize(static_cast<size_t>(cy) + 1);
            column[static_cast<size_t>(cy)].push_back(static_cast<int>(i));
        }
        canPruneBehind = !platformer;
        for (auto const& o : objs) {
            if (!canPruneBehind) break;
            if (o.cls == 1 && o.id == ObjId::RotateGameplayTrigger) {
                canPruneBehind = false;
                break;
            }
            bool const isTeleport = o.type == TeleportPortal || o.type == TeleportOrb ||
                                    (o.cls == 1 && (o.id == ObjId::TeleportTrigger || o.id == ObjId::TeleportArea));
            if (!isTeleport) continue;
            auto backTarget = [&](Obj const& target) { return target.x < o.x - 300.f; };
            ObjTrig const& ot = trigOf(o);
            if (ot.tpOrange) {
                int const targetIdx = indexOfUid(ot.tpOrange);
                if (targetIdx < 0 || backTarget(objs[static_cast<size_t>(targetIdx)])) canPruneBehind = false;
            } else if (ot.targetGroup > 0) {
                for (int targetIdx : allOfGroup(ot.targetGroup)) {
                    if (backTarget(objs[static_cast<size_t>(targetIdx)])) {
                        canPruneBehind = false;
                        break;
                    }
                }
            } else if (o.type != TeleportPortal)
                canPruneBehind = false;
        }
        for (auto& column : cells)
            for (auto& cell : column)
                std::sort(cell.begin(), cell.end(), [&](int a, int b) {
                    return static_cast<unsigned>(objs[static_cast<size_t>(a)].uid) <
                           static_cast<unsigned>(objs[static_cast<size_t>(b)].uid);
                });
        auto buildIndex = [&](std::vector<int> const& list, CellIndex& index) {
            index.bands.clear();
            index.hotBands.clear();
            index.mov.clear();
            index.teleporter = false;
            for (int idx : list) {
                Obj const& o = objs[static_cast<size_t>(idx)];
                HotObj& ho = hotObjs[static_cast<size_t>(idx)];
                float minY = ho.y0;
                float maxY = ho.y1;
                if (o.type == Slope) {
                    float slopeW = o.scaleX * o.width * 2.f;
                    float slopeH = o.scaleY * o.height * 2.f;
                    if (o.rotationAligned) std::swap(slopeW, slopeH);
                    float const centerY = static_cast<float>(o.posY) + o.boxOffY;
                    float const bottomY = centerY - slopeH * 0.5f;
                    float const height = std::max(slopeH, 0.f);
                    minY = std::min(minY - o.rect.h * 0.5f, bottomY);
                    maxY = std::max(maxY + o.rect.h * 0.5f, bottomY + height);
                }
                if (o.radius > 0.f) {
                    float radius = o.scaleX;
                    if (radius == 1.f && o.scaleY == 1.f) {
                        radius = o.radius;
                    } else {
                        if (radius <= o.scaleY) radius = o.scaleY;
                        radius = radius * o.radius;
                    }
                    float const circleY = static_cast<float>(o.posY);
                    float const reach = std::fabs(radius) + 1.f;
                    minY = std::min(minY, circleY - reach);
                    maxY = std::max(maxY, circleY + reach);
                }
                if (minY != ho.y0 || maxY != ho.y1) ho.flags |= HF_WideBand;
                bool const dyn = useTimeline && static_cast<size_t>(idx) < timeline->dynOf.size() &&
                                 timeline->dynOf[static_cast<size_t>(idx)] >= 0;
                bool const isTeleport = o.type == TeleportPortal || o.id == ObjId::TeleportTrigger;
                if (o.movable || dyn) {
                    MovEntry entry;
                    entry.idx = idx;
                    entry.uid = static_cast<unsigned>(o.uid);
                    entry.minY = minY;
                    entry.maxY = maxY;
                    entry.dyn = dyn;
                    entry.teleporter = isTeleport;
                    entry.ngroups = 0;
                    for (short group : groupsOf(o))
                        if (entry.ngroups < 10) entry.groups[entry.ngroups++] = group;
                    index.mov.push_back(entry);
                    continue;
                }
                if (isTeleport) index.teleporter = true;
                int firstBand = static_cast<int>(std::floor(minY / CellIndex::kBandH));
                int lastBand = static_cast<int>(std::floor(maxY / CellIndex::kBandH));
                if (firstBand < 0) firstBand = 0;
                if (lastBand < firstBand) lastBand = firstBand;
                if (lastBand > 4095) lastBand = 4095;
                if (static_cast<size_t>(lastBand) >= index.bands.size()) {
                    index.bands.resize(static_cast<size_t>(lastBand) + 1);
                    index.hotBands.resize(static_cast<size_t>(lastBand) + 1);
                }
                unsigned const uidU = static_cast<unsigned>(o.uid);
                BandHot const bh{idx, uidU, minY, maxY, ho.x0, ho.x1, ho.flags, ho.type, 0};
                for (int band = firstBand; band <= lastBand; ++band) {
                    index.bands[static_cast<size_t>(band)].push_back(BandEntry{idx, uidU, minY, maxY});
                    index.hotBands[static_cast<size_t>(band)].push_back(bh);
                }
            }
            index.computeSorted();
        };
        cellIndex.assign(cells.size(), {});
        for (size_t cx = 0; cx < cells.size(); ++cx) {
            cellIndex[cx].resize(cells[cx].size());
            for (size_t cy = 0; cy < cells[cx].size(); ++cy) buildIndex(cells[cx][cy], cellIndex[cx][cy]);
        }
        buildIndex(extended, extendedIndex);
        portalPassX.clear();
        for (size_t i = 0; i < objs.size(); ++i) {
            auto const& o = objs[i];
            if (o.type == Decoration || o.disabled || o.groupDisabled) continue;
            if (!o.isPortal() && !o.isSpeedPortal()) continue;
            if (useTimeline && i < timeline->dynOf.size() && timeline->dynOf[i] >= 0) continue;
            portalPassX.emplace_back(o.rect.x + o.rect.w + 15.f, static_cast<int>(i));
        }
        std::sort(portalPassX.begin(), portalPassX.end());
        portalClusters.clear();
        clusterPassX.clear();
        auto family = [](Obj const& o) -> int {
            if (o.isSpeedPortal()) return 1;
            switch (o.type) {
            case ShipPortal:
            case CubePortal:
            case BallPortal:
            case UfoPortal:
            case WavePortal:
            case RobotPortal:
            case SpiderPortal:
            case SwingPortal:
                return 2;
            case InverseGravityPortal:
            case NormalGravityPortal:
            case GravityTogglePortal:
                return 3;
            case RegularSizePortal:
            case MiniSizePortal:
                return 4;
            case InverseMirrorPortal:
            case NormalMirrorPortal:
                return 5;
            case DualPortal:
            case SoloPortal:
                return 6;
            default:
                return 0;
            }
        };
        struct Cand {
            float cx;
            int fam;
            int idx;
        };
        std::vector<Cand> candidates;
        candidates.reserve(portalPassX.size());
        for (auto const& e : portalPassX) {
            Obj const& o = objs[static_cast<size_t>(e.second)];
            candidates.push_back(Cand{o.rect.x + o.rect.w * 0.5f, family(o), e.second});
        }
        std::sort(candidates.begin(), candidates.end(),
                  [](Cand const& a, Cand const& b) { return a.fam != b.fam ? a.fam < b.fam : a.cx < b.cx; });
        float lastCx = 0.f;
        int lastFam = -1;
        for (auto const& c : candidates) {
            Obj const& o = objs[static_cast<size_t>(c.idx)];
            bool const join = c.fam != 0 && c.fam == lastFam && !portalClusters.empty() && c.cx - lastCx <= 45.f;
            if (!join) {
                portalClusters.emplace_back();
                auto& cluster = portalClusters.back();
                cluster.speed = c.fam == 1;
                cluster.yLo = o.rect.y;
                cluster.yHi = o.rect.y + o.rect.h;
            }
            auto& cluster = portalClusters.back();
            cluster.members.push_back(c.idx);
            if (hasTriggerData && o.movable) cluster.dyn = true;
            if (c.fam == 2 && o.type != WavePortal) cluster.modeOut = true;
            cluster.passX = std::max(cluster.passX, o.rect.x + o.rect.w + 15.f);
            cluster.approachX = std::min(cluster.approachX, o.rect.x - 15.f);
            cluster.yLo = std::min(cluster.yLo, o.rect.y);
            cluster.yHi = std::max(cluster.yHi, o.rect.y + o.rect.h);
            lastCx = c.cx;
            lastFam = c.fam;
        }
        clusterPassX.reserve(portalClusters.size());
        for (size_t k = 0; k < portalClusters.size(); ++k)
            clusterPassX.emplace_back(portalClusters[k].passX, static_cast<int>(k));
        std::sort(clusterPassX.begin(), clusterPassX.end());
    }

    // brings every object back to its start state and builds the grid, collision index and portal clusters
    void World::build() {
        buildStatic();
        buildPostAnalysis();
    }

    namespace {
        // sprite width / height scale from the exported rect when the export doesn't have them
        inline void deriveSpriteScales(Obj& o) {
            if (o.sws > 0.f && o.shs > 0.f) return;
            float const scaledW = std::fabs(o.scaleX) * o.width;
            float const scaledH = std::fabs(o.scaleY) * o.height;
            float widthScale = 1.f;
            float heightScale = 1.f;
            if (!o.rotationAligned) {
                if (scaledW > 0.f) widthScale = o.rect.w / scaledW;
                if (scaledH > 0.f) heightScale = o.rect.h / scaledH;
            } else {
                if (scaledW > 0.f) widthScale = o.rect.h / scaledW;
                if (scaledH > 0.f) heightScale = o.rect.w / scaledH;
            }
            if (!(widthScale > 0.f) || !std::isfinite(widthScale)) widthScale = 1.f;
            if (!(heightScale > 0.f) || !std::isfinite(heightScale)) heightScale = 1.f;
            o.sws = widthScale;
            o.shs = heightScale;
        }
    }

    // object ids whose raw properties are kept
    bool wantsExtProps(int id) {
        switch (id) {
        case 3607:
        case 3609:
        case 3614:
        case 3615:
        case 3617:
        case 3618:
        case 3619:
        case 3620:
        case 3640:
        case 3641:
        case 3643:
        case 3032:
        case 3033:
        case 2067:
        case 3016:
        case 3660:
        case 3661:
        case 1912:
        case 2068:
        case 3655:
        case 3604:
        case 1914:
        case 2062:
        case 2925:
        case 2901:
        case 2015:
        case 12:
        case 13:
        case 47:
        case 111:
        case 660:
        case 745:
        case 1331:
        case 1933:
        case 286:
        case 287:
            return true;
        default:
            return id >= 3006 && id <= 3017;
        }
    }

    namespace {
        // keys whose value is a list
        bool isListKey(int key) {
            return key == 57 || key == 435 || key == 442 || key == 274 || key == 430 || key == 152;
        }

        // parses a decimal number token [s, e) with exact from_chars rounding (matching strtod)
        inline bool parseTokenDouble(char const* s, char const* e, double& out) noexcept {
            if (s >= e) return false;
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
            char const* ns = (*s == '+') ? (s + 1) : s;
            if (ns < e) {
                auto const r = std::from_chars(ns, e, out);
                if (r.ec == std::errc{} && r.ptr == e) return true;
            }
#endif
            size_t const len = static_cast<size_t>(e - s);
            char* endp = nullptr;
            if (len < 128) {
                char buf[128];
                std::memcpy(buf, s, len);
                buf[len] = '\0';
                out = std::strtod(buf, &endp);
                return endp != buf;
            }
            std::string tmp(s, len);
            out = std::strtod(tmp.c_str(), &endp);
            return endp != tmp.c_str();
        }
    }

    // "1,3620,2,345,..." to ExtProps, list keys use '.' as separator
    ExtProps parseExtProps(std::string_view save) {
        ExtProps props;
        size_t pos = 0;
        auto next = [&](std::string_view& token) {
            if (pos > save.size()) return false;
            size_t comma = save.find(',', pos);
            if (comma == std::string_view::npos) comma = save.size();
            token = save.substr(pos, comma - pos);
            pos = comma + 1;
            return true;
        };
        std::string_view keyText;
        std::string_view valueText;
        while (next(keyText) && next(valueText)) {
            int key = 0;
            bool valid = !keyText.empty();
            for (char c : keyText) {
                if (c < '0' || c > '9') {
                    valid = false;
                    break;
                }
                key = key * 10 + (c - '0');
            }
            if (!valid) continue;
            if (isListKey(key)) {
                std::vector<double> list;
                size_t start = 0;
                while (start <= valueText.size()) {
                    size_t dot = valueText.find('.', start);
                    if (dot == std::string_view::npos) dot = valueText.size();
                    if (dot > start) {
                        double v = 0.0;
                        parseTokenDouble(valueText.data() + start, valueText.data() + dot, v);
                        list.push_back(v);
                    } else if (start != valueText.size()) {
                        list.push_back(0.0);
                    }
                    start = dot + 1;
                }
                props.lists.emplace_back(key, std::move(list));
            } else {
                double number = 0.0;
                if (parseTokenDouble(valueText.data(), valueText.data() + valueText.size(), number))
                    props.kv.emplace_back(key, number);
            }
        }
        return props;
    }

    // ExtProps back to a save string (used by the mod export)
    std::string formatExtProps(ExtProps const& props) {
        std::string out;
        char buf[64];
        for (auto const& [key, value] : props.kv) {
            std::snprintf(buf, sizeof buf, "%s%d,%.17g", out.empty() ? "" : ",", key, value);
            out += buf;
        }
        for (auto const& [key, list] : props.lists) {
            std::snprintf(buf, sizeof buf, "%s%d,", out.empty() ? "" : ",", key);
            out += buf;
            for (size_t j = 0; j < list.size(); ++j) {
                std::snprintf(buf, sizeof buf, "%s%.17g", j ? "." : "", list[j]);
                out += buf;
            }
        }
        return out;
    }

    namespace {
        // compile-time FNV-1a 32-bit hash for JSON key dispatch (verified collision-free by switch statement)
        constexpr uint32_t kh(std::string_view s) noexcept {
            uint32_t h = 2166136261u;
            for (char c : s) {
                h ^= static_cast<unsigned char>(c);
                h *= 16777619u;
            }
            return h;
        }

        // reads a JSON value as double if it is a Number, else skips it and returns false
        inline bool readOptNumber(char const*& p, char const* end, double& out) noexcept {
            jsonl::skipWs(p, end);
            if (p >= end) return false;
            char const c = *p;
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
                return jsonl::parseNumberDouble(p, end, out);
            }
            if (!jsonl::skipJsonValue(p, end)) return false;
            return false;
        }

        // reads a JSON value as bool (numbers count as non-zero), matching jsonl::Value::boolOr
        inline bool readBoolOrFallback(char const*& p, char const* end, bool& out, bool& ok) noexcept {
            ok = true;
            jsonl::skipWs(p, end);
            if (p >= end) {
                ok = false;
                return false;
            }
            if (end - p >= 4 && std::memcmp(p, "true", 4) == 0) {
                p += 4;
                out = true;
                return true;
            }
            if (end - p >= 5 && std::memcmp(p, "false", 5) == 0) {
                p += 5;
                out = false;
                return true;
            }
            char const c = *p;
            if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.') {
                double d = 0.0;
                if (!jsonl::parseNumberDouble(p, end, d)) {
                    ok = false;
                    return false;
                }
                out = (d != 0.0);
                return true;
            }
            ok = jsonl::skipJsonValue(p, end);
            return false;
        }

        // reads a JSON array of numbers into a fixed-capacity buffer, returning element count (-1 on syntax error, -2 if not an array)
        inline int readNumArray(char const*& p, char const* end, double* dst, int maxCap) noexcept {
            jsonl::skipWs(p, end);
            if (p >= end) return -1;
            if (*p != '[') return jsonl::skipJsonValue(p, end) ? -2 : -1;
            ++p;
            jsonl::skipWs(p, end);
            if (p < end && *p == ']') {
                ++p;
                return 0;
            }
            int n = 0;
            while (true) {
                double v = 0.0;
                if (!readOptNumber(p, end, v)) {
                    // non-number array element defaults to 0.0 just like jsonl::Value::num
                    v = 0.0;
                    if (p >= end) return -1;
                }
                if (n < maxCap) dst[n] = v;
                ++n;
                jsonl::skipWs(p, end);
                if (p >= end) return -1;
                if (*p == ',') {
                    ++p;
                    continue;
                }
                if (*p == ']') {
                    ++p;
                    return n;
                }
                return -1;
            }
        }

        inline bool isSpecialDecoId(int id) noexcept {
            switch (id) {
            case ObjId::Text:
            case ObjId::KeyframeObject:
            case ObjId::CollisionBlock:
            case ObjId::ToggleBlock:
            case ObjId::Checkpoint:
            case ObjId::AnimatedObject:
            case ObjId::StateBlock:
            case ObjId::TeleportArea:
            case ObjId::ForceBlock:
            case ObjId::ForceCircle:
            case ObjId::ToggleOrb:
            case 1595:
                return true;
            default:
                return false;
            }
        }

        struct LoadChunk {
            size_t begin = 0;
            size_t end = 0;
            size_t firstLineNo = 0;
            std::vector<Obj> objs;
            std::vector<ObjTrig> trigs;
            std::vector<short> groups;
            std::vector<ExtProps> exts;
            std::vector<std::vector<std::pair<int, int>>> remaps;
            std::vector<std::pair<int, std::string>> texts;
            std::vector<std::pair<size_t, std::string>> evLines;
            size_t skippedDeco = 0;
            size_t errLine = 0;
        };

        enum class LineKind { ObjKept, ObjSkipped, Event, Invalid };

        // single-pass zero-alloc parser for one object line of .objects.jsonl
        LineKind parseObjLine(std::string_view line, Obj& o, LoadChunk& chunk, std::string& strScratch,
                              std::vector<int>& remapScratch) {
            char const* p = line.data();
            char const* end = p + line.size();
            jsonl::skipWs(p, end);
            if (p >= end || *p != '{') return LineKind::Invalid;
            ++p;
            jsonl::skipWs(p, end);

            o = Obj{};
            ObjTrig tr{};
            tr.optValues = -1;
            bool hasTrig = false;
            o.rotationAligned = false;
            unsigned flags = 0;
            bool hasSp = false;
            bool hasSrs = false;
            bool hasKv = false;
            bool hasTxt = false;
            bool hasRemap = false;
            short grpStack[16];
            int nGrpStack = 0;
            bool grpHeap = false;
            std::string_view kvRaw;
            std::string_view txtRaw;
            bool kvEsc = false;
            bool txtEsc = false;
            remapScratch.clear();

            if (p < end && *p == '}') {
                ++p;
            } else {
                while (true) {
                    jsonl::skipWs(p, end);
                    std::string_view key;
                    bool keyEsc = false;
                    if (!jsonl::parseRawStringView(p, end, key, keyEsc)) return LineKind::Invalid;
                    jsonl::skipWs(p, end);
                    if (p >= end || *p != ':') return LineKind::Invalid;
                    ++p;
                    jsonl::skipWs(p, end);

                    double d = 0.0;
                    bool b = false;
                    bool ok = true;
                    double arr[8];

                    switch (kh(key)) {
                    case kh("ev"):
                        if (key == "ev") return LineKind::Event;
                        if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("uid"):
                        if (key == "uid") { if (readOptNumber(p, end, d)) o.uid = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("id"):
                        if (key == "id") { if (readOptNumber(p, end, d)) o.id = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("type"):
                        if (key == "type") { if (readOptNumber(p, end, d)) o.type = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cls"):
                        if (key == "cls") { if (readOptNumber(p, end, d)) o.cls = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("px"):
                        if (key == "px") { if (readOptNumber(p, end, d)) o.x = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("py"):
                        if (key == "py") { if (readOptNumber(p, end, d)) o.y = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("x"):
                        if (key == "x") { if (readOptNumber(p, end, d)) o.posX = d; }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("y"):
                        if (key == "y") { if (readOptNumber(p, end, d)) o.posY = d; }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rot"):
                        if (key == "rot") { if (readOptNumber(p, end, d)) o.rot = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rx"):
                        if (key == "rx") { if (readOptNumber(p, end, d)) o.rotX = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ry"):
                        if (key == "ry") { if (readOptNumber(p, end, d)) o.rotY = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sx"):
                        if (key == "sx") { if (readOptNumber(p, end, d)) o.scaleX = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sy"):
                        if (key == "sy") { if (readOptNumber(p, end, d)) o.scaleY = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rect"):
                        if (key == "rect") {
                            int const n = readNumArray(p, end, arr, 4);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 4)
                                o.rect = {static_cast<float>(arr[0]), static_cast<float>(arr[1]),
                                          static_cast<float>(arr[2]), static_cast<float>(arr[3])};
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("w"):
                        if (key == "w") { if (readOptNumber(p, end, d)) o.width = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("h"):
                        if (key == "h") { if (readOptNumber(p, end, d)) o.height = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cw"):
                        if (key == "cw") { if (readOptNumber(p, end, d)) o.texW = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ch"):
                        if (key == "ch") {
                            if (readOptNumber(p, end, d)) {
                                o.texH = static_cast<float>(d);
                                o.channel = static_cast<int>(d);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("box"):
                        if (key == "box") {
                            int const n = readNumArray(p, end, arr, 2);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 2) {
                                o.boxOffX = static_cast<float>(arr[0]);
                                o.boxOffY = static_cast<float>(arr[1]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rad"):
                        if (key == "rad") { if (readOptNumber(p, end, d)) o.radius = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("obb"):
                        if (key == "obb") {
                            int const n = readNumArray(p, end, arr, 8);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 8) {
                                o.hasObb = true;
                                for (int i = 0; i < 8; ++i) o.obb[i] = static_cast<float>(arr[i]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sdir"):
                        if (key == "sdir") { if (readOptNumber(p, end, d)) o.slopeDir = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("f"):
                        if (key == "f") { if (readOptNumber(p, end, d)) flags = static_cast<unsigned>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rso"):
                        if (key == "rso") {
                            if (readBoolOrFallback(p, end, b, ok)) o.ringSpawnOnly = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ri"):
                        if (key == "ri") { if (readOptNumber(p, end, d)) o.areaRi = static_cast<short>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mat"):
                        if (key == "mat") { if (readOptNumber(p, end, d)) o.material = static_cast<short>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("g"):
                        if (key == "g") {
                            if (p < end && *p == '[') {
                                ++p;
                                jsonl::skipWs(p, end);
                                if (p < end && *p == ']') {
                                    ++p;
                                } else {
                                    while (true) {
                                        double gv = 0.0;
                                        if (!readOptNumber(p, end, gv)) {
                                            gv = 0.0;
                                            if (p >= end) return LineKind::Invalid;
                                        }
                                        short const gs = static_cast<short>(gv);
                                        if (!grpHeap) {
                                            if (nGrpStack < 16) {
                                                grpStack[nGrpStack++] = gs;
                                            } else {
                                                grpHeap = true;
                                                o.grpOff = static_cast<uint32_t>(chunk.groups.size());
                                                chunk.groups.insert(chunk.groups.end(), grpStack, grpStack + nGrpStack);
                                                chunk.groups.push_back(gs);
                                                o.grpLen = static_cast<uint16_t>(nGrpStack + 1);
                                            }
                                        } else {
                                            chunk.groups.push_back(gs);
                                            if (o.grpLen < 65535) ++o.grpLen;
                                        }
                                        jsonl::skipWs(p, end);
                                        if (p >= end) return LineKind::Invalid;
                                        if (*p == ',') { ++p; continue; }
                                        if (*p == ']') { ++p; break; }
                                        return LineKind::Invalid;
                                    }
                                }
                            } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sec"):
                        if (key == "sec") {
                            int const n = readNumArray(p, end, arr, 3);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 3) {
                                o.secOuter = static_cast<int>(arr[0]);
                                o.secMiddle = static_cast<int>(arr[1]);
                                o.secInner = static_cast<int>(arr[2]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tgt"):
                        if (key == "tgt") { if (readOptNumber(p, end, d)) { tr.targetGroup = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("dur"):
                        if (key == "dur") { if (readOptNumber(p, end, d)) { tr.duration = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("touch"):
                        if (key == "touch") {
                            if (readBoolOrFallback(p, end, b, ok)) o.touchTriggered = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("spawn"):
                        if (key == "spawn") {
                            if (readBoolOrFallback(p, end, b, ok)) o.spawnTriggered = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("multi"):
                        if (key == "multi") {
                            if (readBoolOrFallback(p, end, b, ok)) o.multiTriggered = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("multiAct"):
                        if (key == "multiAct") {
                            if (readBoolOrFallback(p, end, b, ok)) o.multiActivate = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rev"):
                        if (key == "rev") {
                            if (readBoolOrFallback(p, end, b, ok)) o.reverse = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("single"):
                        if (key == "single") {
                            if (readBoolOrFallback(p, end, b, ok)) o.singlePTouch = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sp"):
                        if (key == "sp") {
                            int const n = readNumArray(p, end, arr, 2);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 2) {
                                hasSp = true;
                                o.startX = static_cast<float>(arr[0]);
                                o.startY = static_cast<float>(arr[1]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("srs"):
                        if (key == "srs") {
                            int const n = readNumArray(p, end, arr, 4);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 4) {
                                hasSrs = true;
                                o.hasStartRS = true;
                                o.startRotX = static_cast<float>(arr[0]);
                                o.startRotY = static_cast<float>(arr[1]);
                                o.startScaleX = static_cast<float>(arr[2]);
                                o.startScaleY = static_cast<float>(arr[3]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tp"):
                        if (key == "tp") { if (readOptNumber(p, end, d)) { tr.tpOrange = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpy"):
                        if (key == "tpy") { if (readOptNumber(p, end, d)) { tr.tpYOffset = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpyellow"):
                        if (key == "tpyellow") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpYellow = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpgrav"):
                        if (key == "tpgrav") { if (readOptNumber(p, end, d)) { tr.tpGravity = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpsave"):
                        if (key == "tpsave") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpSaveOffset = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpix"):
                        if (key == "tpix") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpIgnoreX = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpiy"):
                        if (key == "tpiy") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpIgnoreY = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpsf"):
                        if (key == "tpsf") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpStaticForce = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpsfv"):
                        if (key == "tpsfv") { if (readOptNumber(p, end, d)) { tr.tpStaticForceV = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpsfa"):
                        if (key == "tpsfa") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpStaticForceAdd = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tprd"):
                        if (key == "tprd") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpRedirectDash = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tprf"):
                        if (key == "tprf") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpRedirectForce = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpsg"):
                        if (key == "tpsg") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpSnapGround = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tprfm"):
                        if (key == "tprfm") { if (readOptNumber(p, end, d)) { tr.tpRedirectMod = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tprfmin"):
                        if (key == "tprfmin") { if (readOptNumber(p, end, d)) { tr.tpRedirectMin = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tprfmax"):
                        if (key == "tprfmax") { if (readOptNumber(p, end, d)) { tr.tpRedirectMax = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpease"):
                        if (key == "tpease") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpEase = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpic"):
                        if (key == "tpic") {
                            if (readBoolOrFallback(p, end, b, ok)) o.tpInstantCam = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fb"):
                        if (key == "fb") {
                            int const n = readNumArray(p, end, arr, 6);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 6) {
                                tr.force = static_cast<float>(arr[0]);
                                tr.forceMin = static_cast<float>(arr[1]);
                                tr.forceMax = static_cast<float>(arr[2]);
                                o.forceRelative = arr[3] != 0.0;
                                o.forceRange = arr[4] != 0.0;
                                tr.forceKey = static_cast<int>(arr[5]);
                                hasTrig = true;
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("dashSpeed"):
                        if (key == "dashSpeed") { if (readOptNumber(p, end, d)) { tr.dashSpeed = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("endBoost"):
                        if (key == "endBoost") { if (readOptNumber(p, end, d)) { tr.endBoost = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("maxDur"):
                        if (key == "maxDur") { if (readOptNumber(p, end, d)) { tr.maxDuration = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("allowCollide"):
                        if (key == "allowCollide") {
                            if (readBoolOrFallback(p, end, b, ok)) o.allowCollide = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("stopSlide"):
                        if (key == "stopSlide") {
                            if (readBoolOrFallback(p, end, b, ok)) o.stopSlide = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ctr"):
                        if (key == "ctr") { if (readOptNumber(p, end, d)) { tr.centerGroup = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mv"):
                        if (key == "mv") {
                            int const n = readNumArray(p, end, arr, 2);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 2) {
                                tr.mvX = static_cast<float>(arr[0]);
                                tr.mvY = static_cast<float>(arr[1]);
                                hasTrig = true;
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ease"):
                        if (key == "ease") { if (readOptNumber(p, end, d)) { tr.easing = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rate"):
                        if (key == "rate") { if (readOptNumber(p, end, d)) { tr.easingRate = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mtm"):
                        if (key == "mtm") { if (readOptNumber(p, end, d)) { tr.moveTargetMode = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tmc"):
                        if (key == "tmc") { if (readOptNumber(p, end, d)) { tr.targetModCenter = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mmx"):
                        if (key == "mmx") { if (readOptNumber(p, end, d)) { tr.moveModX = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mmy"):
                        if (key == "mmy") { if (readOptNumber(p, end, d)) { tr.moveModY = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("dmd"):
                        if (key == "dmd") { if (readOptNumber(p, end, d)) { tr.dirDistance = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rdeg"):
                        if (key == "rdeg") { if (readOptNumber(p, end, d)) { tr.rotDeg = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("t360"):
                        if (key == "t360") { if (readOptNumber(p, end, d)) { tr.times360 = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rtid"):
                        if (key == "rtid") { if (readOptNumber(p, end, d)) { tr.rotTarget = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("roff"):
                        if (key == "roff") { if (readOptNumber(p, end, d)) { tr.rotOffset = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("aim"):
                        if (key == "aim") {
                            int const n = readNumArray(p, end, arr, 5);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 5) {
                                tr.rotMinX = static_cast<int>(arr[0]);
                                tr.rotMinY = static_cast<int>(arr[1]);
                                tr.rotMaxX = static_cast<int>(arr[2]);
                                tr.rotMaxY = static_cast<int>(arr[3]);
                                tr.dynEasing = static_cast<int>(arr[4]);
                                hasTrig = true;
                                o.aimExt = true;
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fxm"):
                        if (key == "fxm") { if (readOptNumber(p, end, d)) { tr.followXMod = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fym"):
                        if (key == "fym") { if (readOptNumber(p, end, d)) { tr.followYMod = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fys"):
                        if (key == "fys") { if (readOptNumber(p, end, d)) { tr.fySpeed = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fyd"):
                        if (key == "fyd") { if (readOptNumber(p, end, d)) { tr.fyDelay = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fyo"):
                        if (key == "fyo") { if (readOptNumber(p, end, d)) { tr.fyOffset = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("fymax"):
                        if (key == "fymax") { if (readOptNumber(p, end, d)) { tr.fyMaxSpeed = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ttm"):
                        if (key == "ttm") { if (readOptNumber(p, end, d)) { tr.touchToggleMode = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tpm"):
                        if (key == "tpm") { if (readOptNumber(p, end, d)) { tr.touchPlayerMode = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("item"):
                        if (key == "item") { if (readOptNumber(p, end, d)) { tr.itemID = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("item2"):
                        if (key == "item2") { if (readOptNumber(p, end, d)) { tr.itemID2 = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ctl"):
                        if (key == "ctl") { if (readOptNumber(p, end, d)) { tr.controlID = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("zoom"):
                        if (key == "zoom") { if (readOptNumber(p, end, d)) { tr.zoom = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tw"):
                        if (key == "tw") { if (readOptNumber(p, end, d)) { tr.timeWarpMod = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sdel"):
                        if (key == "sdel") { if (readOptNumber(p, end, d)) { tr.spawnDelay = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sdr"):
                        if (key == "sdr") { if (readOptNumber(p, end, d)) { tr.spawnDelayRange = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cnt"):
                        if (key == "cnt") { if (readOptNumber(p, end, d)) { tr.count = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cmp"):
                        if (key == "cmp") { if (readOptNumber(p, end, d)) { tr.compare = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cmul"):
                        if (key == "cmul") { if (readOptNumber(p, end, d)) { tr.countMult = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("stop"):
                        if (key == "stop") { if (readOptNumber(p, end, d)) { tr.stopCmd = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("grav"):
                        if (key == "grav") { if (readOptNumber(p, end, d)) { tr.gravityValue = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("opt"):
                        if (key == "opt") { if (readOptNumber(p, end, d)) { tr.optFlags = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("optv"):
                        if (key == "optv") { tr.optValues = readOptNumber(p, end, d) ? static_cast<int>(d) : 0; hasTrig = true; }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("po"):
                        if (key == "po") {
                            int const n = readNumArray(p, end, arr, 2);
                            if (n == -1) return LineKind::Invalid;
                            if (n == 2) {
                                o.posOffX = static_cast<float>(arr[0]);
                                o.posOffY = static_cast<float>(arr[1]);
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("sws"):
                        if (key == "sws") { if (readOptNumber(p, end, d)) o.sws = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("shs"):
                        if (key == "shs") { if (readOptNumber(p, end, d)) o.shs = static_cast<float>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("tf"):
                        if (key == "tf") { if (readOptNumber(p, end, d)) o.tflags = static_cast<uint32_t>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cpts"):
                        if (key == "cpts") { if (readOptNumber(p, end, d)) { tr.collectPoints = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("aot"):
                        if (key == "aot") {
                            if (readBoolOrFallback(p, end, b, ok)) o.animOnTrigger = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("lnk"):
                        if (key == "lnk") { if (readOptNumber(p, end, d)) { tr.linkedGroup = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("mopt"):
                        if (key == "mopt") {
                            if (readBoolOrFallback(p, end, b, ok)) o.moveOpt = b;
                            if (!ok) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("ord"):
                        if (key == "ord") { if (readOptNumber(p, end, d)) o.ord = static_cast<int>(d); }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgm"):
                        if (key == "rgm") { if (readOptNumber(p, end, d)) { tr.rgMove = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgg"):
                        if (key == "rgg") { if (readOptNumber(p, end, d)) { tr.rgGround = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgf"):
                        if (key == "rgf") { if (readOptNumber(p, end, d)) { tr.rgFlags = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgc"):
                        if (key == "rgc") { if (readOptNumber(p, end, d)) { tr.rgChannel = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("cam"):
                        if (key == "cam") { if (readOptNumber(p, end, d)) { tr.camFlags = static_cast<int>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("remap"):
                        if (key == "remap") {
                            remapScratch.clear();
                            if (p < end && *p == '[') {
                                ++p;
                                jsonl::skipWs(p, end);
                                if (p < end && *p == ']') {
                                    ++p;
                                } else {
                                    while (true) {
                                        double rv = 0.0;
                                        if (!readOptNumber(p, end, rv)) {
                                            rv = 0.0;
                                            if (p >= end) return LineKind::Invalid;
                                        }
                                        remapScratch.push_back(static_cast<int>(rv));
                                        jsonl::skipWs(p, end);
                                        if (p >= end) return LineKind::Invalid;
                                        if (*p == ',') { ++p; continue; }
                                        if (*p == ']') { ++p; break; }
                                        return LineKind::Invalid;
                                    }
                                }
                                hasRemap = remapScratch.size() >= 2;
                            } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgx"):
                        if (key == "rgx") { if (readOptNumber(p, end, d)) { tr.rgModX = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("rgy"):
                        if (key == "rgy") { if (readOptNumber(p, end, d)) { tr.rgModY = static_cast<float>(d); hasTrig = true; } }
                        else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("kv"):
                        if (key == "kv") {
                            if (p < end && *p == '"') {
                                if (!jsonl::parseRawStringView(p, end, kvRaw, kvEsc)) return LineKind::Invalid;
                                hasKv = !kvRaw.empty();
                            } else {
                                hasKv = false;
                                if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    case kh("txt"):
                        if (key == "txt") {
                            if (p < end && *p == '"') {
                                if (!jsonl::parseRawStringView(p, end, txtRaw, txtEsc)) return LineKind::Invalid;
                                hasTxt = !txtRaw.empty();
                            } else {
                                hasTxt = false;
                                if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                            }
                        } else if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    default:
                        if (!jsonl::skipJsonValue(p, end)) return LineKind::Invalid;
                        break;
                    }

                    jsonl::skipWs(p, end);
                    if (p >= end) return LineKind::Invalid;
                    if (*p == ',') {
                        ++p;
                        continue;
                    }
                    if (*p == '}') {
                        ++p;
                        break;
                    }
                    return LineKind::Invalid;
                }
            }

            auto bit = [&](int i) noexcept { return ((flags >> i) & 1u) != 0; };
            o.trigger = bit(2);

            constexpr bool kSkipInertDeco = true;
            if (kSkipInertDeco && o.cls == 0 && o.type == Decoration && nGrpStack == 0 && !grpHeap && !o.trigger &&
                !o.touchTriggered && !o.spawnTriggered && tr.targetGroup <= 0 && tr.centerGroup <= 0 &&
                tr.linkedGroup <= 0 && !o.ringSpawnOnly && tr.tpOrange == 0 && !hasKv && !hasTxt && !hasRemap &&
                !isSpecialDecoId(o.id)) {
                ++chunk.skippedDeco;
                return LineKind::ObjSkipped;
            }

            if (!grpHeap && nGrpStack > 0) {
                o.grpOff = static_cast<uint32_t>(chunk.groups.size());
                o.grpLen = static_cast<uint16_t>(nGrpStack);
                chunk.groups.insert(chunk.groups.end(), grpStack, grpStack + nGrpStack);
            }

            o.disabled = false;
            o.extendedCollision = bit(1);
            o.passable = bit(3);
            o.noTouch = bit(4);
            o.decoration = bit(5);
            o.hide = bit(6);
            o.gripSlope = bit(7);
            o.slopeUphill = bit(8);
            o.slopeHazard = bit(9);
            o.flipX = bit(10);
            o.flipY = bit(11);
            o.invisibleBlock = bit(12);
            o.groupDisabled = bit(13);
            o.rotationAligned = bit(15);
            o.activated = bit(17);
            o.iceBlock = bit(19);
            o.dontBoostY = bit(20);
            o.dontBoostX = bit(21);
            o.extraSticky = bit(22);
            o.nonStickX = bit(23);
            o.nonStickY = bit(24);
            o.scaleStick = bit(25);
            o.highDetail = bit(26);
            o.useOuterOb = bit(27);
            o.hasNoEffects = bit(30);
            o.claimTouch = bit(31);

            if (!hasSp) {
                o.startX = o.x;
                o.startY = o.y;
            }
            if (!hasSrs) {
                o.startRotX = o.rotX;
                o.startRotY = o.rotY;
                o.startScaleX = o.scaleX;
                o.startScaleY = o.scaleY;
            }
            if ((o.type == DashRing || o.type == GravityDashRing) && !(tr.dashSpeed > 0.f)) {
                tr.dashSpeed = 1.f;
                hasTrig = true;
            }
            if (hasRemap) {
                std::vector<std::pair<int, int>> table;
                for (size_t k = 0; k + 1 < remapScratch.size(); k += 2) {
                    int const a = remapScratch[k];
                    int const b = remapScratch[k + 1];
                    bool duplicate = false;
                    for (auto& e : table) {
                        if (e.first == a) {
                            e.second = b;
                            duplicate = true;
                            break;
                        }
                    }
                    if (!duplicate) table.emplace_back(a, b);
                }
                chunk.remaps.push_back(std::move(table));
                tr.remapIdx = static_cast<int>(chunk.remaps.size()); // 1-based local index
                hasTrig = true;
            }
            if (hasKv) {
                if (!kvEsc) {
                    chunk.exts.push_back(parseExtProps(kvRaw));
                } else {
                    jsonl::decodeJsonString(kvRaw, strScratch);
                    chunk.exts.push_back(parseExtProps(strScratch));
                }
                o.ext = static_cast<int>(chunk.exts.size()) - 1;
            }
            if (hasTxt) {
                if (!txtEsc) {
                    chunk.texts.emplace_back(static_cast<int>(chunk.objs.size()), std::string(txtRaw));
                } else {
                    jsonl::decodeJsonString(txtRaw, strScratch);
                    chunk.texts.emplace_back(static_cast<int>(chunk.objs.size()), strScratch);
                }
            }
            if (hasTrig) {
                o.trigIdx = static_cast<int>(chunk.trigs.size());
                chunk.trigs.push_back(tr);
            }
            deriveSpriteScales(o);
            return LineKind::ObjKept;
        }

        // applies an event line (level / parents / startpos / arearand) using the full jsonl parser
        bool applyEventLine(std::string_view line, size_t lineNo, World& world,
                            std::vector<std::pair<int, int>>& parentUids, std::string* err) {
            jsonl::Value json;
            if (!jsonl::parseLine(line, json)) {
                if (err) *err = "invalid JSON line " + std::to_string(lineNo);
                return false;
            }
            std::string const ev = json.strOr("ev");
            if (ev == "level") {
                world.levelName = json.strOr("level");
                world.levelId = json.intOr("levelId");
                world.length = static_cast<float>(json.numOr("length"));
                world.groundP1 = static_cast<float>(json.numOr("groundP1", 105.0));
                world.groundShip = static_cast<float>(json.numOr("groundShip", 0.0));
                world.minPortalY = static_cast<float>(json.numOr("minPortalY"));
                world.maxPortalY = static_cast<float>(json.numOr("maxPortalY"));
                world.platformer = json.boolOr("platformer");
                world.maxGameplayY = static_cast<float>(json.numOr("maxGameplayY", 0.0));
                world.winW = static_cast<float>(json.numOr("winW", 0.0));
                world.winH = static_cast<float>(json.numOr("winH", 0.0));
                world.hasEndPortal = json.boolOr("endPortal", !world.platformer);
                world.camClampA = json.boolOr("kA23");
                world.camClampB = json.boolOr("kA24");
                world.camUnk322a = json.boolOr("unk322a");
                world.gdVersion = json.intOr("gdv", 22091);
                if (json.get("tps")) world.setTps(json.numOr("tps", 240.0));
                world.startYVelocity = static_cast<float>(json.numOr("startYVel"));
                world.startSpawnGroupId = json.intOr("startSpawnId");
                world.startMirror = json.boolOr("startMirror");
                world.startFreeMode = json.boolOr("startFree");
                world.p2SpawnGroup = json.intOr("p2Spawn");
                world.camTestMode = json.boolOr("testMode");
                world.twoPlayer = json.boolOr("twoPlayer");
                world.gridSnapOff = json.boolOr("gridSnapOff");
                world.enable22 = json.boolOr("enable22", true);
                world.ySection = json.boolOr("ySection", world.platformer);
                world.startMode = json.intOr("startMode");
                world.startSpeed = json.intOr("startSpeed");
                world.startMini = json.boolOr("startMini");
                world.startDual = json.boolOr("startDual");
                world.rotateGameplay = json.boolOr("rotateGameplay");
                world.startFlipped = json.boolOr("startFlip");
                world.startReverse = json.boolOr("startRev");
                world.spawnGroup = json.intOr("spawnGroup");
                world.fixRobotJump = json.boolOr("fixRobotJump");
                world.decreaseBoostSlide = json.boolOr("decreaseBoostSlide");
                world.allowMultiRotation = json.boolOr("multiRot");
                world.reverseSync = json.boolOr("reverseSync");
                world.enablePlayerSqueeze = json.boolOr("enablePlayerSqueeze");
                world.fixGravityBug = json.boolOr("fixGravityBug");
                world.enableImpulseFix = json.boolOr("enableImpulseFix");
                world.fixRadiusCollision = json.boolOr("fixRadius");
                world.fixNegativeScale = json.boolOr("fixNegScale");
                world.allowStaticRotate = json.boolOr("staticRotate");
                world.sortGroups = json.boolOr("sortGroups");
                world.areaParExported = json.boolOr("areaPar");
                world.moveOptExported = json.boolOr("mopt");
                world.startX = static_cast<float>(json.numOr("startX", 0.0));
                world.startY = static_cast<float>(json.numOr("startY", 105.0));
                world.hasTriggerData = json.boolOr("trig", false) || json.intOr("trig") != 0;
                return true;
            }
            if (ev == "parents") {
                if (auto* pairs = json.get("p"); pairs && pairs->kind == jsonl::Value::Array)
                    for (auto const& e : pairs->arr) {
                        if (e.kind != jsonl::Value::Array || e.arr.size() < 2) continue;
                        int const group = static_cast<int>(e.arr[0].num);
                        int const uid = static_cast<int>(e.arr[1].num);
                        if (group < 0 || group > 9999) continue;
                        if (world.groupParent.size() <= static_cast<size_t>(group))
                            world.groupParent.resize(static_cast<size_t>(group) + 1, -1);
                        parentUids.emplace_back(group, uid);
                    }
                return true;
            }
            if (ev == "startpos") {
                world.startPos.active = true;
                world.startPos.order = json.intOr("order");
                world.startPos.channel = json.intOr("channel");
                world.startPos.resetCamera = json.boolOr("resetCamera");
                world.startPos.loadTime = static_cast<float>(json.numOr("t"));
                world.startPos.path.clear();
                if (auto* values = json.get("path"); values && values->kind == jsonl::Value::Array)
                    for (auto const& e : values->arr) world.startPos.path.push_back(static_cast<float>(e.num));
                return true;
            }
            if (ev == "arearand") {
                if (auto* values = json.get("v"); values && values->kind == jsonl::Value::Array) {
                    world.areaRand.clear();
                    for (auto const& e : values->arr) world.areaRand.push_back(static_cast<float>(e.num));
                }
                return true;
            }
            return true;
        }

        void parseChunkStream(std::string const& path, LoadChunk& chunk) {
            constexpr size_t kBufCap = 2u * 1024u * 1024u;
            size_t const chunkBytes = chunk.end - chunk.begin;
            chunk.objs.reserve(std::max<size_t>(16, chunkBytes / 512));
            chunk.groups.reserve(std::max<size_t>(32, chunkBytes / 512));
            std::ifstream f(path, std::ios::binary);
            if (!f.is_open()) {
                chunk.errLine = 1;
                return;
            }
            f.seekg(static_cast<std::streamoff>(chunk.begin), std::ios::beg);
            std::string ioBuf(std::min(kBufCap, chunkBytes), '\0');
            std::string carry;
            Obj o;
            std::string strScratch;
            std::vector<int> remapScratch;
            size_t rem = chunkBytes;
            size_t lineNo = 0;
            auto handleLine = [&](std::string_view sv) -> bool {
                while (!sv.empty() && sv.back() == '\r') sv.remove_suffix(1);
                ++lineNo;
                if (sv.empty()) return true;
                size_t const prevGrpSz = chunk.groups.size();
                LineKind const kind = parseObjLine(sv, o, chunk, strScratch, remapScratch);
                if (kind == LineKind::ObjKept) {
                    chunk.objs.push_back(std::move(o));
                    return true;
                }
                if (kind == LineKind::ObjSkipped) {
                    chunk.groups.resize(prevGrpSz);
                    return true;
                }
                chunk.groups.resize(prevGrpSz);
                if (kind == LineKind::Event) {
                    chunk.evLines.emplace_back(lineNo, std::string(sv));
                    return true;
                }
                chunk.errLine = lineNo;
                return false;
            };
            while (rem > 0) {
                size_t const want = std::min(rem, ioBuf.size());
                if (!f.read(ioBuf.data(), static_cast<std::streamsize>(want))) {
                    chunk.errLine = lineNo + 1;
                    return;
                }
                rem -= want;
                char const* p = ioBuf.data();
                char const* end = p + want;
                while (p < end) {
                    char const* nl = static_cast<char const*>(std::memchr(p, '\n', static_cast<size_t>(end - p)));
                    if (!nl) {
                        carry.append(p, static_cast<size_t>(end - p));
                        break;
                    }
                    if (!carry.empty()) {
                        carry.append(p, static_cast<size_t>(nl - p));
                        if (!handleLine(carry)) return;
                        carry.clear();
                    } else {
                        if (!handleLine(std::string_view(p, static_cast<size_t>(nl - p)))) return;
                    }
                    p = nl + 1;
                }
            }
            if (!carry.empty()) {
                if (!handleLine(carry)) return;
            }
        }

        size_t countNewlinesBefore(std::string const& path, size_t limit) {
            std::ifstream f(path, std::ios::binary);
            if (!f.is_open()) return 0;
            constexpr size_t kScanCap = 256u * 1024u;
            std::string buf(std::min(kScanCap, limit), '\0');
            size_t rem = limit;
            size_t lines = 0;
            while (rem > 0) {
                size_t const want = std::min(rem, buf.size());
                if (!f.read(buf.data(), static_cast<std::streamsize>(want))) break;
                rem -= want;
                char const* p = buf.data();
                char const* end = p + want;
                while (p < end) {
                    char const* nl = static_cast<char const*>(std::memchr(p, '\n', static_cast<size_t>(end - p)));
                    if (!nl) break;
                    ++lines;
                    p = nl + 1;
                }
            }
            return lines;
        }
    }

    // loads a Recorder export (levels/<level>.objects.jsonl), fills err on failure
    bool loadLevel(std::string const& path, World& world, std::string* err) {
        std::ifstream file(path, std::ios::binary | std::ios::ate);
        if (!file.is_open()) {
            if (err) *err = "cannot open " + path;
            return false;
        }
        std::streamoff const fsizeOff = file.tellg();
        if (fsizeOff < 0) {
            if (err) *err = "cannot stat " + path;
            return false;
        }
        size_t const fileSize = static_cast<size_t>(fsizeOff);

        constexpr size_t kParallelThreshold = 2u * 1024u * 1024u;
        size_t nChunks = 1;
        if (fileSize > kParallelThreshold) {
            unsigned const hw = std::thread::hardware_concurrency();
            nChunks = std::min<size_t>(8, std::max<size_t>(1, hw ? hw : 1));
        }

        std::vector<LoadChunk> chunks(nChunks);
        if (nChunks == 1) {
            file.close();
            chunks[0].begin = 0;
            chunks[0].end = fileSize;
            parseChunkStream(path, chunks[0]);
        } else {
            size_t prevEnd = 0;
            char scanBuf[65536];
            for (size_t c = 0; c < nChunks; ++c) {
                chunks[c].begin = prevEnd;
                if (c + 1 == nChunks) {
                    chunks[c].end = fileSize;
                } else {
                    size_t target = (fileSize * (c + 1)) / nChunks;
                    if (target < prevEnd) target = prevEnd;
                    while (target < fileSize) {
                        size_t const want = std::min(sizeof(scanBuf), fileSize - target);
                        file.seekg(static_cast<std::streamoff>(target), std::ios::beg);
                        if (!file.read(scanBuf, static_cast<std::streamsize>(want))) {
                            target = fileSize;
                            break;
                        }
                        char const* nl = static_cast<char const*>(std::memchr(scanBuf, '\n', want));
                        if (nl) {
                            target += static_cast<size_t>(nl - scanBuf) + 1;
                            break;
                        }
                        target += want;
                    }
                    chunks[c].end = target;
                }
                prevEnd = chunks[c].end;
            }
            file.close();
            // Drop empty trailing chunks if any split landed on EOF.
            while (chunks.size() > 1 && chunks.back().begin == chunks.back().end) chunks.pop_back();
            std::vector<std::thread> threads;
            threads.reserve(chunks.size() - 1);
            for (size_t c = 1; c < chunks.size(); ++c)
                threads.emplace_back([&path, &ch = chunks[c]] { parseChunkStream(path, ch); });
            parseChunkStream(path, chunks[0]);
            for (auto& t : threads) t.join();
        }

        for (auto const& ch : chunks) {
            if (ch.errLine != 0) {
                size_t const absLine = countNewlinesBefore(path, ch.begin) + ch.errLine;
                if (err) *err = "invalid JSON line " + std::to_string(absLine);
                return false;
            }
        }

        std::vector<std::pair<int, int>> parentUids;
        for (auto const& ch : chunks) {
            for (auto const& [lineNo, sv] : ch.evLines) {
                if (!applyEventLine(sv, lineNo, world, parentUids, err)) return false;
            }
        }

        size_t totalObjs = world.objs.size();
        size_t totalTrigs = world.trigParams.size();
        size_t totalGroups = world.objGroups.size();
        size_t totalExts = world.ext.size();
        size_t totalRemaps = 0;
        size_t totalTexts = world.texts.size();
        size_t totalSkipped = 0;
        for (auto const& ch : chunks) {
            totalObjs += ch.objs.size();
            totalTrigs += ch.trigs.size();
            totalGroups += ch.groups.size();
            totalExts += ch.exts.size();
            totalRemaps += ch.remaps.size();
            totalTexts += ch.texts.size();
            totalSkipped += ch.skippedDeco;
        }
        world.skippedDeco += totalSkipped;
        world.objs.reserve(totalObjs);
        world.trigParams.reserve(totalTrigs);
        world.objGroups.reserve(totalGroups);
        world.ext.reserve(totalExts);
        world.texts.reserve(totalTexts);
        if (totalRemaps > 0) {
            if (world.spawnRemaps.empty()) world.spawnRemaps.emplace_back();
            world.spawnRemaps.reserve(world.spawnRemaps.size() + totalRemaps);
        }

        for (auto& ch : chunks) {
            int const objBase = static_cast<int>(world.objs.size());
            int const trigBase = static_cast<int>(world.trigParams.size());
            uint32_t const grpBase = static_cast<uint32_t>(world.objGroups.size());
            int const extBase = static_cast<int>(world.ext.size());
            int const remapBase = world.spawnRemaps.empty() ? 0 : static_cast<int>(world.spawnRemaps.size()) - 1;
            world.objGroups.insert(world.objGroups.end(), ch.groups.begin(), ch.groups.end());
            std::vector<short>().swap(ch.groups);
            for (auto& ex : ch.exts) world.ext.push_back(std::move(ex));
            std::vector<ExtProps>().swap(ch.exts);
            for (auto& rm : ch.remaps) world.spawnRemaps.push_back(std::move(rm));
            std::vector<std::vector<std::pair<int, int>>>().swap(ch.remaps);
            for (auto& [localIdx, txt] : ch.texts) world.texts.emplace_back(objBase + localIdx, std::move(txt));
            std::vector<std::pair<int, std::string>>().swap(ch.texts);
            std::vector<std::pair<size_t, std::string>>().swap(ch.evLines);
            for (auto& tr : ch.trigs) {
                if (tr.remapIdx > 0) tr.remapIdx += remapBase;
                world.trigParams.push_back(tr);
            }
            std::vector<ObjTrig>().swap(ch.trigs);
            for (auto& o : ch.objs) {
                if (o.trigIdx >= 0) o.trigIdx += trigBase;
                if (o.grpLen > 0) o.grpOff += grpBase;
                if (o.ext >= 0) o.ext += extBase;
                world.objs.push_back(std::move(o));
            }
            std::vector<Obj>().swap(ch.objs);
        }
        std::vector<LoadChunk>().swap(chunks);

        world.buildStatic();
        {
            int maxGroupId = 0;
            for (short group : world.objGroups) maxGroupId = std::max(maxGroupId, static_cast<int>(group));
            world.exportParents.assign(static_cast<size_t>(maxGroupId) + 1, -1);
            for (auto const& [group, uid] : parentUids) {
                int const idx = world.indexOfUid(uid);
                if (idx >= 0 && group >= 0 && group <= maxGroupId)
                    world.exportParents[static_cast<size_t>(group)] = idx;
            }
        }
        analyzeTriggers(world);
        world.buildPostAnalysis();
        return true;
    }

}
