/*
 * KiRouter - a push-and-(sometimes-)shove PCB router
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef __PNS_MULTI_LINE_PLACER_H
#define __PNS_MULTI_LINE_PLACER_H

#include <optional>
#include <vector>

#include <math/vector2d.h>
#include <geometry/direction45.h>

#include "pns_line.h"
#include "pns_node.h"
#include "pns_placement_algo.h"
#include "pns_sizes_settings.h"

namespace PNS
{

class ROUTER;

/**
 * Multi-track (bus) placement algorithm.
 *
 * Routes a group of tracks belonging to different nets at once.  One of the tracks (the
 * leader) follows the cursor, the remaining ones (followers) run parallel to it at the minimum
 * pitch allowed by the track width and the clearance rules.  In walkaround and shove modes the
 * followers walk around the obstacles and the previously placed tracks of the bundle, which
 * makes them hug the leader.
 *
 * Fixed stages are kept in a chain of node branches, so they can be undone one by one, and are
 * committed to the board when the routing is finished.
 */
class MULTI_LINE_PLACER : public PLACEMENT_ALGO
{
public:
    MULTI_LINE_PLACER( ROUTER* aRouter );
    ~MULTI_LINE_PLACER();

    /**
     * Set the items (pads, vias, tracks) the bundle starts from.  One track is routed for
     * each distinct net found among them.  Must be called before Start().
     */
    void SetStartItems( const ITEM_SET& aItems ) { m_startItems = aItems; }

    const ITEM_SET& GetStartItems() const { return m_startItems; }

    /// @copydoc PLACEMENT_ALGO::Start()
    bool Start( const VECTOR2I& aP, ITEM* aStartItem ) override;

    /// @copydoc PLACEMENT_ALGO::Move()
    bool Move( const VECTOR2I& aP, ITEM* aEndItem ) override;

    /// @copydoc PLACEMENT_ALGO::FixRoute()
    bool FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish ) override;

    /// @copydoc PLACEMENT_ALGO::UnfixRoute()
    std::optional<VECTOR2I> UnfixRoute() override;

    /// @copydoc PLACEMENT_ALGO::CommitPlacement()
    bool CommitPlacement() override;

    /// @copydoc PLACEMENT_ALGO::AbortPlacement()
    bool AbortPlacement() override;

    /// @copydoc PLACEMENT_ALGO::HasPlacedAnything()
    bool HasPlacedAnything() const override;

    /// @copydoc PLACEMENT_ALGO::SetLayer()
    bool SetLayer( int aLayer ) override;

    /// Return the routed tracks, the leader first.
    const ITEM_SET Traces() override;

    const VECTOR2I& CurrentStart() const override { return m_currentStart; }

    const VECTOR2I& CurrentEnd() const override { return m_currentEnd; }

    /// Return the nets of all routed tracks, the leader first.
    const std::vector<NET_HANDLE> CurrentNets() const override;

    int CurrentLayer() const override { return m_currentLayer; }

    NODE* CurrentNode( bool aLoopsRemoved = false ) const override;

    void FlipPosture() override;

    void UpdateSizes( const SIZES_SETTINGS& aSizes ) override;

    void SetOrthoMode( bool aOrthoMode ) override;

    void GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const override;

    /// Return the number of tracks in the bundle.
    int LaneCount() const { return static_cast<int>( m_lanes.size() ); }

private:
    struct LANE
    {
        NET_HANDLE net = nullptr;
        ITEM*      startItem = nullptr;   ///< item the lane starts from, null after a fix
        VECTOR2I   start;                 ///< start point of the current stage
        int        rank = 0;              ///< position across the bundle, leader is 0
        int        offset = 0;            ///< signed lateral distance from the leader
        LINE       line;                  ///< current shape of the lane (not owned by any node)
        LINE       startNeck;             ///< first part of the lane, at the start track width
        LINE       endNeck;               ///< last part of the lane, at the destination width
        SEGMENT*   trimSeg = nullptr;     ///< end of the previous stage to pull back, if any
        VECTOR2I   trimEnd;               ///< new end point of \a trimSeg

        /// The non empty parts of the lane, in routing order.
        std::vector<LINE*> Pieces()
        {
            std::vector<LINE*> pieces;

            for( LINE* l : { &startNeck, &line, &endNeck } )
            {
                if( l->SegmentCount() > 0 )
                {
                    pieces.push_back( l );
                }
            }

            return pieces;
        }

        /// The last non empty part of the lane, or null.
        LINE* LastPiece()
        {
            std::vector<LINE*> pieces = Pieces();
            return pieces.empty() ? nullptr : pieces.back();
        }

        void ClearLines()
        {
            line = LINE();
            startNeck = LINE();
            endNeck = LINE();
        }
    };

    /// State needed to go back to the beginning of a fixed stage
    struct STAGE
    {
        NODE*                 world = nullptr;   ///< node the stage was routed in
        std::vector<VECTOR2I> starts;
        std::vector<ITEM*>    startItems;
        VECTOR2I              currentStart;
        bool                  startDiagonal = false;
        bool                  ranksFrozen = false;
        VECTOR2I              prevDir;
    };

    /// Build the list of lanes from the start items, the leader being the lane of \a aStartItem.
    bool buildLanes( const VECTOR2I& aP, ITEM* aStartItem );

    /// Pick the point a lane should start from for a given start item.
    VECTOR2I laneStartPoint( ITEM* aItem, const VECTOR2I& aRef ) const;

    /// Sort the lanes across the routing direction \a aDir and compute their lateral offsets.
    void assignRanks( const VECTOR2I& aDir );

    /**
     * Line up the start tracks before routing.  When every lane starts from the free end of a
     * track and those tracks run parallel, the tracks out of line are moved sideways onto an even
     * spacing, by sliding the corner before their last segment along the segment before it.
     * Tracks that cannot be moved cleanly are left alone, the fan-in jogs them later.
     */
    void alignStarts();

    /// Recompute the lateral offsets of the lanes using the current sizes and clearances.
    void updateOffsets();

    /// Minimum center to center distance between the tracks of two nets.
    int lanePitch( NET_HANDLE aNetA, NET_HANDLE aNetB ) const;

    /// Order in which the lanes are routed: the leader first, then outwards.
    std::vector<int> walkOrder() const;

    /// Start a new stage from the current lane start points, in a branch of \a aParent.
    void initPlacement( NODE* aParent );

    /// Compute the shapes of all lanes for the cursor position \a aP.
    bool routeLanes( const VECTOR2I& aP, ITEM* aEndItem );

    /// Find the closest joint of \a aNet within \a aRadius of \a aNear, for a lane to end on.
    bool findLaneTarget( NET_HANDLE aNet, const VECTOR2I& aNear, int aRadius, VECTOR2I& aTarget,
                         VECTOR2I& aArrival );

    /// Bend the end of a lane shape onto \a aTarget, arriving with \a aArrival if possible, in
    /// the last direction of the shape otherwise.
    void endLaneAt( std::vector<VECTOR2I>& aPts, const VECTOR2I& aTarget, const VECTOR2I& aArrival );

    /// Plan the transition zone used to join a destination bus whose tracks end where the
    /// leader arrives along \a aArrival.  Returns false if the destination does not fit.
    bool prepareEndAdjust( const VECTOR2I& aTarget, const VECTOR2I& aArrival,
                           const std::vector<VECTOR2I>& aTargets );

    /// Find the track end each follower should join, in the same order as the bundle.
    bool findEndTargets( const VECTOR2I& aTarget, const VECTOR2I& aArrival,
                         std::vector<VECTOR2I>& aTargets );

    /// Move the last corner of each follower onto the line of its destination track, or the end
    /// of its previous stage when the current stage is a straight run.  Changes nothing and
    /// returns false if that does not work for every follower.
    bool fitToTargets( std::vector<std::vector<VECTOR2I>>& aShapes,
                       const std::vector<VECTOR2I>& aTargets, const VECTOR2I& aArrival );

    /// Compute the lane shapes for the leader path, resetting the trims.
    bool buildShapes( const SHAPE_LINE_CHAIN& aLeadPath, const VECTOR2I& aTarget,
                      DIRECTION_45::CORNER_MODE aMode, std::vector<std::vector<VECTOR2I>>& aShapes );

    /// Segment of the previous stage of \a aLane that can be pulled back by \a aPullBack.
    SEGMENT* findTrimSegment( const LANE& aLane, const VECTOR2I& aPrevStep, int64_t aPullBack );

    /// Leader points from \a aFrom to the end, through the transition zone if there is one.
    std::vector<VECTOR2I> leaderTail( const VECTOR2I& aFrom, const VECTOR2I& aTarget,
                                      DIRECTION_45::CORNER_MODE aMode );

    /// Check the lanes against the node that gets committed and against each other.
    bool lanesCollide();

    /// Lane shapes for the first stage: the lanes fan into their slots on a gather line, then
    /// run parallel to the leader.  Returns false if the cursor is not past the gather line.
    bool fanInShapes( const SHAPE_LINE_CHAIN& aLeadPath, const VECTOR2I& aTarget,
                      DIRECTION_45::CORNER_MODE aMode, std::vector<std::vector<VECTOR2I>>& aShapes );

    /// Lane shapes for the following stages: mitered offsets of the leader, the previous stage
    /// of the inner lanes being pulled back to keep the corner uniform.
    bool continuedShapes( const SHAPE_LINE_CHAIN& aLeadPath,
                          std::vector<std::vector<VECTOR2I>>& aShapes );

    /// Fallback lane shapes: a plain two segment path from each lane start.
    void simpleShapes( const SHAPE_LINE_CHAIN& aLeadPath, DIRECTION_45::CORNER_MODE aMode,
                       std::vector<std::vector<VECTOR2I>>& aShapes );

    /// Pull back the previous stages of the lanes as decided by continuedShapes().
    void applyTrims( NODE* aNode );

    /// Walk a lane around the obstacles of \a aNode. Returns false if it got stuck.
    bool walkLane( NODE* aNode, LINE& aLine );

    void updateLeadingRatLines();

    LANE& leader() { return m_lanes[m_leaderIdx]; }
    const LANE& leader() const { return m_lanes[m_leaderIdx]; }

    ITEM_SET          m_startItems;
    std::vector<LANE> m_lanes;
    int               m_leaderIdx;

    NODE*             m_world;          ///< node holding all fixed stages, routing happens here
    NODE*             m_lastNode;       ///< m_world branch used for display and fixing
    std::vector<STAGE> m_stages;        ///< fixed stages, most recent last

    SIZES_SETTINGS    m_sizes;
    int               m_currentLayer;

    VECTOR2I          m_currentStart;
    VECTOR2I          m_currentEnd;

    bool              m_startDiagonal;
    bool              m_posture;        ///< posture used for the current shapes

    bool              m_endAdjust;      ///< joining a destination bus through a transition zone
    VECTOR2I          m_endGather;      ///< leader point where the transition zone starts
    VECTOR2I          m_endArrival;     ///< direction of the destination tracks
    std::vector<std::vector<VECTOR2I>> m_endTails; ///< per lane points from the zone to its track
    VECTOR2I          m_prevDir;        ///< direction the leader ended the last fixed stage with
    bool              m_orthoMode;
    bool              m_ranksFrozen;    ///< lanes are lined up after the first fix
    int               m_naturalPitch;   ///< spacing of an evenly spaced bus the bundle starts from

    // necks: where each lane changes from the start track width to the bundle width, and from
    // the bundle width to the destination track width.  a width of 0 means no neck
    std::vector<VECTOR2I> m_startNeckAt;
    std::vector<int>      m_startNeckWidth;
    std::vector<VECTOR2I> m_endNeckAt;
    std::vector<int>      m_endNeckWidth;
    bool              m_fitOk;
    bool              m_idle;
};

} // namespace PNS

#endif // __PNS_MULTI_LINE_PLACER_H
