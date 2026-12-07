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

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>

#include <math/util.h>
#include <wx/translation.h>

#include "pns_multi_line_placer.h"

#include "pns_debug_decorator.h"
#include "pns_joint.h"
#include "pns_optimizer.h"
#include "pns_router.h"
#include "pns_segment.h"
#include "pns_solid.h"
#include "pns_topology.h"
#include "pns_utils.h"
#include "pns_via.h"
#include "pns_walkaround.h"

namespace PNS
{

/**
 * Return the unit left hand normal of \a aDir, or a null vector if \a aDir is null.
 */
static VECTOR2D leftNormal( const VECTOR2I& aDir )
{
    VECTOR2D d( aDir );
    double   len = d.EuclideanNorm();

    if( len == 0.0 )
    {
        return VECTOR2D( 0, 0 );
    }

    return VECTOR2D( -d.y / len, d.x / len );
}


MULTI_LINE_PLACER::MULTI_LINE_PLACER( ROUTER* aRouter ) :
        PLACEMENT_ALGO( aRouter )
{
    m_leaderIdx = 0;
    m_world = nullptr;
    m_lastNode = nullptr;
    m_currentLayer = 0;
    m_startDiagonal = false;
    m_orthoMode = false;
    m_ranksFrozen = false;
    m_fitOk = false;
    m_idle = true;
}


MULTI_LINE_PLACER::~MULTI_LINE_PLACER()
{
}


VECTOR2I MULTI_LINE_PLACER::laneStartPoint( ITEM* aItem, const VECTOR2I& aRef ) const
{
    switch( aItem->Kind() )
    {
    case ITEM::SOLID_T:
        return static_cast<SOLID*>( aItem )->Pos();

    case ITEM::VIA_T:
        return static_cast<VIA*>( aItem )->Pos();

    case ITEM::SEGMENT_T:
    case ITEM::ARC_T:
    {
        // prefer the free end of a dangling track, the end closest to the leader otherwise
        NODE*    world = Router()->GetWorld();
        VECTOR2I best = aItem->Anchor( 0 );
        int      bestFree = -1;
        int64_t  bestDist = std::numeric_limits<int64_t>::max();

        for( int i = 0; i < aItem->AnchorCount(); i++ )
        {
            VECTOR2I     p = aItem->Anchor( i );
            const JOINT* jt = world->FindJoint( p, aItem );
            int          isFree = ( jt && jt->LinkCount() == 1 ) ? 1 : 0;
            int64_t      dist = ( p - aRef ).SquaredEuclideanNorm();

            if( isFree > bestFree || ( isFree == bestFree && dist < bestDist ) )
            {
                best = p;
                bestFree = isFree;
                bestDist = dist;
            }
        }

        return best;
    }

    default:
        return aRef;
    }
}


bool MULTI_LINE_PLACER::buildLanes( const VECTOR2I& aP, ITEM* aStartItem )
{
    ROUTER_IFACE* iface = Router()->GetInterface();

    m_lanes.clear();
    m_leaderIdx = 0;

    auto isUsable =
            [&]( const ITEM* aItem ) -> bool
            {
                if( !aItem->OfKind( ITEM::SOLID_T | ITEM::VIA_T | ITEM::SEGMENT_T | ITEM::ARC_T ) )
                {
                    return false;
                }

                if( !aItem->Net() || iface->GetNetCode( aItem->Net() ) <= 0 )
                {
                    return false;
                }

                return aItem->Layers().Overlaps( m_currentLayer );
            };

    if( !aStartItem || !isUsable( aStartItem ) )
    {
        Router()->SetFailureReason( _( "Multi-track routing must start from a pad, via or track "
                                       "with a net on the current layer." ) );
        return false;
    }

    LANE leaderLane;
    leaderLane.net = aStartItem->Net();
    leaderLane.startItem = aStartItem;
    leaderLane.start = aP;
    m_lanes.push_back( leaderLane );

    for( ITEM* item : m_startItems.CItems() )
    {
        if( !isUsable( item ) )
        {
            continue;
        }

        bool known = std::any_of( m_lanes.begin(), m_lanes.end(),
                                  [&]( const LANE& aLane )
                                  {
                                      return aLane.net == item->Net();
                                  } );

        if( known )
        {
            continue;
        }

        LANE lane;
        lane.net = item->Net();
        lane.startItem = item;
        lane.start = laneStartPoint( item, aP );
        m_lanes.push_back( lane );
    }

    return true;
}


int MULTI_LINE_PLACER::lanePitch( NET_HANDLE aNetA, NET_HANDLE aNetB ) const
{
    int width = m_sizes.TrackWidth();

    SEGMENT segA( SEG( VECTOR2I( 0, 0 ), VECTOR2I( 0, 0 ) ), aNetA );
    SEGMENT segB( SEG( VECTOR2I( 0, 0 ), VECTOR2I( 0, 0 ) ), aNetB );

    segA.SetWidth( width );
    segA.SetLayer( m_currentLayer );
    segB.SetWidth( width );
    segB.SetLayer( m_currentLayer );

    int clearance = Router()->GetRuleResolver()->Clearance( &segA, &segB, false );

    // the gap asked for by the user never goes below what the rules require
    int gap = std::max( { clearance, m_sizes.MinClearance(), Settings().GetMultiTrackGap() } );

    return width + gap;
}


void MULTI_LINE_PLACER::assignRanks( const VECTOR2I& aDir )
{
    VECTOR2D n = leftNormal( aDir );

    if( n.x == 0.0 && n.y == 0.0 )
    {
        return;
    }

    VECTOR2D along( n.y, -n.x );
    VECTOR2I origin = leader().start;

    struct KEY
    {
        int    idx;
        double lat;
        double lon;
    };

    std::vector<KEY> keys;

    for( int i = 0; i < LaneCount(); i++ )
    {
        VECTOR2D d( m_lanes[i].start - origin );
        keys.push_back( { i, d.Dot( n ), d.Dot( along ) } );
    }

    std::sort( keys.begin(), keys.end(),
               []( const KEY& aA, const KEY& aB )
               {
                   if( aA.lat != aB.lat )
                   {
                       return aA.lat < aB.lat;
                   }

                   return aA.lon < aB.lon;
               } );

    int leaderPos = 0;

    for( int i = 0; i < (int) keys.size(); i++ )
    {
        if( keys[i].idx == m_leaderIdx )
        {
            leaderPos = i;
        }
    }

    for( int i = 0; i < (int) keys.size(); i++ )
    {
        m_lanes[keys[i].idx].rank = i - leaderPos;
    }

    updateOffsets();
}


void MULTI_LINE_PLACER::updateOffsets()
{
    std::vector<int> byRank( m_lanes.size() );

    for( int i = 0; i < LaneCount(); i++ )
    {
        byRank[i] = i;
    }

    std::sort( byRank.begin(), byRank.end(),
               [&]( int aA, int aB )
               {
                   return m_lanes[aA].rank < m_lanes[aB].rank;
               } );

    int leaderPos = static_cast<int>( std::find( byRank.begin(), byRank.end(), m_leaderIdx ) - byRank.begin() );

    m_lanes[m_leaderIdx].offset = 0;

    for( int i = leaderPos + 1; i < LaneCount(); i++ )
    {
        const LANE& prev = m_lanes[byRank[i - 1]];
        LANE&       cur = m_lanes[byRank[i]];

        cur.offset = prev.offset + lanePitch( prev.net, cur.net );
    }

    for( int i = leaderPos - 1; i >= 0; i-- )
    {
        const LANE& prev = m_lanes[byRank[i + 1]];
        LANE&       cur = m_lanes[byRank[i]];

        cur.offset = prev.offset - lanePitch( prev.net, cur.net );
    }
}


std::vector<int> MULTI_LINE_PLACER::walkOrder() const
{
    std::vector<int> order( m_lanes.size() );

    for( int i = 0; i < LaneCount(); i++ )
    {
        order[i] = i;
    }

    std::sort( order.begin(), order.end(),
               [&]( int aA, int aB )
               {
                   int ra = m_lanes[aA].rank;
                   int rb = m_lanes[aB].rank;

                   if( std::abs( ra ) != std::abs( rb ) )
                   {
                       return std::abs( ra ) < std::abs( rb );
                   }

                   return ra > rb;
               } );

    return order;
}


bool MULTI_LINE_PLACER::Start( const VECTOR2I& aP, ITEM* aStartItem )
{
    if( !buildLanes( aP, aStartItem ) )
    {
        return false;
    }

    m_currentStart = aP;
    m_currentEnd = aP;
    m_startDiagonal = false;
    m_ranksFrozen = false;
    m_fitOk = false;
    m_stages.clear();

    NODE* world = Router()->GetWorld();

    world->KillChildren();
    initPlacement( world );

    // a lane may start in the middle of a track
    for( LANE& lane : m_lanes )
    {
        if( lane.startItem && lane.startItem->OfKind( ITEM::SEGMENT_T ) )
        {
            SplitAdjacentSegments( m_world, lane.startItem, lane.start );
        }
    }

    updateOffsets();

    return true;
}


void MULTI_LINE_PLACER::initPlacement( NODE* aParent )
{
    m_idle = false;
    m_world = aParent->Branch();
    m_lastNode = nullptr;

    for( LANE& lane : m_lanes )
    {
        lane.line = LINE();
    }
}


bool MULTI_LINE_PLACER::walkLane( NODE* aNode, LINE& aLine )
{
    WALKAROUND walkaround( aNode, Router() );

    walkaround.SetSolidsOnly( false );
    walkaround.SetDebugDecorator( Dbg() );
    walkaround.SetLogger( Logger() );
    walkaround.SetIterationLimit( Settings().WalkaroundIterationLimit() );
    walkaround.SetAllowedPolicies( { WALKAROUND::WP_CCW, WALKAROUND::WP_CW } );

    WALKAROUND::RESULT  wr = walkaround.Route( aLine );
    std::optional<LINE> best;
    double              bestLength = std::numeric_limits<double>::max();

    for( WALKAROUND::WALK_POLICY policy : { WALKAROUND::WP_CCW, WALKAROUND::WP_CW } )
    {
        if( wr.status[policy] != WALKAROUND::ST_DONE )
        {
            continue;
        }

        LINE& candidate = wr.lines[policy];

        OPTIMIZER::Optimize( &candidate, OPTIMIZER::MERGE_SEGMENTS, aNode );

        double length = candidate.CLine().Length();

        if( length < bestLength )
        {
            bestLength = length;
            best = candidate;
        }
    }

    if( !best )
    {
        return false;
    }

    aLine.SetShape( best->CLine() );
    return true;
}


bool MULTI_LINE_PLACER::routeLanes( const VECTOR2I& aP )
{
    LANE&    lead = leader();
    VECTOR2I target = aP;

    DIRECTION_45::CORNER_MODE cornerMode = Settings().GetCornerMode();
    DIRECTION_45::CORNER_MODE mode = DIRECTION_45::CORNER_MODE::MITERED_45;

    // parallel arcs would need per lane radii, keep the bundle mitered
    if( cornerMode == DIRECTION_45::CORNER_MODE::MITERED_90
            || cornerMode == DIRECTION_45::CORNER_MODE::ROUNDED_90 )
    {
        mode = DIRECTION_45::CORNER_MODE::MITERED_90;
    }

    if( m_orthoMode && target != lead.start )
    {
        // snap the cursor to the closest straight or diagonal run
        VECTOR2I delta = target - lead.start;
        VECTOR2I dirv = DIRECTION_45( delta ).ToVector();
        VECTOR2D d( dirv );
        double   t = VECTOR2D( delta ).Dot( d ) / d.Dot( d );

        target = lead.start + VECTOR2I( KiROUND( d.x * t ), KiROUND( d.y * t ) );
    }

    DIRECTION_45     dir;
    SHAPE_LINE_CHAIN leadPath = dir.BuildInitialTrace( lead.start, target, m_startDiagonal, mode );

    leadPath.Simplify();

    VECTOR2I firstDir;
    VECTOR2I lastDir;

    for( int i = 0; i < leadPath.SegmentCount(); i++ )
    {
        const SEG& s = leadPath.CSegment( i );

        if( s.A == s.B )
        {
            continue;
        }

        if( firstDir == VECTOR2I( 0, 0 ) )
        {
            firstDir = s.B - s.A;
        }

        lastDir = s.B - s.A;
    }

    if( !m_ranksFrozen && firstDir != VECTOR2I( 0, 0 ) )
    {
        assignRanks( firstDir );
    }

    VECTOR2D nEnd = leftNormal( lastDir );

    for( LANE& lane : m_lanes )
    {
        VECTOR2I laneTarget = target;

        if( lastDir == VECTOR2I( 0, 0 ) )
        {
            laneTarget = lane.start;
        }
        else if( lane.offset != 0 )
        {
            laneTarget += VECTOR2I( KiROUND( nEnd.x * lane.offset ), KiROUND( nEnd.y * lane.offset ) );
        }

        LINE l;
        l.SetNet( lane.net );
        l.SetLayer( m_currentLayer );
        l.SetWidth( m_sizes.TrackWidth() );

        // a lane that does not move stays empty rather than a zero length track
        if( laneTarget != lane.start )
        {
            SHAPE_LINE_CHAIN path = dir.BuildInitialTrace( lane.start, laneTarget, m_startDiagonal, mode );
            path.Simplify();
            l.SetShape( path );
        }

        lane.line = l;
    }

    // route the lanes from the leader outwards, each one sees the previous ones as obstacles
    NODE* scratch = m_world->Branch();
    bool  walk = Settings().Mode() != RM_MarkObstacles;

    for( int idx : walkOrder() )
    {
        LINE& l = m_lanes[idx].line;

        if( l.SegmentCount() == 0 )
        {
            continue;
        }

        if( walk && scratch->CheckColliding( &l ) )
        {
            if( !walkLane( scratch, l ) )
            {
                l = l.ClipToNearestObstacle( scratch );
            }
        }

        if( l.SegmentCount() > 0 )
        {
            LINE copy( l );
            scratch->Add( copy );
        }
    }

    m_fitOk = lead.line.SegmentCount() > 0;

    for( LANE& lane : m_lanes )
    {
        if( lane.line.SegmentCount() > 0 && scratch->CheckColliding( &lane.line ) )
        {
            PNS_DBG( Dbg(), AddItem, &lane.line, RED, 10000, wxT( "multi-lane-collision" ) );
            m_fitOk = false;
        }
    }

    delete scratch;

    // the lanes were copied into the scratch node, drop the dangling links
    for( LANE& lane : m_lanes )
    {
        lane.line.ClearLinks();
    }

    m_currentEnd = lead.line.PointCount() ? lead.line.CLine().CLastPoint() : lead.start;

    return m_fitOk;
}


bool MULTI_LINE_PLACER::Move( const VECTOR2I& aP, ITEM* aEndItem )
{
    if( m_idle || !m_world )
    {
        return false;
    }

    delete m_lastNode;
    m_lastNode = nullptr;

    bool ok = routeLanes( aP );

    m_lastNode = m_world->Branch();

    updateLeadingRatLines();

    return ok;
}


bool MULTI_LINE_PLACER::FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish )
{
    if( m_idle || !m_lastNode )
    {
        return false;
    }

    if( !m_fitOk && !Settings().AllowDRCViolations() )
    {
        return false;
    }

    LANE& lead = leader();

    if( lead.line.SegmentCount() < 1 )
    {
        return false;
    }

    bool realEnd = aForceFinish;

    if( aEndItem && aEndItem->Net() == lead.net && lead.line.CLine().CLastPoint() == aP )
    {
        realEnd = true;

        if( aEndItem->OfKind( ITEM::SEGMENT_T ) )
        {
            SplitAdjacentSegments( m_lastNode, aEndItem, aP );
        }
    }

    STAGE stage;

    stage.world = m_world;
    stage.currentStart = m_currentStart;
    stage.startDiagonal = m_startDiagonal;
    stage.ranksFrozen = m_ranksFrozen;

    for( const LANE& lane : m_lanes )
    {
        stage.starts.push_back( lane.start );
        stage.startItems.push_back( lane.startItem );
    }

    m_startDiagonal = DIRECTION_45( lead.line.CSegment( -1 ) ).IsDiagonal();

    for( LANE& lane : m_lanes )
    {
        if( lane.line.SegmentCount() == 0 )
        {
            continue;
        }

        LINE copy( lane.line );
        m_lastNode->Add( copy );
    }

    for( LANE& lane : m_lanes )
    {
        if( lane.line.PointCount() > 0 )
        {
            lane.start = lane.line.CLine().CLastPoint();
        }

        lane.startItem = nullptr;
        lane.line = LINE();
    }

    m_currentStart = lead.start;
    m_currentEnd = lead.start;

    if( realEnd )
    {
        // committing releases all the branches of the world, including m_world and m_lastNode
        Router()->CommitRouting( m_lastNode );
        m_world = nullptr;
        m_lastNode = nullptr;
        m_stages.clear();
        m_idle = true;
        return true;
    }

    // the fixed stage becomes the parent of the next one, nothing reaches the board until the
    // routing is finished
    m_stages.push_back( stage );
    m_ranksFrozen = true;
    initPlacement( m_lastNode );

    return false;
}


std::optional<VECTOR2I> MULTI_LINE_PLACER::UnfixRoute()
{
    if( m_idle || m_stages.empty() )
    {
        return std::nullopt;
    }

    STAGE stage = m_stages.back();
    m_stages.pop_back();

    // drops the fixed stage along with everything routed on top of it
    stage.world->KillChildren();

    m_world = stage.world;
    m_lastNode = nullptr;
    m_currentStart = stage.currentStart;
    m_currentEnd = stage.currentStart;
    m_startDiagonal = stage.startDiagonal;
    m_ranksFrozen = stage.ranksFrozen;

    for( size_t i = 0; i < m_lanes.size(); i++ )
    {
        m_lanes[i].start = stage.starts[i];
        m_lanes[i].startItem = stage.startItems[i];
        m_lanes[i].line = LINE();
    }

    return leader().start;
}


bool MULTI_LINE_PLACER::CommitPlacement()
{
    // keep the fixed stages, drop the stage in progress
    if( m_world && !m_stages.empty() )
    {
        m_world->KillChildren();
        Router()->CommitRouting( m_world );
    }

    m_world = nullptr;
    m_lastNode = nullptr;
    m_stages.clear();

    for( LANE& lane : m_lanes )
    {
        lane.line = LINE();
    }

    return true;
}


bool MULTI_LINE_PLACER::AbortPlacement()
{
    // drop the stage in progress only, CommitPlacement() keeps the fixed stages
    if( m_world && !m_stages.empty() )
    {
        m_world->KillChildren();
    }
    else
    {
        Router()->GetWorld()->KillChildren();
        m_world = nullptr;
    }

    m_lastNode = nullptr;

    for( LANE& lane : m_lanes )
    {
        lane.line = LINE();
    }

    return true;
}


bool MULTI_LINE_PLACER::HasPlacedAnything() const
{
    if( !m_stages.empty() )
    {
        return true;
    }

    return std::any_of( m_lanes.begin(), m_lanes.end(),
                        []( const LANE& aLane )
                        {
                            return aLane.line.SegmentCount() > 0;
                        } );
}


bool MULTI_LINE_PLACER::SetLayer( int aLayer )
{
    if( m_idle )
    {
        m_currentLayer = aLayer;
        return true;
    }

    // vias are not supported yet, so the bundle can only change layers before it leaves
    // its start items
    if( !m_stages.empty() )
    {
        return false;
    }

    for( const LANE& lane : m_lanes )
    {
        if( !lane.startItem || !lane.startItem->Layers().Overlaps( aLayer ) )
        {
            return false;
        }
    }

    m_currentLayer = aLayer;
    updateOffsets();
    Move( m_currentEnd, nullptr );

    return true;
}


const ITEM_SET MULTI_LINE_PLACER::Traces()
{
    ITEM_SET traces;

    if( m_lanes.empty() )
    {
        return traces;
    }

    traces.Add( &leader().line );

    for( int i = 0; i < LaneCount(); i++ )
    {
        if( i != m_leaderIdx )
        {
            traces.Add( &m_lanes[i].line );
        }
    }

    return traces;
}


const std::vector<NET_HANDLE> MULTI_LINE_PLACER::CurrentNets() const
{
    std::vector<NET_HANDLE> nets;

    if( m_lanes.empty() )
    {
        return nets;
    }

    nets.push_back( leader().net );

    for( int i = 0; i < LaneCount(); i++ )
    {
        if( i != m_leaderIdx )
        {
            nets.push_back( m_lanes[i].net );
        }
    }

    return nets;
}


NODE* MULTI_LINE_PLACER::CurrentNode( bool aLoopsRemoved ) const
{
    if( m_lastNode )
    {
        return m_lastNode;
    }

    if( m_world )
    {
        return m_world;
    }

    return Router()->GetWorld();
}


void MULTI_LINE_PLACER::FlipPosture()
{
    m_startDiagonal = !m_startDiagonal;

    if( !m_idle )
    {
        Move( m_currentEnd, nullptr );
    }
}


void MULTI_LINE_PLACER::UpdateSizes( const SIZES_SETTINGS& aSizes )
{
    m_sizes = aSizes;

    if( !m_idle )
    {
        updateOffsets();
    }
}


void MULTI_LINE_PLACER::SetOrthoMode( bool aOrthoMode )
{
    m_orthoMode = aOrthoMode;

    if( !m_idle )
    {
        Move( m_currentEnd, nullptr );
    }
}


void MULTI_LINE_PLACER::GetModifiedNets( std::vector<NET_HANDLE>& aNets ) const
{
    for( const LANE& lane : m_lanes )
    {
        aNets.push_back( lane.net );
    }
}


void MULTI_LINE_PLACER::updateLeadingRatLines()
{
    if( !m_lastNode )
    {
        return;
    }

    TOPOLOGY topo( m_lastNode, Router()->GetInterface() );

    for( LANE& lane : m_lanes )
    {
        SHAPE_LINE_CHAIN ratLine;

        if( lane.line.SegmentCount() > 0 && topo.LeadingRatLine( &lane.line, ratLine ) )
        {
            Router()->GetInterface()->DisplayRatline( ratLine, lane.net );
        }
    }
}

} // namespace PNS
