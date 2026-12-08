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
#include <wx/log.h>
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
 * Flag to enable multi-track router tracing, set WXTRACE=KICAD_PNS_MULTI to see it.
 */
static const wxChar traceMultiTrack[] = wxT( "KICAD_PNS_MULTI" );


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
    m_posture = false;
    m_endAdjust = false;
    m_orthoMode = false;
    m_ranksFrozen = false;
    m_naturalPitch = 0;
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

    // start the leader on the item itself, not wherever the click was snapped to, so that its
    // slot in the bundle lines up with the item
    if( aStartItem->OfKind( ITEM::SOLID_T | ITEM::VIA_T ) )
    {
        leaderLane.start = laneStartPoint( aStartItem, aP );
    }
    else if( aStartItem->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
    {
        VECTOR2I end = laneStartPoint( aStartItem, aP );
        int      halfWidth = static_cast<LINKED_ITEM*>( aStartItem )->Width() / 2;

        if( ( end - aP ).EuclideanNorm() <= halfWidth )
        {
            leaderLane.start = end;
        }
    }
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

    // continuing an evenly spaced bus of tracks keeps its spacing when no gap is set, rather
    // than squeezing the tracks together with a jog
    m_naturalPitch = 0;

    bool allTracks = std::all_of( m_lanes.begin(), m_lanes.end(),
                                  []( const LANE& aLane )
                                  {
                                      return aLane.startItem
                                             && aLane.startItem->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T );
                                  } );

    if( allTracks && keys.size() > 1 && Settings().GetMultiTrackGap() == 0 )
    {
        double minGap = std::numeric_limits<double>::max();
        double maxGap = 0.0;
        bool   wideEnough = true;

        for( size_t i = 1; i < keys.size(); i++ )
        {
            double gap = keys[i].lat - keys[i - 1].lat;

            minGap = std::min( minGap, gap );
            maxGap = std::max( maxGap, gap );

            if( gap < lanePitch( m_lanes[keys[i - 1].idx].net, m_lanes[keys[i].idx].net ) )
            {
                wideEnough = false;
            }
        }

        if( wideEnough && maxGap <= minGap * 1.1 )
        {
            m_naturalPitch = KiROUND( minGap );
        }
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

        cur.offset = prev.offset + std::max( m_naturalPitch, lanePitch( prev.net, cur.net ) );
    }

    for( int i = leaderPos - 1; i >= 0; i-- )
    {
        const LANE& prev = m_lanes[byRank[i + 1]];
        LANE&       cur = m_lanes[byRank[i]];

        cur.offset = prev.offset - std::max( m_naturalPitch, lanePitch( prev.net, cur.net ) );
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
    m_prevDir = VECTOR2I( 0, 0 );
    m_naturalPitch = 0;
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

    alignStarts();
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
        lane.ClearLines();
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


/**
 * Return the octilinear unit step (components in -1..1) of a direction.
 */
static VECTOR2I octStep( const VECTOR2I& aDir )
{
    return VECTOR2I( ( aDir.x > 0 ) - ( aDir.x < 0 ), ( aDir.y > 0 ) - ( aDir.y < 0 ) );
}


/**
 * Integer division rounding towards positive infinity, for a positive divisor.
 */
static int64_t ceilDiv( int64_t aNum, int64_t aDen )
{
    return aNum >= 0 ? ( aNum + aDen - 1 ) / aDen : -( ( -aNum ) / aDen );
}


/**
 * Offset a polyline sideways by \a aOffset along its left normal, mitering the corners so
 * that the result stays parallel to every segment.  The polyline must not contain zero length
 * segments.
 */
static std::vector<VECTOR2I> offsetPath( const std::vector<VECTOR2I>& aPts, int aOffset )
{
    std::vector<VECTOR2I> out;
    int                   count = static_cast<int>( aPts.size() );

    for( int i = 0; i < count; i++ )
    {
        VECTOR2D nPrev = ( i > 0 ) ? leftNormal( aPts[i] - aPts[i - 1] ) : VECTOR2D( 0, 0 );
        VECTOR2D nNext = ( i < count - 1 ) ? leftNormal( aPts[i + 1] - aPts[i] ) : VECTOR2D( 0, 0 );
        VECTOR2D m;

        if( i == 0 )
        {
            m = nNext;
        }
        else if( i == count - 1 )
        {
            m = nPrev;
        }
        else
        {
            double denom = 1.0 + nPrev.Dot( nNext );

            // a full reversal has no miter, fall back to the incoming normal
            m = ( denom < 1e-9 ) ? nPrev : ( nPrev + nNext ) / denom;
        }

        out.push_back( aPts[i] + VECTOR2I( KiROUND( m.x * aOffset ), KiROUND( m.y * aOffset ) ) );
    }

    return out;
}


/**
 * Return the points of a line chain without repeated points.
 */
static std::vector<VECTOR2I> chainPoints( const SHAPE_LINE_CHAIN& aChain )
{
    std::vector<VECTOR2I> pts;

    for( int i = 0; i < aChain.PointCount(); i++ )
    {
        if( pts.empty() || pts.back() != aChain.CPoint( i ) )
        {
            pts.push_back( aChain.CPoint( i ) );
        }
    }

    return pts;
}


/**
 * Return the direction a track joining \a aJoint should arrive with to continue the single track
 * ending there, or a null vector if the joint is not a plain track end.
 */
static VECTOR2I trackArrival( const JOINT* aJoint )
{
    if( !aJoint || aJoint->LinkCount() != 1 )
    {
        return VECTOR2I( 0, 0 );
    }

    const ITEM* item = aJoint->LinkList().front();

    if( !item->OfKind( ITEM::SEGMENT_T ) )
    {
        return VECTOR2I( 0, 0 );
    }

    const SEG& seg = static_cast<const SEGMENT*>( item )->Seg();
    VECTOR2I   other = ( seg.A == aJoint->Pos() ) ? seg.B : seg.A;

    return octStep( other - aJoint->Pos() );
}


void MULTI_LINE_PLACER::alignStarts()
{
    if( LaneCount() < 2 )
    {
        return;
    }

    struct START
    {
        int      lane = -1;
        SEGMENT* stub = nullptr;     ///< last segment, ending at the lane start
        SEGMENT* before = nullptr;   ///< segment before the stub, null if the stub cannot move
        VECTOR2I corner;             ///< point shared by the two segments
        double   lat = 0.0;          ///< lateral position of the start
    };

    std::vector<START> starts;
    VECTOR2I           fwd( 0, 0 );

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];

        if( !lane.startItem || !lane.startItem->OfKind( ITEM::SEGMENT_T ) )
        {
            return;
        }

        const JOINT* jt = m_world->FindJoint( lane.start, m_currentLayer, lane.net );

        if( !jt || jt->LinkCount() != 1 || jt->LinkList().front() != lane.startItem )
        {
            return;
        }

        START st;
        st.lane = i;
        st.stub = static_cast<SEGMENT*>( lane.startItem );

        const SEG& seg = st.stub->Seg();
        st.corner = ( seg.A == lane.start ) ? seg.B : seg.A;

        VECTOR2I d = lane.start - st.corner;

        if( d.x != 0 && d.y != 0 && std::abs( d.x ) != std::abs( d.y ) )
        {
            return;
        }

        // all the start tracks must point the same way
        if( fwd == VECTOR2I( 0, 0 ) )
        {
            fwd = octStep( d );
        }
        else if( octStep( d ) != fwd )
        {
            return;
        }

        const JOINT* cornerJt = m_world->FindJoint( st.corner, m_currentLayer, lane.net );

        if( cornerJt && cornerJt->LinkCount() == 2 )
        {
            for( ITEM* item : cornerJt->LinkList() )
            {
                if( item != st.stub && item->OfKind( ITEM::SEGMENT_T ) )
                {
                    st.before = static_cast<SEGMENT*>( item );
                }
            }
        }

        starts.push_back( st );
    }

    const VECTOR2I lat( -fwd.y, fwd.x );
    const double   stepLen = lat.EuclideanNorm() > 1.0 ? M_SQRT2 : 1.0;
    const VECTOR2I origin = leader().start;

    for( START& st : starts )
    {
        st.lat = VECTOR2D( m_lanes[st.lane].start - origin ).Dot( VECTOR2D( lat ) ) / stepLen;
    }

    std::sort( starts.begin(), starts.end(),
               []( const START& aA, const START& aB )
               {
                   return aA.lat < aB.lat;
               } );

    // keep the spacing of the tightest pair when it is wide enough, the minimum one otherwise
    double minGap = std::numeric_limits<double>::max();
    int    maxPitch = 0;

    for( size_t i = 1; i < starts.size(); i++ )
    {
        minGap = std::min( minGap, starts[i].lat - starts[i - 1].lat );
        maxPitch = std::max( maxPitch, lanePitch( m_lanes[starts[i - 1].lane].net,
                                                  m_lanes[starts[i].lane].net ) );
    }

    double pitch = ( Settings().GetMultiTrackGap() == 0 && minGap >= maxPitch ) ? minGap : 0.0;

    std::vector<double> slot( starts.size(), 0.0 );

    for( size_t i = 1; i < starts.size(); i++ )
    {
        int minPitch = lanePitch( m_lanes[starts[i - 1].lane].net, m_lanes[starts[i].lane].net );

        slot[i] = slot[i - 1] + std::max( pitch, static_cast<double>( minPitch ) );
    }

    // the track that keeps the most tracks where they are stays put
    const double tolerance = 1000.0;
    int          bestAnchor = -1;
    int          bestMoves = std::numeric_limits<int>::max();

    for( size_t a = 0; a < starts.size(); a++ )
    {
        int  moves = 0;
        bool possible = true;

        for( size_t i = 0; i < starts.size(); i++ )
        {
            double shift = starts[a].lat + slot[i] - slot[a] - starts[i].lat;

            if( std::abs( shift ) > tolerance )
            {
                moves++;
                possible = possible && starts[i].before;
            }
        }

        bool better = moves < bestMoves
                      || ( moves == bestMoves && starts[a].lane == m_leaderIdx );

        if( possible && better )
        {
            bestAnchor = static_cast<int>( a );
            bestMoves = moves;
        }
    }

    if( bestAnchor < 0 || bestMoves == 0 )
    {
        return;
    }

    for( size_t i = 0; i < starts.size(); i++ )
    {
        const START& st = starts[i];
        LANE&        lane = m_lanes[st.lane];
        double       shift = starts[bestAnchor].lat + slot[i] - slot[bestAnchor] - st.lat;

        if( std::abs( shift ) <= tolerance )
        {
            continue;
        }

        VECTOR2I newStart = lane.start + lat * KiROUND( shift / stepLen );

        // the corner slides along the segment before the stub, onto the moved stub line
        const SEG& before = st.before->Seg();
        VECTOR2I   far = ( before.A == st.corner ) ? before.B : before.A;
        VECTOR2I   back = st.corner - far;

        OPT_VECTOR2I newCorner = SEG( far, st.corner ).IntersectLines( SEG( newStart, newStart + fwd ) );

        if( !newCorner || octStep( back ) == fwd || octStep( back ) == -fwd )
        {
            continue;
        }

        bool beforeOk = VECTOR2L( *newCorner - far ).Dot( VECTOR2L( back ) ) > 0;
        bool stubOk = VECTOR2L( newStart - *newCorner ).Dot( VECTOR2L( fwd ) )
                      >= static_cast<int64_t>( st.stub->Width() ) * stepLen;

        if( !beforeOk || !stubOk )
        {
            continue;
        }

        std::unique_ptr<SEGMENT> newBefore( st.before->Clone() );
        std::unique_ptr<SEGMENT> newStub( st.stub->Clone() );

        newBefore->SetEnds( far, *newCorner );
        newStub->SetEnds( *newCorner, newStart );

        // try it in a scratch branch first, so that a collision leaves the track alone
        NODE* test = m_world->Branch();

        test->Remove( st.before );
        test->Remove( st.stub );

        SEGMENT* testBefore = newBefore->Clone();
        SEGMENT* testStub = newStub->Clone();

        test->Add( std::unique_ptr<SEGMENT>( testBefore ), true );
        test->Add( std::unique_ptr<SEGMENT>( testStub ), true );

        bool collides = test->CheckColliding( testBefore ) || test->CheckColliding( testStub );

        delete test;

        wxLogTrace( traceMultiTrack, wxT( "align: lane %d shift %.0f, collides %d" ), st.lane,
                    shift, collides ? 1 : 0 );

        if( collides )
        {
            continue;
        }

        SEGMENT* stubPtr = newStub.get();

        m_world->Remove( st.before );
        m_world->Remove( st.stub );
        m_world->Add( std::move( newBefore ), true );
        m_world->Add( std::move( newStub ), true );

        lane.start = newStart;
        lane.startItem = stubPtr;

        if( st.lane == m_leaderIdx )
        {
            m_currentStart = newStart;
            m_currentEnd = newStart;
        }
    }
}


/**
 * Return the width of a track of \a aNet ending at \a aPt, or 0 if there is none.
 */
static int trackWidthAt( NODE* aNode, const VECTOR2I& aPt, int aLayer, NET_HANDLE aNet )
{
    const JOINT* jt = aNode->FindJoint( aPt, aLayer, aNet );

    if( !jt )
    {
        return 0;
    }

    for( ITEM* item : jt->LinkList() )
    {
        if( item->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
        {
            return static_cast<LINKED_ITEM*>( item )->Width();
        }
    }

    return 0;
}


/**
 * Return the width of the track a lane starts from, or 0 if it does not start from a track.
 */
static int startTrackWidth( const ITEM* aStartItem )
{
    if( aStartItem && aStartItem->OfKind( ITEM::SEGMENT_T | ITEM::ARC_T ) )
    {
        return static_cast<const LINKED_ITEM*>( aStartItem )->Width();
    }

    return 0;
}


void MULTI_LINE_PLACER::simpleShapes( const SHAPE_LINE_CHAIN& aLeadPath,
                                      DIRECTION_45::CORNER_MODE aMode,
                                      std::vector<std::vector<VECTOR2I>>& aShapes )
{
    std::vector<VECTOR2I> leadPts = chainPoints( aLeadPath );
    DIRECTION_45          dir;

    aShapes.assign( m_lanes.size(), {} );

    if( leadPts.size() < 2 )
    {
        return;
    }

    VECTOR2D nEnd = leftNormal( leadPts.back() - leadPts[leadPts.size() - 2] );

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];

        if( i == m_leaderIdx )
        {
            aShapes[i] = leadPts;
            continue;
        }

        VECTOR2I laneTarget = leadPts.back()
                              + VECTOR2I( KiROUND( nEnd.x * lane.offset ), KiROUND( nEnd.y * lane.offset ) );

        if( laneTarget != lane.start )
        {
            aShapes[i] = chainPoints( dir.BuildInitialTrace( lane.start, laneTarget, m_posture, aMode ) );
        }
    }
}


bool MULTI_LINE_PLACER::fanInShapes( const SHAPE_LINE_CHAIN& aLeadPath, const VECTOR2I& aTarget,
                                     DIRECTION_45::CORNER_MODE aMode,
                                     std::vector<std::vector<VECTOR2I>>& aShapes )
{
    const LANE&           lead = leader();
    std::vector<VECTOR2I> rough = chainPoints( aLeadPath );

    if( rough.size() < 2 )
    {
        return false;
    }

    // everything is measured along the first leader segment (forward) and across it (lateral),
    // in steps of the octilinear unit vectors so that all the points stay on 45 degree lines
    const VECTOR2I fwd = octStep( rough[1] - rough[0] );
    const VECTOR2I lat( -fwd.y, fwd.x );
    const int64_t  stepSq = fwd.SquaredEuclideanNorm();
    const double   stepLen = std::sqrt( static_cast<double>( stepSq ) );

    auto forwardOf =
            [&]( const VECTOR2I& aPt ) -> int64_t
            {
                return VECTOR2L( aPt - lead.start ).Dot( VECTOR2L( fwd ) );
            };

    int64_t frontFwd = 0;
    int     maxOffset = 0;
    int     maxPitch = 0;

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];

        frontFwd = std::max( frontFwd, forwardOf( lane.start ) );
        maxOffset = std::max( maxOffset, std::abs( lane.offset ) );

        if( i != m_leaderIdx )
        {
            maxPitch = std::max( maxPitch, lanePitch( lead.net, lane.net ) );
        }
    }

    // run straight for a pitch past the starts before jogging, so that a jog towards a neighbour
    // does not cut past the end of the neighbour's start track
    frontFwd += stepSq * static_cast<int64_t>( std::ceil( maxPitch / stepLen ) );

    // all the lanes jog to their slot right after the start point furthest ahead.  the lanes are
    // ranked by their lateral position and every jog starts at the same forward position, so no
    // two jogs can cross
    std::vector<VECTOR2I> jogStart( m_lanes.size() );
    std::vector<VECTOR2I> jogEnd( m_lanes.size() );
    int64_t               gatherFwd = frontFwd;

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];
        int64_t     latNow = VECTOR2L( lane.start - lead.start ).Dot( VECTOR2L( lat ) );
        double      latWanted = lane.offset * stepLen;
        int64_t     jog = KiROUND( ( latWanted - latNow ) / stepSq );
        int64_t     run = std::max<int64_t>( 0, ceilDiv( frontFwd - forwardOf( lane.start ), stepSq ) );

        jogStart[i] = lane.start + fwd * run;
        jogEnd[i] = jogStart[i] + fwd * std::abs( jog ) + lat * jog;
        gatherFwd = std::max( gatherFwd, forwardOf( jogEnd[i] ) );
    }

    // lanes starting from tracks of another width keep that width through the jogs, and change
    // to the bundle width a pitch after the last jog, once they are spaced for it
    const int width = m_sizes.TrackWidth();
    bool      startNeck = false;
    int64_t   neckFwd = 0;

    for( const LANE& lane : m_lanes )
    {
        int sw = startTrackWidth( lane.startItem );

        startNeck = startNeck || ( sw > 0 && sw != width );
    }

    if( startNeck )
    {
        neckFwd = gatherFwd + stepSq * static_cast<int64_t>( std::ceil( maxPitch / stepLen ) );
        gatherFwd = neckFwd;
    }

    // leave room for the inner lanes of the first corner after the gather line
    gatherFwd += stepSq * static_cast<int64_t>( std::ceil( maxOffset / stepLen ) );

    VECTOR2I gather = lead.start + fwd * ceilDiv( gatherFwd, stepSq );

    // until the cursor goes past the gather line the bundle cannot be formed
    if( forwardOf( aTarget ) <= forwardOf( gather ) )
    {
        return false;
    }

    DIRECTION_45          dir;
    std::vector<VECTOR2I> leadPts = { lead.start };

    for( const VECTOR2I& pt : leaderTail( gather, aTarget, aMode ) )
    {
        if( leadPts.back() != pt )
        {
            leadPts.push_back( pt );
        }
    }

    if( leadPts.size() < 2 )
    {
        return false;
    }

    aShapes.assign( m_lanes.size(), {} );

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];

        if( i == m_leaderIdx )
        {
            aShapes[i] = leadPts;
            continue;
        }

        std::vector<VECTOR2I> offs = offsetPath( leadPts, lane.offset );
        std::vector<VECTOR2I> pts = { lane.start, jogStart[i], jogEnd[i] };

        // the gather corner, moved onto the lane's own forward line so the run stays straight
        int64_t along = VECTOR2L( offs[1] - jogEnd[i] ).Dot( VECTOR2L( fwd ) );
        int64_t steps = std::max<int64_t>( 0, KiROUND( static_cast<double>( along ) / stepSq ) );

        pts.push_back( jogEnd[i] + fwd * steps );
        pts.insert( pts.end(), offs.begin() + 2, offs.end() );

        aShapes[i] = pts;
    }

    if( startNeck )
    {
        for( int i = 0; i < LaneCount(); i++ )
        {
            int                    sw = startTrackWidth( m_lanes[i].startItem );
            std::vector<VECTOR2I>& pts = aShapes[i];

            if( sw <= 0 || sw == width )
            {
                continue;
            }

            // the neck goes on the straight run after the jog, before the gather corner
            size_t   runFrom = ( i == m_leaderIdx ) ? 0 : 2;
            VECTOR2I neck = pts[runFrom] + fwd * std::max<int64_t>( 0, ceilDiv( neckFwd - forwardOf( pts[runFrom] ), stepSq ) );

            if( runFrom + 1 < pts.size() && forwardOf( neck ) > forwardOf( pts[runFrom] )
                && forwardOf( neck ) < forwardOf( pts[runFrom + 1] ) )
            {
                pts.insert( pts.begin() + runFrom + 1, neck );
                m_startNeckAt[i] = neck;
                m_startNeckWidth[i] = sw;
            }
        }
    }

    return true;
}


bool MULTI_LINE_PLACER::continuedShapes( const SHAPE_LINE_CHAIN& aLeadPath,
                                         std::vector<std::vector<VECTOR2I>>& aShapes )
{
    const LANE&           lead = leader();
    std::vector<VECTOR2I> leadPts = chainPoints( aLeadPath );

    if( leadPts.size() < 2 || m_prevDir == VECTOR2I( 0, 0 ) )
    {
        return false;
    }

    // a virtual point behind the start turns the stage junction into a regular corner
    const VECTOR2I prevStep = octStep( m_prevDir );
    const int64_t  prevSq = prevStep.SquaredEuclideanNorm();

    std::vector<VECTOR2I> spine = { lead.start - prevStep * 1000 };
    spine.insert( spine.end(), leadPts.begin(), leadPts.end() );

    DIRECTION_45 dir;

    aShapes.assign( m_lanes.size(), {} );

    for( int i = 0; i < LaneCount(); i++ )
    {
        LANE& lane = m_lanes[i];

        if( i == m_leaderIdx )
        {
            aShapes[i] = leadPts;
            continue;
        }

        std::vector<VECTOR2I> offs = offsetPath( spine, lane.offset );

        // where the lane should turn, on the line of its previous stage
        int64_t  along = VECTOR2L( offs[1] - lane.start ).Dot( VECTOR2L( prevStep ) );
        int64_t  steps = KiROUND( static_cast<double>( along ) / prevSq );
        VECTOR2I corner = lane.start + prevStep * steps;

        std::vector<VECTOR2I> pts;

        if( steps >= 0 )
        {
            // outer side of the corner, the previous stage gets extended
            pts = { lane.start, corner };
        }
        else
        {
            // inner side of the corner, pull back the end of the previous stage
            SEGMENT* trim = findTrimSegment( lane, prevStep, -along );

            if( trim )
            {
                lane.trimSeg = trim;
                lane.trimEnd = corner;
                pts = { corner };
            }
            else
            {
                // the previous segment is too short, join with a plain corner instead
                std::vector<VECTOR2I> join =
                        chainPoints( dir.BuildInitialTrace( lane.start, offs[2], m_posture ) );

                if( join.size() >= 2 )
                {
                    join.pop_back();
                }
                else
                {
                    join = { lane.start };
                }

                pts = join;
            }
        }

        pts.insert( pts.end(), offs.begin() + 2, offs.end() );
        aShapes[i] = pts;
    }

    return true;
}


void MULTI_LINE_PLACER::applyTrims( NODE* aNode )
{
    for( const LANE& lane : m_lanes )
    {
        if( !lane.trimSeg )
        {
            continue;
        }

        const SEG& seg = lane.trimSeg->Seg();
        VECTOR2I   other = ( seg.A == lane.start ) ? seg.B : seg.A;

        std::unique_ptr<SEGMENT> shortened( lane.trimSeg->Clone() );
        shortened->SetEnds( other, lane.trimEnd );

        aNode->Remove( lane.trimSeg );
        aNode->Add( std::move( shortened ), true );
    }
}


bool MULTI_LINE_PLACER::findLaneTarget( NET_HANDLE aNet, const VECTOR2I& aNear, int aRadius,
                                        VECTOR2I& aTarget, VECTOR2I& aArrival )
{
    BOX2I box( aNear - VECTOR2I( aRadius, aRadius ), VECTOR2I( 2 * aRadius, 2 * aRadius ) );

    std::vector<JOINT*> joints;
    m_world->QueryJoints( box, joints, PNS_LAYER_RANGE( m_currentLayer ),
                          ITEM::SEGMENT_T | ITEM::ARC_T | ITEM::SOLID_T | ITEM::VIA_T );

    double bestDist = std::numeric_limits<double>::max();
    bool   found = false;

    for( const JOINT* jt : joints )
    {
        if( jt->Net() != aNet )
        {
            continue;
        }

        double dist = ( jt->Pos() - aNear ).EuclideanNorm();

        if( dist <= aRadius && dist < bestDist )
        {
            bestDist = dist;
            aTarget = jt->Pos();
            aArrival = trackArrival( jt );
            found = true;
        }
    }

    return found;
}


void MULTI_LINE_PLACER::endLaneAt( std::vector<VECTOR2I>& aPts, const VECTOR2I& aTarget,
                                   const VECTOR2I& aArrival )
{
    // arrive along the track being joined when there is one, so the lane simply continues it,
    // in the direction the bundle was going otherwise
    VECTOR2I lastStep = ( aArrival != VECTOR2I( 0, 0 ) ) ? aArrival
                                                         : octStep( aPts.back() - aPts[aPts.size() - 2] );

    aPts.pop_back();

    VECTOR2I     from = aPts.back();
    DIRECTION_45 dir;

    if( from == aTarget )
    {
        return;
    }

    std::vector<VECTOR2I> best;

    for( bool diagonal : { m_posture, !m_posture } )
    {
        std::vector<VECTOR2I> tail = chainPoints( dir.BuildInitialTrace( from, aTarget, diagonal ) );

        if( best.empty() )
        {
            best = tail;
        }

        if( tail.size() >= 2 && octStep( tail.back() - tail[tail.size() - 2] ) == lastStep )
        {
            best = tail;
            break;
        }
    }

    aPts.insert( aPts.end(), best.begin() + 1, best.end() );
}


SEGMENT* MULTI_LINE_PLACER::findTrimSegment( const LANE& aLane, const VECTOR2I& aPrevStep,
                                             int64_t aPullBack )
{
    const JOINT* jt = m_world->FindJoint( aLane.start, m_currentLayer, aLane.net );

    if( !jt )
    {
        return nullptr;
    }

    for( ITEM* item : jt->LinkList() )
    {
        if( !item->OfKind( ITEM::SEGMENT_T ) )
        {
            continue;
        }

        SEGMENT* seg = static_cast<SEGMENT*>( item );
        VECTOR2I other = ( seg->Seg().A == aLane.start ) ? seg->Seg().B : seg->Seg().A;
        VECTOR2I back = aLane.start - other;

        // the segment must run into the lane start and be longer than the pull back
        if( octStep( back ) == aPrevStep && VECTOR2L( back ).Dot( VECTOR2L( aPrevStep ) ) > aPullBack )
        {
            return seg;
        }
    }

    return nullptr;
}


bool MULTI_LINE_PLACER::buildShapes( const SHAPE_LINE_CHAIN& aLeadPath, const VECTOR2I& aTarget,
                                     DIRECTION_45::CORNER_MODE aMode,
                                     std::vector<std::vector<VECTOR2I>>& aShapes )
{
    for( LANE& lane : m_lanes )
    {
        lane.trimSeg = nullptr;
    }

    m_startNeckAt.assign( m_lanes.size(), VECTOR2I() );
    m_startNeckWidth.assign( m_lanes.size(), 0 );

    bool ok = m_ranksFrozen ? continuedShapes( aLeadPath, aShapes )
                            : fanInShapes( aLeadPath, aTarget, aMode, aShapes );

    if( !ok )
    {
        simpleShapes( aLeadPath, aMode, aShapes );
    }

    return ok;
}


bool MULTI_LINE_PLACER::fitToTargets( std::vector<std::vector<VECTOR2I>>& aShapes,
                                      const std::vector<VECTOR2I>& aTargets,
                                      const VECTOR2I& aArrival )
{
    std::vector<std::vector<VECTOR2I>> out = aShapes;
    std::vector<SEGMENT*>              trims( m_lanes.size() );
    std::vector<VECTOR2I>              trimEnds( m_lanes.size() );

    for( int i = 0; i < LaneCount(); i++ )
    {
        trims[i] = m_lanes[i].trimSeg;
        trimEnds[i] = m_lanes[i].trimEnd;
    }

    const VECTOR2I prevStep = octStep( m_prevDir );

    for( int i = 0; i < LaneCount(); i++ )
    {
        if( i == m_leaderIdx )
        {
            continue;
        }

        const LANE&           lane = m_lanes[i];
        std::vector<VECTOR2I> pts = out[i];
        const VECTOR2I&       dest = aTargets[i];

        if( pts.size() < 2 )
        {
            return false;
        }

        // the line the lane comes in on.  at a stage junction that is the previous stage, whose
        // end can then be moved
        VECTOR2I inFrom;
        VECTOR2I inStep;
        bool     junction = false;

        if( pts.size() == 2 && !m_ranksFrozen )
        {
            // a straight lane from its start item, the corner can go anywhere along it
            inFrom = pts[0];
            inStep = octStep( pts[1] - pts[0] );
        }
        else if( pts.size() == 2 || ( pts.size() == 3 && pts[0] == lane.start && m_ranksFrozen
                                      && octStep( pts[1] - pts[0] ) == prevStep ) )
        {
            if( !m_ranksFrozen || prevStep == VECTOR2I( 0, 0 ) )
            {
                return false;
            }

            inFrom = lane.start;
            inStep = prevStep;
            junction = true;
        }
        else
        {
            inFrom = pts[pts.size() - 3];
            inStep = octStep( pts[pts.size() - 2] - inFrom );
        }

        int64_t det = static_cast<int64_t>( aArrival.x ) * inStep.y
                      - static_cast<int64_t>( inStep.x ) * aArrival.y;

        // parallel lines never meet, a jog would be needed
        if( det == 0 )
        {
            wxLogTrace( traceMultiTrack, wxT( "fit: lane %d comes in parallel to its destination" ), i );
            return false;
        }

        // inFrom + inStep * t == dest + aArrival * u
        VECTOR2L d( dest - inFrom );
        double   t = static_cast<double>( d.x * -aArrival.y + aArrival.x * d.y ) / det;
        int64_t  steps = KiROUND( t );
        VECTOR2I corner = inFrom + inStep * steps;

        // the destination must lie ahead of the new corner
        if( VECTOR2L( dest - corner ).Dot( VECTOR2L( aArrival ) ) <= 0 )
        {
            wxLogTrace( traceMultiTrack, wxT( "fit: lane %d destination is behind its corner" ), i );
            return false;
        }

        if( junction )
        {
            if( steps >= 0 )
            {
                pts = { lane.start, corner, dest };
                trims[i] = nullptr;
            }
            else
            {
                SEGMENT* trim = findTrimSegment( lane, inStep, -steps * inStep.SquaredEuclideanNorm() );

                if( !trim )
                {
                    wxLogTrace( traceMultiTrack, wxT( "fit: lane %d previous segment too short" ), i );
                    return false;
                }

                trims[i] = trim;
                trimEnds[i] = corner;
                pts = { corner, dest };
            }
        }
        else
        {
            // the corner would fold back over the segment before it
            if( steps < 0 || ( steps == 0 && pts.size() > 2 ) )
            {
                wxLogTrace( traceMultiTrack, wxT( "fit: lane %d corner folds back" ), i );
                return false;
            }

            pts[pts.size() - 2] = corner;
            pts[pts.size() - 1] = dest;
        }

        out[i] = pts;
    }

    aShapes = out;

    for( int i = 0; i < LaneCount(); i++ )
    {
        m_lanes[i].trimSeg = trims[i];
        m_lanes[i].trimEnd = trimEnds[i];
    }

    return true;
}


bool MULTI_LINE_PLACER::findEndTargets( const VECTOR2I& aTarget, const VECTOR2I& aArrival,
                                        std::vector<VECTOR2I>& aTargets )
{
    const VECTOR2I fwd = -aArrival;
    const VECTOR2I lat( -fwd.y, fwd.x );
    const VECTOR2D arrivalNormal = leftNormal( aArrival );

    aTargets.assign( m_lanes.size(), VECTOR2I() );

    for( int i = 0; i < LaneCount(); i++ )
    {
        const LANE& lane = m_lanes[i];

        if( i == m_leaderIdx )
        {
            aTargets[i] = aTarget;
            continue;
        }

        VECTOR2I naive = aTarget + VECTOR2I( KiROUND( arrivalNormal.x * lane.offset ),
                                             KiROUND( arrivalNormal.y * lane.offset ) );
        VECTOR2I unused;

        if( !findLaneTarget( lane.net, naive, 2 * lanePitch( leader().net, lane.net ), aTargets[i],
                             unused ) )
        {
            wxLogTrace( traceMultiTrack, wxT( "targets: lane %d has no track end nearby" ), i );
            return false;
        }
    }

    // the destination tracks must be in the same order as the bundle or they would cross
    std::vector<int> byOffset( m_lanes.size() );

    for( int i = 0; i < LaneCount(); i++ )
    {
        byOffset[i] = i;
    }

    std::sort( byOffset.begin(), byOffset.end(),
               [&]( int aA, int aB )
               {
                   return m_lanes[aA].offset < m_lanes[aB].offset;
               } );

    for( size_t i = 1; i < byOffset.size(); i++ )
    {
        // lat points the other way from the bundle offsets
        int64_t latA = VECTOR2L( aTargets[byOffset[i - 1]] - aTarget ).Dot( VECTOR2L( lat ) );
        int64_t latB = VECTOR2L( aTargets[byOffset[i]] - aTarget ).Dot( VECTOR2L( lat ) );

        if( latB >= latA )
        {
            wxLogTrace( traceMultiTrack, wxT( "targets: destination order differs from the bundle" ) );
            return false;
        }
    }

    return true;
}


bool MULTI_LINE_PLACER::prepareEndAdjust( const VECTOR2I& aTarget, const VECTOR2I& aArrival,
                                          const std::vector<VECTOR2I>& aTargets )
{
    m_endAdjust = false;
    m_endTails.assign( m_lanes.size(), {} );
    m_endNeckAt.assign( m_lanes.size(), VECTOR2I() );
    m_endNeckWidth.assign( m_lanes.size(), 0 );

    // work backwards from the destination, like the fan-in at the start: forward points away
    // from the destination, towards the bundle
    const VECTOR2I fwd = -aArrival;
    const VECTOR2I lat( -fwd.y, fwd.x );
    const int64_t  stepSq = fwd.SquaredEuclideanNorm();
    const double   stepLen = std::sqrt( static_cast<double>( stepSq ) );
    const std::vector<VECTOR2I>& targets = aTargets;

    auto latOf =
            [&]( const VECTOR2I& aPt ) -> int64_t
            {
                return VECTOR2L( aPt - aTarget ).Dot( VECTOR2L( lat ) );
            };

    auto forwardOf =
            [&]( const VECTOR2I& aPt ) -> int64_t
            {
                return VECTOR2L( aPt - aTarget ).Dot( VECTOR2L( fwd ) );
            };

    int64_t frontFwd = 0;
    int     maxOffset = 0;

    int maxPitch = 0;

    for( int i = 0; i < LaneCount(); i++ )
    {
        frontFwd = std::max( frontFwd, forwardOf( targets[i] ) );
        maxOffset = std::max( maxOffset, std::abs( m_lanes[i].offset ) );

        if( i != m_leaderIdx )
        {
            maxPitch = std::max( maxPitch, lanePitch( leader().net, m_lanes[i].net ) );
        }
    }

    // stay straight for a pitch out of the destination tracks before jogging, so that a jog does
    // not cut past the end of a neighbour's track
    frontFwd += stepSq * static_cast<int64_t>( std::ceil( maxPitch / stepLen ) );

    // every lane jogs at the same distance from the destination, no two jogs can cross
    int64_t gatherFwd = frontFwd;

    for( int i = 0; i < LaneCount(); i++ )
    {
        int64_t  latNow = latOf( targets[i] );
        double   latWanted = -m_lanes[i].offset * stepLen;
        int64_t  jog = KiROUND( ( latWanted - latNow ) / stepSq );
        int64_t  run = std::max<int64_t>( 0, ceilDiv( frontFwd - forwardOf( targets[i] ), stepSq ) );
        VECTOR2I jogStart = targets[i] + fwd * run;
        VECTOR2I jogEnd = jogStart + fwd * std::abs( jog ) + lat * jog;

        gatherFwd = std::max( gatherFwd, forwardOf( jogEnd ) );

        // stored in routing order, from the bundle to the destination
        m_endTails[i] = { jogEnd, jogStart, targets[i] };
    }

    // lanes joining tracks of another width change to that width a pitch before the jogs, so the
    // jogs are already at the destination width and spacing
    const int width = m_sizes.TrackWidth();
    bool      endNeck = false;

    for( int i = 0; i < LaneCount(); i++ )
    {
        int dw = trackWidthAt( m_world, targets[i], m_currentLayer, m_lanes[i].net );

        if( dw > 0 && dw != width )
        {
            m_endNeckWidth[i] = dw;
            endNeck = true;
        }
    }

    if( endNeck )
    {
        int64_t neckFwd = gatherFwd + stepSq * static_cast<int64_t>( std::ceil( maxPitch / stepLen ) );

        for( int i = 0; i < LaneCount(); i++ )
        {
            if( m_endNeckWidth[i] == 0 )
            {
                continue;
            }

            const VECTOR2I& jogEnd = m_endTails[i].front();

            m_endNeckAt[i] = jogEnd + fwd * std::max<int64_t>( 0, ceilDiv( neckFwd - forwardOf( jogEnd ), stepSq ) );

            if( i != m_leaderIdx && m_endNeckAt[i] != jogEnd )
            {
                m_endTails[i].insert( m_endTails[i].begin(), m_endNeckAt[i] );
            }
        }

        gatherFwd = neckFwd;
    }

    // room for the inner lanes of the last corner before the zone
    gatherFwd += stepSq * static_cast<int64_t>( std::ceil( maxOffset / stepLen ) );

    m_endGather = aTarget + fwd * ceilDiv( gatherFwd, stepSq );
    m_endArrival = aArrival;
    m_endAdjust = true;

    return true;
}


std::vector<VECTOR2I> MULTI_LINE_PLACER::leaderTail( const VECTOR2I& aFrom, const VECTOR2I& aTarget,
                                                     DIRECTION_45::CORNER_MODE aMode )
{
    DIRECTION_45 dir;

    if( m_endAdjust )
    {
        // reach the transition zone already heading into the destination, then go straight
        for( bool diagonal : { m_posture, !m_posture } )
        {
            std::vector<VECTOR2I> pts =
                    chainPoints( dir.BuildInitialTrace( aFrom, m_endGather, diagonal, aMode ) );

            if( pts.size() >= 2 && octStep( pts.back() - pts[pts.size() - 2] ) == m_endArrival )
            {
                pts.push_back( aTarget );
                return pts;
            }
        }

        // the zone cannot be reached that way from here
        m_endAdjust = false;
    }

    return chainPoints( dir.BuildInitialTrace( aFrom, aTarget, m_posture, aMode ) );
}


bool MULTI_LINE_PLACER::lanesCollide()
{
    // the same query the router uses to highlight violations, on the node that gets committed
    NODE* check = m_lastNode->Branch();
    bool  collides = false;

    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            LINE copy( *piece );
            check->Add( copy, true );
        }
    }

    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            NODE::OBSTACLES obstacles;

            if( check->QueryColliding( piece, obstacles ) == 0 )
            {
                continue;
            }

            const ITEM* obs = obstacles.begin()->m_item;

            wxLogTrace( traceMultiTrack, wxT( "collide: lane net %d hits %s of net %d at (%d, %d)" ),
                        Router()->GetInterface()->GetNetCode( lane.net ),
                        obs->KindStr(), Router()->GetInterface()->GetNetCode( obs->Net() ),
                        obs->Anchor( 0 ).x, obs->Anchor( 0 ).y );
            collides = true;
        }
    }

    delete check;

    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            piece->ClearLinks();
        }
    }

    return collides;
}


bool MULTI_LINE_PLACER::routeLanes( const VECTOR2I& aP, ITEM* aEndItem )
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

    DIRECTION_45 dir;

    m_posture = m_startDiagonal;
    m_endAdjust = false;

    VECTOR2I arrival;

    // ending on the end of a track of the leader's net: bend so that the leader arrives along
    // that track, the whole bundle follows
    if( aEndItem && aEndItem->Net() == lead.net && aEndItem->OfKind( ITEM::SEGMENT_T ) )
    {
        arrival = trackArrival( m_world->FindJoint( target, aEndItem ) );

        if( arrival != VECTOR2I( 0, 0 ) )
        {
            for( bool diagonal : { m_startDiagonal, !m_startDiagonal } )
            {
                std::vector<VECTOR2I> pts =
                        chainPoints( dir.BuildInitialTrace( lead.start, target, diagonal, mode ) );

                if( pts.size() >= 2 && octStep( pts.back() - pts[pts.size() - 2] ) == arrival )
                {
                    m_posture = diagonal;
                    break;
                }
            }
        }
    }

    SHAPE_LINE_CHAIN leadPath = dir.BuildInitialTrace( lead.start, target, m_posture, mode );

    leadPath.Simplify();

    VECTOR2I firstDir;

    for( int i = 0; i < leadPath.SegmentCount(); i++ )
    {
        const SEG& seg = leadPath.CSegment( i );

        if( seg.A != seg.B )
        {
            firstDir = seg.B - seg.A;
            break;
        }
    }

    if( !m_ranksFrozen && firstDir != VECTOR2I( 0, 0 ) )
    {
        assignRanks( firstDir );
    }

    // joining a destination bus, each follower has a track of its own to end on
    std::vector<VECTOR2I> endTargets;
    bool                  haveTargets = firstDir != VECTOR2I( 0, 0 ) && arrival != VECTOR2I( 0, 0 )
                                        && LaneCount() > 1
                                        && findEndTargets( target, arrival, endTargets );

    for( LANE& lane : m_lanes )
    {
        lane.ClearLines();

        for( LINE* l : { &lane.startNeck, &lane.line, &lane.endNeck } )
        {
            l->SetNet( lane.net );
            l->SetLayer( m_currentLayer );
            l->SetWidth( m_sizes.TrackWidth() );
        }

        lane.trimSeg = nullptr;
    }

    m_endAdjust = false;
    m_endNeckAt.assign( m_lanes.size(), VECTOR2I() );
    m_endNeckWidth.assign( m_lanes.size(), 0 );
    m_startNeckAt.assign( m_lanes.size(), VECTOR2I() );
    m_startNeckWidth.assign( m_lanes.size(), 0 );

    // a bundle that does not move stays empty rather than a set of zero length tracks
    if( firstDir != VECTOR2I( 0, 0 ) )
    {
        std::vector<std::vector<VECTOR2I>> shapes;

        bool ok = buildShapes( leadPath, target, mode, shapes );
        bool fitted = false;

        // best fit: move each follower's last corner, or the end of its previous stage, onto the
        // line of its destination track, no jog needed.  this also works for the plain shapes
        // used while the destination is too close for the bundle to form
        if( haveTargets )
        {
            fitted = fitToTargets( shapes, endTargets, arrival );
        }

        wxLogTrace( traceMultiTrack, wxT( "end item %d, arrival (%d, %d), targets %d, fan-in %d, fitted %d" ),
                    aEndItem ? 1 : 0, arrival.x, arrival.y, haveTargets ? 1 : 0, ok ? 1 : 0,
                    fitted ? 1 : 0 );

        // otherwise adjust in a transition zone just before the destination
        if( haveTargets && !fitted && ok && prepareEndAdjust( target, arrival, endTargets ) )
        {
            SHAPE_LINE_CHAIN adjusted;

            for( const VECTOR2I& pt : leaderTail( lead.start, target, mode ) )
            {
                adjusted.Append( pt );
            }

            if( m_endAdjust && adjusted.SegmentCount() > 0 )
            {
                leadPath = adjusted;
                ok = buildShapes( leadPath, target, mode, shapes );
            }
        }

        if( fitted )
        {
            // each lane changes to its destination width at its last corner
            for( int i = 0; i < LaneCount(); i++ )
            {
                int dw = trackWidthAt( m_world, endTargets[i], m_currentLayer, m_lanes[i].net );

                if( dw > 0 && dw != m_sizes.TrackWidth() && shapes[i].size() >= 3 )
                {
                    m_endNeckAt[i] = shapes[i][shapes[i].size() - 2];
                    m_endNeckWidth[i] = dw;
                }
            }
        }
        else if( ok && m_endAdjust )
        {
            // each follower leaves the bundle at the transition zone and joins its own track
            for( int i = 0; i < LaneCount(); i++ )
            {
                if( i == m_leaderIdx || shapes[i].size() < 2 )
                {
                    continue;
                }

                shapes[i].pop_back();
                shapes[i].insert( shapes[i].end(), m_endTails[i].begin(), m_endTails[i].end() );
            }
        }
        else
        {
            m_endNeckWidth.assign( m_lanes.size(), 0 );
        }

        if( fitted || ( ok && m_endAdjust ) )
        {
            // nothing more to do
        }
        else if( aEndItem && aEndItem->Net() == lead.net )
        {
            // the followers end on their own nets close by, each on its own
            for( int i = 0; i < LaneCount(); i++ )
            {
                if( i == m_leaderIdx || shapes[i].size() < 2 )
                {
                    continue;
                }

                VECTOR2I laneTarget;
                VECTOR2I laneArrival;
                int      radius = 2 * lanePitch( lead.net, m_lanes[i].net );

                if( findLaneTarget( m_lanes[i].net, shapes[i].back(), radius, laneTarget, laneArrival ) )
                {
                    endLaneAt( shapes[i], laneTarget, laneArrival );
                }
            }
        }

        for( int i = 0; i < LaneCount(); i++ )
        {
            LANE&                 lane = m_lanes[i];
            std::vector<VECTOR2I> pts;

            for( const VECTOR2I& pt : shapes[i] )
            {
                if( pts.empty() || pts.back() != pt )
                {
                    pts.push_back( pt );
                }
            }

            int n = static_cast<int>( pts.size() );
            int startSplit = -1;
            int endSplit = -1;

            if( m_startNeckWidth[i] > 0 )
            {
                auto it = std::find( pts.begin(), pts.end(), m_startNeckAt[i] );

                if( it != pts.end() )
                {
                    startSplit = static_cast<int>( it - pts.begin() );
                }
            }

            if( m_endNeckWidth[i] > 0 && n >= 2 )
            {
                auto it = std::find( pts.rbegin(), pts.rend(), m_endNeckAt[i] );

                if( it != pts.rend() )
                {
                    endSplit = n - 1 - static_cast<int>( it - pts.rbegin() );
                }
                else if( SEG( pts[n - 2], pts[n - 1] ).Contains( m_endNeckAt[i] ) )
                {
                    // the leader runs straight through the zone, the neck goes on that run
                    pts.insert( pts.end() - 1, m_endNeckAt[i] );
                    endSplit = n - 1;
                    n++;
                }
            }

            if( startSplit <= 0 || ( endSplit >= 0 && startSplit >= endSplit ) )
            {
                startSplit = -1;
            }

            if( endSplit >= n - 1 )
            {
                endSplit = -1;
            }

            // the offsets are rounded to whole nanometers, which can leave a corner a nanometer
            // off a straight run.  merge those so a run stays a single segment
            auto chainOf =
                    [&]( int aFrom, int aTo ) -> SHAPE_LINE_CHAIN
                    {
                        SHAPE_LINE_CHAIN chain;

                        for( int k = aFrom; k <= aTo; k++ )
                        {
                            chain.Append( pts[k] );
                        }

                        chain.Simplify( 2 );
                        return chain;
                    };

            if( n < 2 )
            {
                continue;
            }

            if( startSplit > 0 )
            {
                lane.startNeck.SetShape( chainOf( 0, startSplit ) );
                lane.startNeck.SetWidth( m_startNeckWidth[i] );
            }

            SHAPE_LINE_CHAIN mainChain = chainOf( std::max( startSplit, 0 ),
                                                  endSplit >= 0 ? endSplit : n - 1 );

            if( mainChain.SegmentCount() > 0 )
            {
                lane.line.SetShape( mainChain );
            }

            if( endSplit >= 0 )
            {
                lane.endNeck.SetShape( chainOf( endSplit, n - 1 ) );
                lane.endNeck.SetWidth( m_endNeckWidth[i] );
            }
        }
    }

    // route the lanes from the leader outwards, each one sees the previous ones as obstacles
    NODE* scratch = m_world->Branch();
    bool  walk = Settings().Mode() != RM_MarkObstacles;

    applyTrims( scratch );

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

        for( LINE* neck : { &m_lanes[idx].startNeck, &m_lanes[idx].endNeck } )
        {
            if( neck->SegmentCount() > 0 )
            {
                LINE copy( *neck );
                scratch->Add( copy );
            }
        }
    }

    m_fitOk = lead.LastPiece() != nullptr;

    // a trimmed lane must continue from where its previous stage now ends
    for( const LANE& lane : m_lanes )
    {
        if( lane.trimSeg && lane.line.PointCount() == 0 )
        {
            m_fitOk = false;
        }
    }

    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            if( scratch->CheckColliding( piece ) )
            {
                PNS_DBG( Dbg(), AddItem, piece, RED, 10000, wxT( "multi-lane-collision" ) );
                m_fitOk = false;
            }
        }
    }

    delete scratch;

    // the lanes were copied into the scratch node, drop the dangling links
    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            piece->ClearLinks();
        }
    }

    LINE* leadEnd = lead.LastPiece();

    m_currentEnd = leadEnd ? leadEnd->CLine().CLastPoint() : lead.start;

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

    bool ok = routeLanes( aP, aEndItem );

    m_lastNode = m_world->Branch();
    applyTrims( m_lastNode );

    updateLeadingRatLines();

    return ok;
}


bool MULTI_LINE_PLACER::FixRoute( const VECTOR2I& aP, ITEM* aEndItem, bool aForceFinish )
{
    if( m_idle || !m_lastNode )
    {
        return false;
    }

    bool collide = lanesCollide();

    wxLogTrace( traceMultiTrack, wxT( "fix: fitOk %d, collide %d, allow violations %d, mode %d" ),
                m_fitOk ? 1 : 0, collide ? 1 : 0, Settings().AllowDRCViolations() ? 1 : 0,
                static_cast<int>( Settings().Mode() ) );

    if( ( !m_fitOk || collide ) && !Settings().AllowDRCViolations() )
    {
        Router()->SetFailureReason( _( "Some of the tracks collide with an obstacle or with each "
                                       "other. Move the cursor, reduce the width or gap, or allow "
                                       "DRC violations in the router settings." ) );
        return false;
    }

    LANE& lead = leader();
    LINE* leadEnd = lead.LastPiece();

    if( !leadEnd )
    {
        return false;
    }

    bool realEnd = aForceFinish;

    if( aEndItem && aEndItem->Net() == lead.net && leadEnd->CLine().CLastPoint() == aP )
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
    stage.prevDir = m_prevDir;

    for( const LANE& lane : m_lanes )
    {
        stage.starts.push_back( lane.start );
        stage.startItems.push_back( lane.startItem );
    }

    m_startDiagonal = DIRECTION_45( leadEnd->CSegment( -1 ) ).IsDiagonal();
    m_prevDir = leadEnd->CSegment( -1 ).B - leadEnd->CSegment( -1 ).A;

    for( LANE& lane : m_lanes )
    {
        for( LINE* piece : lane.Pieces() )
        {
            LINE copy( *piece );
            m_lastNode->Add( copy );

            // merge with the collinear end of the previous stage, as the single track placer
            // does, so that a run clicked halfway along stays one segment
            if( copy.LinkCount() > 0 )
            {
                simplifyNewLine( m_lastNode, copy.GetLink( copy.LinkCount() - 1 ) );
            }
        }
    }

    if( realEnd )
    {
        // commit while the lanes are still there, the router skips the commit when nothing has
        // been placed.  committing releases all the branches of the world, including m_world and
        // m_lastNode
        Router()->CommitRouting( m_lastNode );
        m_world = nullptr;
        m_lastNode = nullptr;
        m_stages.clear();
        m_idle = true;
    }

    for( LANE& lane : m_lanes )
    {
        if( LINE* last = lane.LastPiece() )
        {
            lane.start = last->CLine().CLastPoint();
        }

        lane.startItem = nullptr;
        lane.ClearLines();
    }

    m_currentStart = lead.start;
    m_currentEnd = lead.start;

    if( realEnd )
    {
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
    m_prevDir = stage.prevDir;

    for( size_t i = 0; i < m_lanes.size(); i++ )
    {
        m_lanes[i].start = stage.starts[i];
        m_lanes[i].startItem = stage.startItems[i];
        m_lanes[i].ClearLines();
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
        lane.ClearLines();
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
        lane.ClearLines();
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
                            return aLane.line.SegmentCount() > 0 || aLane.startNeck.SegmentCount() > 0
                                   || aLane.endNeck.SegmentCount() > 0;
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

    // the necks after the main lines, so that the leader's main line stays first
    for( LANE& lane : m_lanes )
    {
        for( LINE* neck : { &lane.startNeck, &lane.endNeck } )
        {
            if( neck->SegmentCount() > 0 )
            {
                traces.Add( neck );
            }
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

        LINE* last = lane.LastPiece();

        if( last && topo.LeadingRatLine( last, ratLine ) )
        {
            Router()->GetInterface()->DisplayRatline( ratLine, lane.net );
        }
    }
}

} // namespace PNS
