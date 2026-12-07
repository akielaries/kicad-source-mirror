/*
 * This program source code file is part of KiCad, a free EDA CAD application.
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

#include "dialog_multi_track_dimensions.h"

#include <climits>

#include <wx/checkbox.h>
#include <wx/sizer.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>

#include <base_units.h>
#include <board_design_settings.h>
#include <eda_draw_frame.h>
#include <router/pns_routing_settings.h>
#include <widgets/ui_common.h>


DIALOG_MULTI_TRACK_DIMENSIONS::DIALOG_MULTI_TRACK_DIMENSIONS( EDA_DRAW_FRAME*        aParent,
                                                              BOARD_DESIGN_SETTINGS& aBoardSettings,
                                                              PNS::ROUTING_SETTINGS& aRouterSettings,
                                                              int                    aNetclassWidth ) :
        DIALOG_SHIM( aParent, wxID_ANY, _( "Multiple Tracks Dimensions" ), wxDefaultPosition,
                     wxDefaultSize, wxDEFAULT_DIALOG_STYLE ),
        m_boardSettings( aBoardSettings ),
        m_routerSettings( aRouterSettings ),
        m_netclassWidth( aNetclassWidth )
{
    wxBoxSizer*       mainSizer = new wxBoxSizer( wxVERTICAL );
    wxFlexGridSizer*  grid = new wxFlexGridSizer( 0, 3, 5, 5 );

    grid->AddGrowableCol( 1 );

    m_useNetclassWidth = new wxCheckBox( this, wxID_ANY, _( "Use netclass track width" ) );
    mainSizer->Add( m_useNetclassWidth, 0, wxALL, 10 );

    m_widthLabel = new wxStaticText( this, wxID_ANY, _( "Track width:" ) );
    m_widthCtrl = new wxTextCtrl( this, wxID_ANY );
    m_widthUnits = new wxStaticText( this, wxID_ANY, _( "mm" ) );

    grid->Add( m_widthLabel, 0, wxALIGN_CENTER_VERTICAL );
    grid->Add( m_widthCtrl, 1, wxEXPAND | wxALIGN_CENTER_VERTICAL );
    grid->Add( m_widthUnits, 0, wxALIGN_CENTER_VERTICAL );

    m_gapLabel = new wxStaticText( this, wxID_ANY, _( "Track gap:" ) );
    m_gapCtrl = new wxTextCtrl( this, wxID_ANY );
    m_gapUnits = new wxStaticText( this, wxID_ANY, _( "mm" ) );

    grid->Add( m_gapLabel, 0, wxALIGN_CENTER_VERTICAL );
    grid->Add( m_gapCtrl, 1, wxEXPAND | wxALIGN_CENTER_VERTICAL );
    grid->Add( m_gapUnits, 0, wxALIGN_CENTER_VERTICAL );

    mainSizer->Add( grid, 0, wxEXPAND | wxLEFT | wxRIGHT, 10 );

    wxStaticText* hint = new wxStaticText( this, wxID_ANY,
                                           _( "Edge to edge distance between the tracks. Use 0 for the "
                                              "minimum clearance; the gap never goes below what the "
                                              "clearance rules require." ) );
    hint->Wrap( 320 );
    hint->SetFont( KIUI::GetInfoFont( this ) );
    mainSizer->Add( hint, 0, wxALL, 10 );

    wxSizer* buttons = CreateSeparatedButtonSizer( wxOK | wxCANCEL );
    mainSizer->Add( buttons, 0, wxEXPAND | wxALL, 10 );

    SetSizer( mainSizer );

    m_width = std::make_unique<UNIT_BINDER>( aParent, m_widthLabel, m_widthCtrl, m_widthUnits );
    m_gap = std::make_unique<UNIT_BINDER>( aParent, m_gapLabel, m_gapCtrl, m_gapUnits );

    m_useNetclassWidth->Bind( wxEVT_CHECKBOX, &DIALOG_MULTI_TRACK_DIMENSIONS::onUseNetclassWidth,
                              this );

    SetInitialFocus( m_widthCtrl );
    SetupStandardButtons();

    finishDialogSettings();
}


bool DIALOG_MULTI_TRACK_DIMENSIONS::TransferDataToWindow()
{
    bool useNetclass = m_boardSettings.UseNetClassTrack();

    m_useNetclassWidth->SetValue( useNetclass );
    m_width->SetValue( useNetclass ? m_netclassWidth : m_boardSettings.GetCurrentTrackWidth() );
    m_width->Enable( !useNetclass );
    m_gap->SetValue( m_routerSettings.GetMultiTrackGap() );

    return true;
}


bool DIALOG_MULTI_TRACK_DIMENSIONS::TransferDataFromWindow()
{
    const int minWidth = pcbIUScale.mmToIU( 0.01 );

    if( !m_useNetclassWidth->GetValue() && !m_width->Validate( minWidth, INT_MAX ) )
    {
        return false;
    }

    if( !m_gap->Validate( 0, INT_MAX ) )
    {
        return false;
    }

    if( m_useNetclassWidth->GetValue() )
    {
        m_boardSettings.UseCustomTrackViaSize( false );
        m_boardSettings.SetTrackWidthIndex( 0 );
        m_boardSettings.m_TempOverrideTrackWidth = false;
    }
    else
    {
        // custom sizes cover vias too, keep the via size in use rather than an unset one
        if( m_boardSettings.GetCustomViaSize() <= 0 )
        {
            m_boardSettings.SetCustomViaSize( m_boardSettings.GetCurrentViaSize() );
            m_boardSettings.SetCustomViaDrill( m_boardSettings.GetCurrentViaDrill() );
        }

        m_boardSettings.SetCustomTrackWidth( m_width->GetIntValue() );
        m_boardSettings.UseCustomTrackViaSize( true );
        m_boardSettings.m_TempOverrideTrackWidth = true;
    }

    m_routerSettings.SetMultiTrackGap( m_gap->GetIntValue() );

    return true;
}


void DIALOG_MULTI_TRACK_DIMENSIONS::onUseNetclassWidth( wxCommandEvent& aEvent )
{
    bool useNetclass = m_useNetclassWidth->GetValue();

    if( useNetclass )
    {
        m_width->SetValue( m_netclassWidth );
    }

    m_width->Enable( !useNetclass );
}
