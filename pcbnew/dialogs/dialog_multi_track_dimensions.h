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

#ifndef DIALOG_MULTI_TRACK_DIMENSIONS_H
#define DIALOG_MULTI_TRACK_DIMENSIONS_H

#include <memory>

#include <dialog_shim.h>
#include <widgets/unit_binder.h>

class wxCheckBox;
class EDA_DRAW_FRAME;
class BOARD_DESIGN_SETTINGS;

namespace PNS
{
class ROUTING_SETTINGS;
}

/**
 * Track width and gap of the tracks routed by the multi-track router.
 */
class DIALOG_MULTI_TRACK_DIMENSIONS : public DIALOG_SHIM
{
public:
    /**
     * @param aNetclassWidth is the track width of the leader netclass, shown when the netclass
     *                       width is used.
     */
    DIALOG_MULTI_TRACK_DIMENSIONS( EDA_DRAW_FRAME* aParent, BOARD_DESIGN_SETTINGS& aBoardSettings,
                                   PNS::ROUTING_SETTINGS& aRouterSettings, int aNetclassWidth );

    bool TransferDataToWindow() override;
    bool TransferDataFromWindow() override;

private:
    void onUseNetclassWidth( wxCommandEvent& aEvent );

    BOARD_DESIGN_SETTINGS& m_boardSettings;
    PNS::ROUTING_SETTINGS& m_routerSettings;
    int                    m_netclassWidth;

    wxCheckBox*            m_useNetclassWidth;
    wxStaticText*          m_widthLabel;
    wxTextCtrl*            m_widthCtrl;
    wxStaticText*          m_widthUnits;
    wxStaticText*          m_gapLabel;
    wxTextCtrl*            m_gapCtrl;
    wxStaticText*          m_gapUnits;

    // the controls are created in the constructor body, so are the binders
    std::unique_ptr<UNIT_BINDER> m_width;
    std::unique_ptr<UNIT_BINDER> m_gap;
};

#endif // DIALOG_MULTI_TRACK_DIMENSIONS_H
