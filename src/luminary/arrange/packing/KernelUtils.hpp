///|/ Copyright (c) preFlight 2025+ oozeBot, LLC
///|/ Copyright (c) Prusa Research 2023 Tomáš Mészáros @tamasmeszaros
///|/
///|/ preFlight is based on PrusaSlicer and released under AGPLv3 or higher
///|/
#pragma once

#include <type_traits>

#include <luminary/arrange/packing/NFPArrangeItemTraits.hpp>
#include <luminary/arrange/packing/Beds.hpp>
#include <luminary/arrange/packing/DataStoreTraits.hpp>

namespace Luminary
{
namespace arr2
{

template<class Itm, class Bed, class Context>
bool find_initial_position(Itm &itm, const Vec2crd &sink, const Bed &bed, const Context &packing_context)
{
    bool ret = false;

    if constexpr (std::is_convertible_v<Bed, RectangleBed> || std::is_convertible_v<Bed, InfiniteBed> ||
                  std::is_convertible_v<Bed, CircleBed>)
    {
        if (all_items_range(packing_context).empty())
        {
            auto rotations = allowed_rotations(itm);
            set_rotation(itm, 0.);
            auto chull = envelope_convex_hull(itm);

            for (double rot : rotations)
            {
                auto chullcpy = chull;
                chullcpy.rotate(rot);
                auto bbitm = bounding_box(chullcpy);

                Vec2crd cb = sink;
                Vec2crd ci = bbitm.center();

                Vec2crd d = cb - ci;
                bbitm.translate(d);

                if (bounding_box(bed).contains(bbitm))
                {
                    rotate(itm, rot);
                    translate(itm, d);
                    ret = true;
                    break;
                }
            }
        }
    }
    else if constexpr (std::is_convertible_v<Bed, IrregularBed>)
    {
        // Same first-item shortcut for custom bed shapes. Without it the first item goes through the
        // NFP search, which only tries positions along the edge of the free area, so on an empty
        // bed it lands against the bed edge nearest the sink instead of at the sink itself.
        if (all_items_range(packing_context).empty())
        {
            auto rotations = allowed_rotations(itm);
            set_rotation(itm, 0.);
            auto chull = envelope_convex_hull(itm);
            const IrregularBed &ibed = bed;

            for (double rot : rotations)
            {
                auto chullcpy = chull;
                chullcpy.rotate(rot);
                Vec2crd d = sink - bounding_box(chullcpy).center();
                chullcpy.translate(d);

                // Use it only where the whole hull lies inside the bed outline (not in a notch)
                if (diff(Polygons{chullcpy}, to_polygons(ibed.poly)).empty())
                {
                    rotate(itm, rot);
                    translate(itm, d);
                    ret = true;
                    break;
                }
            }
        }
    }

    return ret;
}

template<class ArrItem>
std::optional<Vec2crd> get_gravity_sink(const ArrItem &itm)
{
    constexpr const char *SinkKey = "sink";

    std::optional<Vec2crd> ret;

    auto ptr = get_data<Vec2crd>(itm, SinkKey);

    if (ptr)
        ret = *ptr;

    return ret;
}

template<class ArrItem>
bool is_wipe_tower(const ArrItem &itm)
{
    constexpr const char *Key = "is_wipe_tower";

    return has_key(itm, Key);
}

} // namespace arr2
} // namespace Luminary
