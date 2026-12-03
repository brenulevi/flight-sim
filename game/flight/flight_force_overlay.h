#pragma once

#include "flight_model.h"

class Terrain;
class UiCanvas;
struct RenderView;

// A debug view (F5) of the forces on the airplane: lift and drag of every wing strip,
// body drag, each engine's thrust, weight at the center of mass, gear loads and the net
// force, plus a readout of the totals and moments. It re-evaluates the flight model for
// the current state, so it shows what the physics applies on the next step.
class FlightForceOverlay
{
public:
    void build(UiCanvas& canvas, const RenderView& view, const BodyState& body, const Aircraft& aircraft,
               const Terrain& terrain) const;
};
